
#include "hardware/sdimage.h"
#include "common/exceptions.h"
#include "common/logger.h"

#include "common/platform.h"

#include <sys/stat.h>
#include <cerrno>
#include <cstring>


std::string SDOptions::image;
SDOptions::Mode SDOptions::mode = SDOptions::MODE_OVERLAY;

int SDOptions::consume(int argc, const char *argv[]) {
	int out = 1;
	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--sd") == 0 && i + 1 < argc) {
			image = argv[++i];
		}
		else if (strcmp(argv[i], "--sd-readonly") == 0) {
			mode = MODE_READONLY;
		}
		else if (strcmp(argv[i], "--sd-write-through") == 0) {
			mode = MODE_WRITE_THROUGH;
		}
		else {
			argv[out++] = argv[i];
		}
	}
	argv[out] = nullptr;
	return out;
}


static const char OVERLAY_MAGIC[8] = {'W', 'I', 'I', 'U', 'S', 'D', 'O', 'V'};
static const uint32_t OVERLAY_VERSION = 1;
static const uint64_t OVERLAY_HEADER_SIZE = 32;
static const uint64_t OVERLAY_RECORD_SIZE = 8 + SDImageCard::BLOCK_SIZE;

static bool read_all(int fd, void *data, size_t size, uint64_t offset) {
	uint8_t *ptr = (uint8_t *)data;
	while (size > 0) {
		ssize_t n = pread(fd, ptr, size, offset);
		if (n <= 0) {
			if (n < 0 && errno == EINTR) continue;
			return false;
		}
		ptr += n;
		size -= n;
		offset += n;
	}
	return true;
}

static bool write_all(int fd, const void *data, size_t size, uint64_t offset) {
	const uint8_t *ptr = (const uint8_t *)data;
	while (size > 0) {
		ssize_t n = pwrite(fd, ptr, size, offset);
		if (n <= 0) {
			if (n < 0 && errno == EINTR) continue;
			return false;
		}
		ptr += n;
		size -= n;
		offset += n;
	}
	return true;
}

static void put64(uint8_t *p, uint64_t v) {
	for (int i = 0; i < 8; i++) p[i] = v >> (8 * i);
}

static uint64_t get64(const uint8_t *p) {
	uint64_t v = 0;
	for (int i = 0; i < 8; i++) v |= (uint64_t)p[i] << (8 * i);
	return v;
}

static void put32(uint8_t *p, uint32_t v) {
	for (int i = 0; i < 4; i++) p[i] = v >> (8 * i);
}

static uint32_t get32(const uint8_t *p) {
	uint32_t v = 0;
	for (int i = 0; i < 4; i++) v |= (uint32_t)p[i] << (8 * i);
	return v;
}


SDImageCard::SDImageCard(const std::string &path, SDOptions::Mode mode) {
	this->path = path;
	this->mode = mode;
	overlay_fd = -1;
	overlay_end = OVERLAY_HEADER_SIZE;
	blocks_written = 0;
	dirty = false;

	// The image itself is only opened for writing in write-through mode
	int flags = mode == SDOptions::MODE_WRITE_THROUGH ? O_RDWR : O_RDONLY;
	image_fd = open(path.c_str(), flags | O_BINARY);
	if (image_fd < 0) {
		runtime_error("Failed to open SD image \"%s\": %s", path, std::string(strerror(errno)));
	}

	struct stat st;
	if (fstat(image_fd, &st) < 0) {
		runtime_error("Failed to stat SD image \"%s\"", path);
	}
	size = st.st_size;
	if (size < 0x100000 || size % (512 * 1024) != 0) {
		runtime_error("SD image size must be a multiple of 512 KiB and at least 1 MiB (is 0x%X)", size);
	}

	// CSD version 2 (SDHC): capacity = (C_SIZE + 1) * 512 KiB
	uint32_t csize = size / (512 * 1024) - 1;
	csd.csize_lo = csize & 0xFFFF;
	csd.csize_hi = csize >> 16;
	csd.perm_write_protect = 0;
	csd.twp_write_protect = mode == SDOptions::MODE_READONLY;

	if (mode == SDOptions::MODE_OVERLAY) {
		openOverlay();
	}

	const char *names[] = {"copy-on-write overlay", "read-only", "write-through"};
	Logger::warning(
		"SD card: %s, %i MiB, %s", path, (size >> 20), std::string(names[mode])
	);
}

SDImageCard::~SDImageCard() {
	flush();
	if (overlay_fd >= 0) close(overlay_fd);
	close(image_fd);
	Logger::warning("SD card: %i blocks written in this run", blocks_written);
}

void SDImageCard::openOverlay() {
	std::string overlay = path + ".overlay";
	overlay_fd = open(overlay.c_str(), O_RDWR | O_CREAT | O_BINARY, 0644);
	if (overlay_fd < 0) {
		runtime_error("Failed to open SD overlay \"%s\": %s", overlay, std::string(strerror(errno)));
	}

	struct stat st;
	fstat(overlay_fd, &st);
	uint64_t file_size = st.st_size;

	uint8_t header[OVERLAY_HEADER_SIZE];
	if (file_size == 0) {
		memset(header, 0, sizeof(header));
		memcpy(header, OVERLAY_MAGIC, 8);
		put32(header + 8, OVERLAY_VERSION);
		put32(header + 12, BLOCK_SIZE);
		put64(header + 16, size);
		if (!write_all(overlay_fd, header, sizeof(header), 0) || fsync(overlay_fd) < 0) {
			runtime_error("Failed to write SD overlay header");
		}
		file_size = OVERLAY_HEADER_SIZE;
	}
	else {
		if (file_size < OVERLAY_HEADER_SIZE || !read_all(overlay_fd, header, sizeof(header), 0) ||
			memcmp(header, OVERLAY_MAGIC, 8) != 0 || get32(header + 8) != OVERLAY_VERSION ||
			get32(header + 12) != BLOCK_SIZE) {
			runtime_error("\"%s\" is not a valid SD overlay", overlay);
		}
		if (get64(header + 16) != size) {
			runtime_error("SD overlay \"%s\" belongs to an image of a different size", overlay);
		}
	}

	// Build the block map; a trailing partial record is ignored
	uint64_t records = (file_size - OVERLAY_HEADER_SIZE) / OVERLAY_RECORD_SIZE;
	for (uint64_t i = 0; i < records; i++) {
		uint64_t offset = OVERLAY_HEADER_SIZE + i * OVERLAY_RECORD_SIZE;
		uint8_t number[8];
		if (!read_all(overlay_fd, number, 8, offset)) {
			runtime_error("Failed to read SD overlay");
		}
		uint64_t block = get64(number);
		if (block >= size / BLOCK_SIZE) {
			runtime_error("SD overlay contains block %i beyond the image", block);
		}
		overlay_map[block] = offset + 8;
	}
	overlay_end = OVERLAY_HEADER_SIZE + records * OVERLAY_RECORD_SIZE;
	if (overlay_end != file_size) {
		Logger::warning("SD overlay: ignoring %i bytes of a partial record", (file_size - overlay_end));
	}

	Logger::warning("SD overlay %s: %i blocks", overlay, overlay_map.size());
}

uint64_t SDImageCard::getSize() {
	return size;
}

bool SDImageCard::isPresent() {
	return true;
}

bool SDImageCard::isWriteProtected() {
	return mode == SDOptions::MODE_READONLY;
}

bool SDImageCard::isInRange(uint64_t offset, uint32_t length) {
	return offset % BLOCK_SIZE == 0 && length % BLOCK_SIZE == 0 && offset <= size && length <= size - offset;
}

void SDImageCard::readBlock(uint64_t block, uint8_t *data) {
	auto it = overlay_map.find(block);
	bool ok;
	if (it != overlay_map.end()) {
		ok = read_all(overlay_fd, data, BLOCK_SIZE, it->second);
	}
	else {
		ok = read_all(image_fd, data, BLOCK_SIZE, block * BLOCK_SIZE);
	}
	if (!ok) {
		runtime_error("SD card: failed to read block %i", block);
	}
}

Buffer SDImageCard::read(uint64_t offset, uint32_t length) {
	Buffer buffer(length);
	if (!isInRange(offset, length)) {
		Logger::warning("SD card: read out of range (offset 0x%X, size 0x%X)", offset, length);
		memset(buffer.get(), 0, length);
		return buffer;
	}
	for (uint32_t pos = 0; pos < length; pos += BLOCK_SIZE) {
		readBlock((offset + pos) / BLOCK_SIZE, buffer.get() + pos);
	}
	return buffer;
}

bool SDImageCard::writeBlock(uint64_t block, const uint8_t *data) {
	if (mode == SDOptions::MODE_WRITE_THROUGH) {
		return write_all(image_fd, data, BLOCK_SIZE, block * BLOCK_SIZE);
	}

	auto it = overlay_map.find(block);
	if (it != overlay_map.end()) {
		return write_all(overlay_fd, data, BLOCK_SIZE, it->second);
	}

	// New record (block number + data) at the end. A crash while writing
	// it leaves a partial record, which is ignored when the overlay is
	// opened again.
	uint8_t record[OVERLAY_RECORD_SIZE];
	put64(record, block);
	memcpy(record + 8, data, BLOCK_SIZE);
	if (!write_all(overlay_fd, record, OVERLAY_RECORD_SIZE, overlay_end)) {
		return false;
	}
	overlay_map[block] = overlay_end + 8;
	overlay_end += OVERLAY_RECORD_SIZE;
	return true;
}

bool SDImageCard::write(uint64_t offset, const uint8_t *data, uint32_t length) {
	if (mode == SDOptions::MODE_READONLY) {
		Logger::warning("SD card: write to write protected card ignored (offset 0x%X)", offset);
		return false;
	}
	if (!isInRange(offset, length)) {
		Logger::warning("SD card: write out of range ignored (offset 0x%X, size 0x%X)", offset, length);
		return false;
	}
	for (uint32_t pos = 0; pos < length; pos += BLOCK_SIZE) {
		if (!writeBlock((offset + pos) / BLOCK_SIZE, data + pos)) {
			runtime_error("SD card: failed to write block %i: %s", ((offset + pos) / BLOCK_SIZE), std::string(strerror(errno)));
		}
	}
	blocks_written += length / BLOCK_SIZE;
	dirty = true;
	return true;
}

void SDImageCard::flush() {
	if (!dirty) return;
	int fd = mode == SDOptions::MODE_WRITE_THROUGH ? image_fd : overlay_fd;
	if (fd >= 0 && fsync(fd) < 0) {
		Logger::warning("SD card: fsync failed: %s", std::string(strerror(errno)));
	}
	dirty = false;
}
