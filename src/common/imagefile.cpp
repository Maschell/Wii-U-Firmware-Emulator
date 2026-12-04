#include "common/imagefile.h"
#include "common/exceptions.h"
#include "common/logger.h"
#include "common/platform.h"

#include <sys/stat.h>
#include <algorithm>
#include <vector>
#include <cerrno>
#include <cstring>


static const char OVERLAY_MAGIC[8] = {'W', 'I', 'I', 'U', 'I', 'M', 'O', 'V'};
static const char OVERLAY_MAGIC_SD[8] = {'W', 'I', 'I', 'U', 'S', 'D', 'O', 'V'};
static const uint32_t OVERLAY_VERSION = 1;
static const uint64_t OVERLAY_HEADER_SIZE = 32;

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


ImageFile::ImageFile(const std::string &path, Mode mode, uint32_t block_size, uint64_t blank_size, uint8_t fill) {
	this->path = path;
	this->mode = blank_size ? MODE_OVERLAY : mode;
	this->block_size = block_size;
	this->fill = fill;
	image_fd = -1;
	overlay_fd = -1;
	overlay_end = OVERLAY_HEADER_SIZE;
	bytes_written = 0;
	dirty = false;

	if (blank_size) {
		size = blank_size;
	}
	else {
		// The image itself is only opened for writing in write-through mode
		int flags = mode == MODE_WRITE_THROUGH ? O_RDWR : O_RDONLY;
		image_fd = open(path.c_str(), flags | O_BINARY);
		if (image_fd < 0) {
			runtime_error("Failed to open \"%s\": %s", path, std::string(strerror(errno)));
		}
		if (!platform_file_size(path.c_str(), &size)) {
			runtime_error("Failed to get the size of \"%s\"", path);
		}
	}
	if (size % block_size != 0) {
		runtime_error("Size of \"%s\" (0x%X) is not a multiple of 0x%X", path, size, block_size);
	}

	if (this->mode == MODE_OVERLAY) {
		open_overlay();
	}
	log_opened();
}

void ImageFile::log_opened() {
	if (image_fd < 0) {
		Logger::info("Image %s: 0x%X bytes, blank (0x%02X), copy-on-write overlay", path, size, fill);
		return;
	}
	const char *names[] = {"copy-on-write overlay", "read-only", "write-through"};
	Logger::info("Image %s: 0x%X bytes, %s", path, size, std::string(names[mode]));
}

ImageFile::~ImageFile() {
	flush();
	if (overlay_fd >= 0) close(overlay_fd);
	if (image_fd >= 0) close(image_fd);
	if (bytes_written) {
		Logger::info("Image %s: 0x%X bytes written in this run", path, bytes_written);
	}
}

void ImageFile::open_overlay() {
	std::string overlay = path + ".overlay";
	overlay_fd = open(overlay.c_str(), O_RDWR | O_CREAT | O_BINARY, 0644);
	if (overlay_fd < 0) {
		runtime_error("Failed to open overlay \"%s\": %s", overlay, std::string(strerror(errno)));
	}

	uint64_t file_size;
	if (!platform_file_size(overlay.c_str(), &file_size)) {
		runtime_error("Failed to get the size of \"%s\"", overlay);
	}

	uint8_t header[OVERLAY_HEADER_SIZE];
	if (file_size == 0) {
		memset(header, 0, sizeof(header));
		memcpy(header, OVERLAY_MAGIC, 8);
		put32(header + 8, OVERLAY_VERSION);
		put32(header + 12, block_size);
		put64(header + 16, size);
		if (!write_all(overlay_fd, header, sizeof(header), 0) || fsync(overlay_fd) < 0) {
			runtime_error("Failed to write the header of \"%s\"", overlay);
		}
		file_size = OVERLAY_HEADER_SIZE;
	}
	else {
		if (file_size < OVERLAY_HEADER_SIZE || !read_all(overlay_fd, header, sizeof(header), 0) ||
			(memcmp(header, OVERLAY_MAGIC, 8) != 0 && memcmp(header, OVERLAY_MAGIC_SD, 8) != 0) ||
			get32(header + 8) != OVERLAY_VERSION) {
			runtime_error("\"%s\" is not a valid overlay", overlay);
		}
		if (get32(header + 12) != block_size) {
			runtime_error("Overlay \"%s\" has block size 0x%X instead of 0x%X", overlay, get32(header + 12), block_size);
		}
		if (get64(header + 16) != size) {
			runtime_error("Overlay \"%s\" belongs to an image of a different size", overlay);
		}
	}

	// Build the block map; a trailing partial record is ignored
	uint64_t record_size = 8 + block_size;
	uint64_t records = (file_size - OVERLAY_HEADER_SIZE) / record_size;
	for (uint64_t i = 0; i < records; i++) {
		uint64_t offset = OVERLAY_HEADER_SIZE + i * record_size;
		uint8_t number[8];
		if (!read_all(overlay_fd, number, 8, offset)) {
			runtime_error("Failed to read overlay \"%s\"", overlay);
		}
		uint64_t block = get64(number);
		if (block >= size / block_size) {
			runtime_error("Overlay \"%s\" contains block 0x%X beyond the image", overlay, block);
		}
		overlay_map[block] = offset + 8;
	}
	overlay_end = OVERLAY_HEADER_SIZE + records * record_size;
	if (overlay_end != file_size) {
		Logger::warning("Overlay %s: ignoring %i bytes of a partial record", overlay, (file_size - overlay_end));
	}

	Logger::info("Overlay %s: %i blocks", overlay, overlay_map.size());
}

bool ImageFile::is_in_range(uint64_t offset, uint64_t length) {
	return offset <= size && length <= size - offset;
}

void ImageFile::read_base(uint64_t offset, void *data, size_t length) {
	if (image_fd < 0) {
		memset(data, fill, length);
		return;
	}
	if (!read_all(image_fd, data, length, offset)) {
		runtime_error("Failed to read \"%s\" at 0x%X", path, offset);
	}
}

void ImageFile::read_block(uint64_t block, uint8_t *data) {
	auto it = overlay_map.find(block);
	if (it == overlay_map.end()) {
		read_base(block * block_size, data, block_size);
	}
	else if (!read_all(overlay_fd, data, block_size, it->second)) {
		runtime_error("Failed to read the overlay of \"%s\"", path);
	}
}

void ImageFile::write_block(uint64_t block, const uint8_t *data) {
	auto it = overlay_map.find(block);
	if (it != overlay_map.end()) {
		if (!write_all(overlay_fd, data, block_size, it->second)) {
			runtime_error("Failed to write the overlay of \"%s\": %s", path, std::string(strerror(errno)));
		}
		return;
	}

	// New record (block number + data) at the end. A crash while writing
	// it leaves a partial record, which is ignored when the overlay is
	// opened again.
	std::vector<uint8_t> record(8 + block_size);
	put64(record.data(), block);
	memcpy(record.data() + 8, data, block_size);
	if (!write_all(overlay_fd, record.data(), record.size(), overlay_end)) {
		runtime_error("Failed to write the overlay of \"%s\": %s", path, std::string(strerror(errno)));
	}
	overlay_map[block] = overlay_end + 8;
	overlay_end += record.size();
}

void ImageFile::read(uint64_t offset, void *data, size_t length) {
	if (!is_in_range(offset, length)) {
		runtime_error("Read beyond the end of \"%s\" (offset 0x%X, size 0x%X)", path, offset, length);
	}

	uint8_t *out = (uint8_t *)data;
	if (overlay_map.empty()) {
		read_base(offset, out, length);
		return;
	}

	// Runs of blocks that are not in the overlay are read from the image
	// in one piece
	uint64_t end = offset + length;
	uint64_t run = offset;
	uint64_t pos = offset;
	while (pos < end) {
		uint64_t block = pos / block_size;
		uint64_t block_end = std::min((block + 1) * block_size, end);
		auto it = overlay_map.find(block);
		if (it != overlay_map.end()) {
			if (run < pos) {
				read_base(run, out + (run - offset), pos - run);
			}
			if (!read_all(overlay_fd, out + (pos - offset), block_end - pos, it->second + pos % block_size)) {
				runtime_error("Failed to read the overlay of \"%s\"", path);
			}
			run = block_end;
		}
		pos = block_end;
	}
	if (run < end) {
		read_base(run, out + (run - offset), end - run);
	}
}

bool ImageFile::write(uint64_t offset, const void *data, size_t length) {
	if (mode == MODE_READONLY) return false;
	if (!is_in_range(offset, length)) {
		runtime_error("Write beyond the end of \"%s\" (offset 0x%X, size 0x%X)", path, offset, length);
	}

	const uint8_t *in = (const uint8_t *)data;
	if (mode == MODE_WRITE_THROUGH) {
		if (!write_all(image_fd, in, length, offset)) {
			runtime_error("Failed to write \"%s\": %s", path, std::string(strerror(errno)));
		}
	}
	else {
		std::vector<uint8_t> buffer(block_size);
		uint64_t end = offset + length;
		uint64_t pos = offset;
		while (pos < end) {
			uint64_t block = pos / block_size;
			uint64_t block_start = block * block_size;
			uint64_t block_end = std::min(block_start + block_size, end);
			if (pos == block_start && block_end == block_start + block_size) {
				write_block(block, in + (pos - offset));
			}
			else {
				read_block(block, buffer.data());
				memcpy(buffer.data() + (pos - block_start), in + (pos - offset), block_end - pos);
				write_block(block, buffer.data());
			}
			pos = block_end;
		}
	}

	bytes_written += length;
	dirty = true;
	return true;
}

void ImageFile::flush() {
	if (!dirty) return;
	int fd = mode == MODE_WRITE_THROUGH ? image_fd : overlay_fd;
	if (fsync(fd) < 0) {
		Logger::warning("Image %s: fsync failed: %s", path, std::string(strerror(errno)));
	}
	dirty = false;
}
