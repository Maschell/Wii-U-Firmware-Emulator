#include "hardware/sdimage.h"
#include "common/exceptions.h"
#include "common/logger.h"

#include <cstring>


SDImageCard::SDImageCard(const std::string &path, ImageFile::Mode mode) :
	image(path, mode, BLOCK_SIZE)
{
	uint64_t size = image.get_size();
	if (size < 0x100000 || size % (512 * 1024) != 0) {
		runtime_error("SD image size must be a multiple of 512 KiB and at least 1 MiB (is 0x%X)", size);
	}

	// CSD version 2 (SDHC): capacity = (C_SIZE + 1) * 512 KiB
	uint32_t csize = size / (512 * 1024) - 1;
	csd.csize_lo = csize & 0xFFFF;
	csd.csize_hi = csize >> 16;
	csd.perm_write_protect = 0;
	csd.twp_write_protect = mode == ImageFile::MODE_READONLY;
}

bool SDImageCard::is_present() {
	return true;
}

bool SDImageCard::is_write_protected() {
	return image.get_mode() == ImageFile::MODE_READONLY;
}

bool SDImageCard::get_scr(uint8_t *scr) {
	// SD spec 2.0, SDHC security, 1 and 4 bit bus
	static const uint8_t value[8] = {0x02, 0x35, 0, 0, 0, 0, 0, 0};
	memcpy(scr, value, sizeof(value));
	return true;
}

bool SDImageCard::is_in_range(uint64_t offset, uint32_t length) {
	return offset % BLOCK_SIZE == 0 && length % BLOCK_SIZE == 0 && image.is_in_range(offset, length);
}

Buffer SDImageCard::read(uint64_t offset, uint32_t length) {
	Buffer buffer(length);
	if (!is_in_range(offset, length)) {
		Logger::warning("SD card: read out of range (offset 0x%X, size 0x%X)", offset, length);
		memset(buffer.get(), 0, length);
		return buffer;
	}
	image.read(offset, buffer.get(), length);
	return buffer;
}

bool SDImageCard::write(uint64_t offset, const uint8_t *data, uint32_t length) {
	if (is_write_protected()) {
		Logger::warning("SD card: write to write protected card ignored (offset 0x%X)", offset);
		return false;
	}
	if (!is_in_range(offset, length)) {
		Logger::warning("SD card: write out of range ignored (offset 0x%X, size 0x%X)", offset, length);
		return false;
	}
	return image.write(offset, data, length);
}

void SDImageCard::flush() {
	image.flush();
}
