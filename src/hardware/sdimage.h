#pragma once

#include "hardware/sdio.h"

#include <cstdint>
#include <cstdio>
#include <string>
#include <unordered_map>


// Command line options of the SD card (sdio0). consume() removes them from
// argv, so the remaining options can be parsed by main().
//   --sd <image>          insert an SD card backed by an image file
//   --sd-readonly         the card is write protected, nothing is written
//   --sd-write-through    write directly into the image (dangerous)
// Default: copy-on-write overlay. The image is opened read-only and every
// written block goes into <image>.overlay.
class SDOptions {
public:
	enum Mode {
		MODE_OVERLAY, MODE_READONLY, MODE_WRITE_THROUGH
	};

	static int consume(int argc, const char *argv[]);

	static std::string image;
	static Mode mode;
};


// SDHC card backed by an image file.
//
// Overlay file format (all values little endian):
//   header (32 bytes): "WIIUSDOV", u32 version (1), u32 block size (512),
//                      u64 image size, u64 reserved
//   records:           u64 block number, 512 bytes data
// A block that is written again is overwritten in its record. A trailing
// partial record (crash while writing) is ignored when the file is opened.
class SDImageCard : public SDIOCard {
public:
	static const uint32_t BLOCK_SIZE = 512;

	SDImageCard(const std::string &path, SDOptions::Mode mode);
	~SDImageCard();

	Buffer read(uint64_t offset, uint32_t size);
	bool write(uint64_t offset, const uint8_t *data, uint32_t size);
	void flush();

	bool isPresent();
	bool isWriteProtected();
	bool isInRange(uint64_t offset, uint32_t size);

	uint64_t getSize();

private:
	void openOverlay();
	void readBlock(uint64_t block, uint8_t *data);
	bool writeBlock(uint64_t block, const uint8_t *data);

	std::string path;
	SDOptions::Mode mode;

	int image_fd;
	uint64_t size;

	int overlay_fd;
	uint64_t overlay_end;
	std::unordered_map<uint64_t, uint64_t> overlay_map; // block -> data offset

	uint64_t blocks_written;
	bool dirty;
};
