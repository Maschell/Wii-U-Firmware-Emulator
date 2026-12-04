#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>


// A storage medium backed by an image file (SD card, NAND, eMMC, EEPROM
// dump).
//
// Modes: MODE_OVERLAY opens the image read-only and puts every written block
// into <image>.overlay (copy-on-write), MODE_READONLY refuses writes,
// MODE_WRITE_THROUGH writes into the image itself.
//
// Overlay file format (all values little endian):
//   header (32 bytes): "WIIUIMOV", u32 version (1), u32 block size,
//                      u64 image size, u64 reserved
//   records:           u64 block number, <block size> bytes data
// A block that is written again is overwritten in its record. A trailing
// partial record (crash while writing) is ignored when the file is opened.
// Overlays of the SD card from before the format was shared by all images
// carry the magic "WIIUSDOV" and are accepted as well.
//
// The block size is the unit of the copy-on-write: the sector of an SD card
// or eMMC, the page (with spare area) of a NAND. Accesses may cover parts of
// blocks; a partially written block is copied into the overlay as a whole.
//
// Not thread safe; the device that owns the image serializes the accesses.
class ImageFile {
public:
	enum Mode {
		MODE_OVERLAY, MODE_READONLY, MODE_WRITE_THROUGH
	};

	ImageFile(const std::string &path, Mode mode, uint32_t block_size);
	~ImageFile();

	const std::string &get_path() { return path; }
	Mode get_mode() { return mode; }
	uint64_t get_size() { return size; }

	bool is_in_range(uint64_t offset, uint64_t length);

	// The range must be inside the image (is_in_range). write returns false
	// if the image is read-only.
	void read(uint64_t offset, void *data, size_t length);
	bool write(uint64_t offset, const void *data, size_t length);

	// Forces the written data to the disk
	void flush();

private:
	void open_overlay();
	void read_base(uint64_t offset, void *data, size_t length);
	void read_block(uint64_t block, uint8_t *data);
	void write_block(uint64_t block, const uint8_t *data);

	std::string path;
	Mode mode;
	uint32_t block_size;

	int image_fd;
	uint64_t size;

	int overlay_fd;
	uint64_t overlay_end;
	std::unordered_map<uint64_t, uint64_t> overlay_map; // block -> data offset

	uint64_t bytes_written;
	bool dirty;
};
