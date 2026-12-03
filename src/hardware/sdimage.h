#pragma once

#include "hardware/sdio.h"

#include <cstdint>
#include <string>
#include <unordered_map>


// SDHC memory card backed by an image file.
//
// Modes: MODE_OVERLAY opens the image read-only and puts every written block
// into <image>.overlay (copy-on-write), MODE_READONLY makes the card write
// protected, MODE_WRITE_THROUGH writes into the image itself.
//
// Overlay file format (all values little endian):
//   header (32 bytes): "WIIUSDOV", u32 version (1), u32 block size (512),
//                      u64 image size, u64 reserved
//   records:           u64 block number, 512 bytes data
// A block that is written again is overwritten in its record. A trailing
// partial record (crash while writing) is ignored when the file is opened.
class SDImageCard : public SDIOCard {
public:
	enum Mode {
		MODE_OVERLAY, MODE_READONLY, MODE_WRITE_THROUGH
	};
	
	static const uint32_t BLOCK_SIZE = 512;
	
	SDImageCard(const std::string &path, Mode mode);
	~SDImageCard();
	
	Buffer read(uint64_t offset, uint32_t size);
	bool write(uint64_t offset, const uint8_t *data, uint32_t size);
	void flush();
	
	bool is_present();
	bool is_write_protected();
	bool is_in_range(uint64_t offset, uint32_t size);
	bool get_scr(uint8_t *scr);
	
private:
	void open_overlay();
	void read_block(uint64_t block, uint8_t *data);
	bool write_block(uint64_t block, const uint8_t *data);
	
	std::string path;
	Mode mode;
	
	int image_fd;
	uint64_t size;
	
	int overlay_fd;
	uint64_t overlay_end;
	std::unordered_map<uint64_t, uint64_t> overlay_map; // block -> data offset
	
	uint64_t blocks_written;
	bool dirty;
};
