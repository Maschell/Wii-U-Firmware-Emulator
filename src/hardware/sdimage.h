#pragma once

#include "hardware/sdio.h"
#include "common/imagefile.h"

#include <cstdint>
#include <string>


// SDHC memory card backed by an image file (common/imagefile.h).
//
// Modes: MODE_OVERLAY puts every written block into <image>.overlay
// (copy-on-write), MODE_READONLY makes the card write protected,
// MODE_WRITE_THROUGH writes into the image itself.
class SDImageCard : public SDIOCard {
public:
	static const uint32_t BLOCK_SIZE = 512;
	
	SDImageCard(const std::string &path, ImageFile::Mode mode);
	
	Buffer read(uint64_t offset, uint32_t size);
	bool write(uint64_t offset, const uint8_t *data, uint32_t size);
	void flush();
	
	bool is_present();
	bool is_write_protected();
	bool is_in_range(uint64_t offset, uint32_t size);
	bool get_scr(uint8_t *scr);

	// An SD memory card publishes a new, nonzero RCA with CMD3 (RCA 0 is
	// reserved; boot0 repeats CMD3 until it gets one, 0xFFFF10C0). The
	// value itself is chosen by the card [V].
	uint16_t relative_address() { return 0x1234; }
	
private:
	ImageFile image;
};
