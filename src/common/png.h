#pragma once

#include <string>
#include <vector>

#include <cstdint>


namespace PNG {
	// Minimal PNG writer: 8 bit RGB, uncompressed deflate blocks, no library.
	// rgb holds width * height * 3 bytes. Returns false if the file could
	// not be written.
	bool write(const std::string &path, uint32_t width, uint32_t height, const std::vector<uint8_t> &rgb);
}
