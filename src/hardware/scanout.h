#pragma once

#include <string>
#include <vector>

#include <cstdint>


class PhysicalMemory;


// Scanout capture of the display controllers (TV = DC0, DRC = DC1).
//
// Only linear 32 bpp surfaces are supported (the OSScreen path). OSScreen
// writes each pixel as one big-endian 32-bit word 0xRRGGBBXX, so the bytes in
// memory are R, G, B, X ([RE] coreinit OSScreen).
namespace Scanout {

struct Surface {
	uint32_t address; // physical, low 8 bits cleared
	uint32_t pitch;   // in pixels
	uint32_t width;
	uint32_t height;
	uint32_t control; // D1GRPH_CONTROL
	bool enabled;     // bit 0 of D1GRPH_PRIMARY_SURFACE_ADDRESS
	bool fallback_size; // width/height did not come from X_END/Y_END
};

// Array mode of D1GRPH_CONTROL, bits 20-23 (radeon r600 ARRAY_MODE [R]).
// 0 = linear general, 1 = linear aligned, everything else is tiled.
uint32_t arrayMode(uint32_t control);
bool isLinear(uint32_t control);

// Reads the surface from memory and converts it to 8-bit RGB. With
// allow_tiled, a tiled surface is read as if it were linear ("raw dump"):
// the pixel values are right, their positions are not (no detiling).
// *stats receives the value range of each of the 4 bytes per pixel.
// Returns false and sets *error if the surface cannot be captured.
bool capture(PhysicalMemory *physmem, const Surface &surface, bool allow_tiled, std::vector<uint8_t> *rgb, std::string *stats, std::string *error);

// Minimal PNG writer (RGB, 8 bit, uncompressed deflate blocks), no library.
bool writePNG(const std::string &path, uint32_t width, uint32_t height, const std::vector<uint8_t> &rgb);

}
