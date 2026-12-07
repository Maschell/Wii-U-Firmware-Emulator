#pragma once

#include "hardware/gpu.h"

#include <string>
#include <vector>
#include <chrono>

#include <cstdint>


class PhysicalMemory;


// Captures the scanout of the display controllers (TV = DC0, DRC = DC1),
// graphics and overlay plane blended, as PNG files. It only observes: the
// planes come from the DC registers and are read from physical memory.
//
// Only 32 bpp surfaces are supported. OSScreen writes each pixel as one
// big-endian 32-bit word 0xRRGGBBXX, so the bytes in memory are R, G, B, X
// [RE: coreinit OSScreen]; GX2 scan buffers (8_8_8_8) have the
// same byte order. Tiled surfaces (GX2) go through GPUTiling with the array
// mode of D1GRPH_CONTROL.
class ScanoutCapture {
public:
	// dir: the folder for poll()'s dumps (Options::logFile("scanout"))
	ScanoutCapture(PhysicalMemory *physmem, GPUController *gpu, const std::string &dir);

	// Writes a PNG of the current surface of screen 0 (TV) or 1 (DRC).
	// Returns false and sets *message on failure.
	bool screenshot(int screen, const std::string &path, std::string *message);

	// The current picture of screen 0 (TV) or 1 (DRC) as RGB bytes (live
	// window). Returns false and sets *error when there is none.
	bool capture_screen(int screen, std::vector<uint8_t> *rgb, uint32_t *width, uint32_t *height, std::string *error);

	// Called regularly while the emulator runs (--scanout-dump): writes
	// <dir>/<tv|drc>_<n>.png when a picture changed, at most once
	// per second and screen.
	void poll();

private:
	bool capture(const DCController::Surface &surface, std::vector<uint8_t> *rgb, std::string *error);
	bool capture_view(const DCController::View &view, std::vector<uint8_t> *rgb, uint32_t *width, uint32_t *height, std::string *error);
	void dump(int screen);

	PhysicalMemory *physmem;
	GPUController *gpu;
	std::string dir;

	std::chrono::steady_clock::time_point lastDump[2];
	uint64_t lastHash[2];
	uint32_t dumpCount[2];
	std::string lastError[2];
};
