#pragma once

#include "hardware/gpu.h"

#include <string>
#include <vector>
#include <chrono>

#include <cstdint>


class PhysicalMemory;


// Captures the scanout surfaces of the display controllers (TV = DC0,
// DRC = DC1) as PNG files. It only observes: the surface comes from the DC
// registers and is read from physical memory.
//
// Only linear 32 bpp surfaces are converted correctly. OSScreen writes each
// pixel as one big-endian 32-bit word 0xRRGGBBXX, so the bytes in memory are
// R, G, B, X [RE: coreinit OSScreen]. Tiled surfaces (GX2) are
// read as if they were linear ("raw dump"): the pixel values are right,
// their positions are not.
class ScanoutCapture {
public:
	// dir: the folder for poll()'s dumps (Options::logFile("scanout"))
	ScanoutCapture(PhysicalMemory *physmem, GPUController *gpu, const std::string &dir);

	// Writes a PNG of the current surface of screen 0 (TV) or 1 (DRC).
	// Returns false and sets *message on failure.
	bool screenshot(int screen, const std::string &path, std::string *message);

	// Called regularly while the emulator runs (--scanout-dump): writes
	// <dir>/<tv|drc>_<n>.png when a picture changed, at most once
	// per second and screen.
	void poll();

private:
	bool capture(const DCController::Surface &surface, std::vector<uint8_t> *rgb, std::string *error);
	void dump(int screen);

	PhysicalMemory *physmem;
	GPUController *gpu;
	std::string dir;

	std::chrono::steady_clock::time_point lastDump[2];
	uint64_t lastHash[2];
	uint32_t dumpCount[2];
	std::string lastError[2];
};
