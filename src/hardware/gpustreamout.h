#pragma once

#include "hardware/gpubackend.h"
#include "hardware/gpushader.h"
#include "hardware/gputexture.h"

#include <vector>

#include <cstdint>


class PhysicalMemory;
class GPUTiling;


// Stream out (VGT_STRMOUT_*): with VGT_STRMOUT_EN the vertex shader writes
// the vertices of every primitive with MEM_STREAM exports to up to four
// buffers in memory, primitive after primitive (GX2SetStreamOutEnable,
// GX2SetStreamOutBuffer, GX2SetStreamOutContext). The pass runs before the
// draw goes to the renderer, on the command processor thread, so that the
// buffers and their filled sizes are ready for the next packets
// (STRMOUT_BUFFER_UPDATE, SAMPLE_STREAMOUTSTATS, GX2DrawStreamOut).
//
// [R] public AMD R6xx/R7xx register reference for the registers, Mesa r600
// for the use of the fields
class GPUStreamOut {
public:
	GPUStreamOut(PhysicalMemory *physmem, const GPUTiling *tiling);

	void reset();

	// VGT_STRMOUT_EN.STREAMOUT (0)
	static bool enabled(const uint32_t *regs);

	// Shades the vertices of the draw and writes the stream out buffers
	void draw(const uint32_t *regs, const GPUBackend::Draw &draw);

	// Write position of a buffer in bytes (STRMOUT_BUFFER_UPDATE)
	uint32_t offset[4];

	// SAMPLE_STREAMOUTSTATS: primitives written to the buffers and
	// primitives that the draws tried to write
	uint64_t primitives_written;
	uint64_t storage_needed;

private:
	PhysicalMemory *physmem;
	GPUTextureUnit textures;
	GPUShader shader;
	GPUWarnings warnings;
	std::vector<GPUVector> gprs;
};
