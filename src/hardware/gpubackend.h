#pragma once

#include "hardware/gputiling.h"

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <cstdint>


class PhysicalMemory;


// Logs a warning once per key. Used by the renderers, which may be called
// from several threads.
class GPUWarnings {
public:
	GPUWarnings(const char *prefix);

	void reset();
	void warn(uint32_t key, const std::string &message);

private:
	const char *prefix;
	std::mutex mutex;
	std::vector<uint32_t> warned;
};


// Render state of a draw as the register file describes it: color and depth
// buffers, scissor, viewport transform, face culling, alpha test and the
// parameter routing from the vertex to the pixel shader. Both renderers read
// it the same way.
//
// [R] public AMD R6xx/R7xx register reference for the register fields
// (PA, SPI, SX, DB, CB)
struct GPURenderState {
	struct Target {
		bool enabled;
		uint32_t base;
		uint32_t pitch;
		uint32_t height;
		uint32_t format;
		uint32_t number_type;
		bool srgb; // NUMBER_SRGB, or an UNORM COLOR_8_8_8_8 target with CB_COLOR_CONTROL.DEGAMMA_ENABLE
		uint32_t comp_swap;
		uint32_t endian;
		uint32_t tile_mode;
		uint32_t slice;
		uint32_t bpp;
		uint32_t mask; // channel write mask (CB_TARGET_MASK & CB_SHADER_MASK)
		bool blend;
		uint32_t blend_control;
	};

	struct StencilFace {
		uint32_t func;
		uint32_t fail; // operation when the stencil test fails
		uint32_t zpass; // operation when both tests pass
		uint32_t zfail; // operation when the depth test fails
		uint32_t ref;
		uint32_t mask;
		uint32_t write_mask;
	};

	struct DepthBuffer {
		bool enabled;
		bool test;
		bool write;
		uint32_t func;
		bool clear;
		float clear_value;
		bool shader_z; // z comes from the pixel shader export
		bool clamp; // z is clamped to the viewport z range (zmin, zmax)
		float zmin;
		float zmax;
		uint32_t base;
		uint32_t pitch;
		uint32_t height;
		uint32_t format;
		uint32_t tile_mode;
		uint32_t bpp;
		bool stencil; // STENCIL_ENABLE
		bool backface; // BACKFACE_ENABLE: back faces use the _BF fields
		StencilFace face[2]; // front, back
	};

	struct Scissor {
		int32_t x0, y0, x1, y1; // x1/y1 exclusive
	};

	// Reads the state from the register file
	void read(const uint32_t *regs, GPUWarnings &warnings);

	// Parameter export of the vertex shader with the semantic that pixel
	// shader input i reads, or -1 (the input gets its default value)
	int vs_param(uint32_t input, uint32_t param_mask) const;

	// Window coordinate of a vertex snapped to the subpixel grid
	float snap(float value) const;

	Target targets[8];
	DepthBuffer depth;
	Scissor scissor; // inside of the bound surfaces
	bool cull_front;
	bool cull_back;
	bool front_ccw;
	bool provoking_last;
	float pixel_center;
	float subpixels; // PA_SU_VTX_CNTL.QUANT_MODE: 16 = 1/16 pixel
	uint32_t round_mode; // PA_SU_VTX_CNTL.ROUND_MODE
	uint32_t vte_control;
	uint32_t clip_control; // PA_CL_CLIP_CNTL
	bool poly_mode; // PA_SU_SC_MODE_CNTL.POLY_MODE: front / back faces as points (0) or lines (1)
	uint32_t poly_type[2]; // front, back: 0 = points, 1 = lines, 2 = triangles
	float line_width; // pixels
	float point_width, point_height; // pixels
	float viewport[6];
	bool alpha_test;
	uint32_t alpha_func;
	float alpha_ref;
	uint32_t ps_input_count;
	uint32_t ps_input_cntl[32];
	uint32_t vs_semantic[32];
	bool ps_position;
	uint32_t ps_position_gpr;
	bool ps_face;
	uint32_t ps_face_gpr;
	uint32_t ps_face_chan;
	bool ps_face_all_bits;

private:
	void read_targets(const uint32_t *regs, GPUWarnings &warnings);
	void read_depth(const uint32_t *regs, GPUWarnings &warnings);
};


// Memory layout and values of the depth buffer formats (DB_DEPTH_INFO
// FORMAT), for both renderers. Measured on the console with the GX2 test
// gx2t_surfaces (64x64 clears, [V] where noted):
// - DEPTH_16 and DEPTH_32_FLOAT: one value per element, as the tiling gives.
// - formats with 24 bit depth: every 8x8 micro tile (256 bytes) holds the 64
//   stencil bytes first, then the 64 depth values with 3 bytes each.
// - DEPTH_X24_8_32_FLOAT: every micro tile (512 bytes) holds the 64 stencil
//   bytes, then the 64 depth floats, then 192 unused bytes.
// The order of the pixels inside the stencil and depth part is not measured
// yet (a clear writes the same value everywhere): the element order of the
// tiling is used [V].
// UNORM depth rounds to nearest (0.3 -> 0x4CCD, 0x4CCCCD). The 24 bit float
// format has a 4 bit exponent (bias 15) and a 20 bit mantissa, no sign
// (0.3 -> 0xD33333, 0.75 -> 0xE80000).
class GPUDepthLayout {
public:
	static uint32_t depth_bytes(uint32_t format);
	static bool has_stencil(uint32_t format);

	// Byte addresses of the depth value and of the stencil byte (0 for
	// formats without stencil) of the element at (x, y)
	static void address(const GPUTiling *tiling, const GPUTiling::Surface &surface, uint32_t format,
		uint32_t x, uint32_t y, uint32_t *depth, uint32_t *stencil);

	static float decode(uint32_t format, const uint8_t *data);
	static void encode(uint32_t format, float z, uint8_t *data);
};


// Executes the draw packets of the PM4 processor. The software renderer
// (GPURenderer) works on emulated memory directly. A host GPU backend keeps
// surfaces in host GPU memory and writes them back when flush() is called.
class GPUBackend {
public:
	struct Draw {
		uint32_t count;
		uint32_t instances;
		bool indexed;
		uint32_t index_addr; // DMA indices
		uint32_t index_type; // VGT_INDEX_TYPE: 0 = 16 bit, 1 = 32 bit
		uint32_t index_swap; // endian swap of the index buffer
		const uint32_t *immediate; // DRAW_INDEX_IMMD indices, or null
	};

	virtual ~GPUBackend() {}

	virtual void reset() = 0;

	virtual void draw(const uint32_t *regs, const Draw &draw) = 0;

	// Makes emulated memory reflect every draw so far. Called before the
	// command processor accesses memory itself (fences, semaphores, events,
	// cache flushes) and when it runs out of commands.
	virtual void flush() = 0;

	// Logs the state and result of the next draws
	virtual void log_draws(uint32_t count) = 0;

	// Creates the backend selected with --gpu: sw, vk (Vulkan) or compare
	// (Vulkan, checked against the software renderer)
	static GPUBackend *create(const std::string &name, PhysicalMemory *physmem, const GPUTiling *tiling);
};


// Renders every draw with the software renderer, which stays responsible for
// emulated memory, and with the Vulkan renderer, whose results are compared
// with the software renderer's results at each flush.
class GPUCompareBackend : public GPUBackend {
public:
	GPUCompareBackend(GPUBackend *reference, GPUBackend *test);

	void reset();
	void draw(const uint32_t *regs, const Draw &draw);
	void flush();
	void log_draws(uint32_t count);

private:
	std::unique_ptr<GPUBackend> reference;
	std::unique_ptr<GPUBackend> test;
};
