#pragma once

#include "hardware/gpubackend.h"
#include "hardware/gpuprimitive.h"
#include "hardware/gpushader.h"
#include "hardware/gputexture.h"

#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <cstdint>


class PhysicalMemory;
class GPUTiling;


// Software implementation of the 3D pipeline behind the draw packets:
// vertex grouper (index fetch, primitive assembly), vertex shader,
// primitive assembly / setup (viewport transform, culling, scissor), scan
// converter, pixel shader, depth test and color block (format conversion,
// blending, tiled write). It works on the register file of the PM4
// processor and on memory only, like the hardware.
//
// [R] public AMD R6xx/R7xx register reference for the register fields
// (VGT, PA, SPI, SQ, DB, CB). Not implemented, with a warning: multisampling,
// anisotropic filtering, streamout, geometry shaders, point sizes from the vertex
// shader.
class GPURenderer : public GPUBackend {
public:
	GPURenderer(PhysicalMemory *physmem, const GPUTiling *tiling);
	~GPURenderer();

	void reset();

	void draw(const uint32_t *regs, const Draw &draw);
	void flush() {} // works on memory directly
	void log_draws(uint32_t count);
	uint64_t zpass_count(int rb) { return zpass_total[rb & 1]; }

private:
	void draw_triangles(const uint32_t *regs, const Draw &draw);
	typedef GPUPrimitiveAssembler::Vertex Vertex;
	typedef GPUPrimitiveAssembler::Triangle Triangle;
	typedef GPUPrimitiveAssembler::Setup Setup;

	// Pixels are shaded by several threads. Each thread owns every n-th
	// row and goes through all triangles of the draw in order, so the
	// pixels of one row are still written in primitive order.
	struct Worker {
		std::vector<GPUVector> gprs;
		std::vector<GPUVector> quad_gprs[4]; // pixel shader per quad
		uint32_t pixels;
		uint32_t writes;
		uint64_t zpass[2]; // samples that passed the depth and stencil tests, per render backend
		GPUVector color; // of the first write
	};

	class ThreadPool {
	public:
		ThreadPool(int threads);
		~ThreadPool();
		int size() const { return (int)threads.size() + 1; }
		void run(const std::function<void(int)> &task); // task(0) on the calling thread

	private:
		void loop(int index);

		std::vector<std::thread> threads;
		std::mutex mutex;
		std::condition_variable start_cond;
		std::condition_variable done_cond;
		const std::function<void(int)> *task;
		uint64_t generation;
		int pending;
		bool stop;
	};

	void rasterize();
	void rasterize_triangle(const Setup &setup, Worker &worker, int row, int rows);
	void shade_pixel(Worker &worker, int32_t x, int32_t y, float z, uint32_t coverage, const float *sample_z, const float *bary,
		const double *weight, const double *weight_linear, const Vertex *const *v, bool front);
	void setup_inputs(GPUVector *gprs, int32_t x, int32_t y, float z, const float *bary, const double *weight,
		const double *weight_linear, const Vertex *const *v, bool front);
	void output_pixel(Worker &worker, int32_t x, int32_t y, uint32_t coverage, const float *sample_z,
		const GPUShader::Exports &exports, bool front);

	void setup_state();

	bool depth_test(int32_t x, int32_t y, uint32_t sample, float z, bool front);
	void copy_depth(int32_t x, int32_t y);
	void resolve_pixel(int32_t x, int32_t y);
	void expand_pixel(int32_t x, int32_t y);
	uint32_t alpha_to_mask(int32_t x, int32_t y, float alpha) const;
	void write_target(const GPURenderState::Target &target, int32_t x, int32_t y, uint32_t sample, const GPUVector &color);
	GPUVector read_target(const GPURenderState::Target &target, int32_t x, int32_t y, uint32_t sample);

	void log_draw(const Draw &draw);
	void warn_once(uint32_t key, const char *message);

	PhysicalMemory *physmem;
	const GPUTiling *tiling;

	GPUTextureUnit textures;
	GPUShader shader;

	const uint32_t *regs;
	GPUShader::Context context;
	uint32_t vs_program;
	uint32_t ps_program;
	bool ps_quads; // the pixel shader uses derivatives: shaded per 2x2 quad

	GPURenderState state; // of the current draw

	GPUPrimitiveAssembler assembler;
	std::vector<Triangle> triangles; // of the current instance
	std::vector<Setup> setups;
	std::vector<Worker> workers;
	ThreadPool pool;
	GPUWarnings warnings;

	uint32_t draw_count;
	uint32_t log_budget; // draws that are still logged
	bool logging; // of the current draw
	uint64_t total_pixels; // statistics of all draws
	uint64_t zpass_total[2]; // zpass_count()
	double total_time; // seconds

	// Statistics of the current draw, for the draw log
	uint32_t stat_pixels;
	uint32_t stat_writes;
	GPUVector stat_color;
	std::string stat_vertices;
};
