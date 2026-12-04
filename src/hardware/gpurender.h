#pragma once

#include "hardware/gpubackend.h"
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
// (VGT, PA, SPI, SQ, DB, CB). Not implemented, with a warning: stencil, line
// and point primitives, multisampling, clipping against the near plane,
// mip map selection, streamout, geometry shaders.
class GPURenderer : public GPUBackend {
public:
	GPURenderer(PhysicalMemory *physmem, const GPUTiling *tiling);
	~GPURenderer();

	void reset();

	void draw(const uint32_t *regs, const Draw &draw);
	void flush() {} // works on memory directly
	void log_draws(uint32_t count);

private:
	void draw_triangles(const uint32_t *regs, const Draw &draw);
	struct Vertex {
		float x, y, z; // window coordinates
		float inv_w;
		GPUVector param[32];
		uint32_t param_mask;
	};

	struct Triangle {
		const Vertex *v[3];
		bool rect; // part of a RECTLIST rectangle: never culled
	};

	// Pixels are shaded by several threads. Each thread owns every n-th
	// row and goes through all triangles of the draw in order, so the
	// pixels of one row are still written in primitive order.
	struct Worker {
		std::vector<GPUVector> gprs;
		uint32_t pixels;
		uint32_t writes;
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

	uint32_t fetch_index(const Draw &draw, uint32_t i);
	bool shade_vertex(uint32_t index, uint32_t instance, Vertex *vertex);
	void draw_triangle(const Vertex *v0, const Vertex *v1, const Vertex *v2, bool rect);
	void draw_rect(const Vertex *v0, const Vertex *v1, const Vertex *v2);
	void rasterize();
	void rasterize_triangle(const Triangle &triangle, Worker &worker, int row, int rows);
	void shade_pixel(Worker &worker, int32_t x, int32_t y, float z, const float *bary, const float *bary_linear,
		const Vertex *const *v, bool front);

	void setup_state();

	bool depth_test(int32_t x, int32_t y, float z);
	void write_target(const GPURenderState::Target &target, int32_t x, int32_t y, const GPUVector &color);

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

	GPURenderState state; // of the current draw

	std::vector<GPUVector> gprs; // of the vertex shader

	std::vector<Triangle> triangles; // of the current instance
	std::deque<Vertex> extra_vertices; // derived RECTLIST corners
	std::vector<Worker> workers;
	ThreadPool pool;
	GPUWarnings warnings;

	uint32_t draw_count;
	uint32_t log_budget; // draws that are still logged
	bool logging; // of the current draw
	uint64_t total_pixels; // statistics of all draws
	double total_time; // seconds

	// Statistics of the current draw, for the draw log
	uint32_t stat_pixels;
	uint32_t stat_writes;
	GPUVector stat_color;
	std::string stat_vertices;
};
