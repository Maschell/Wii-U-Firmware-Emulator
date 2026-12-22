#pragma once

#include "hardware/gpubackend.h"
#include "hardware/gpushader.h"
#include "hardware/gpuvertex.h"

#include <deque>
#include <atomic>
#include <string>
#include <unordered_map>
#include <vector>

#include <cstdint>


class PhysicalMemory;
class ThreadPool;


// Front end of the 3D pipeline, shared by both renderers: vertex grouper
// (index fetch, primitive assembly), vertex shader (GPUShader), clipping,
// viewport transform and the setup of each triangle (facing, culling, edge
// functions, polygon offset). Lines, points and RECTLIST rectangles become
// triangles here. The renderers only differ in what they do with the
// triangles: the software renderer shades the pixels itself, the Vulkan
// renderer sends the triangles to the host GPU, whose fragment shader tests
// the coverage and interpolates like the software renderer.
//
// [R] public AMD R6xx/R7xx register reference for the register fields (VGT,
// PA, SPI)
class GPUPrimitiveAssembler {
public:
	struct Vertex {
		float clip[4]; // position export of the vertex shader (clip space)
		float x, y, z; // window coordinates
		float inv_w;
		GPUVector param[32];
		uint32_t param_mask;
	};

	struct Triangle {
		const Vertex *v[3];
		bool no_cull; // a RECTLIST rectangle, line or point: never culled
	};

	// The rasterizer view of a triangle: the coverage test runs on the
	// subpixel grid in integers like in the hardware (in floats the edge
	// functions of long edges far from the origin round, and pixels on or
	// near an edge go to the wrong side). The grid is twice as fine as the
	// vertex grid, so that pixel centers at half a pixel are on it too.
	struct Setup {
		struct Edge {
			int64_t a, b, c;
			bool inclusive; // top-left rule: pixels on the edge belong to this triangle
		};

		const Vertex *v[3]; // ordered so that the area is positive
		const Vertex *provoking;
		Edge edges[3]; // edge i is opposite of vertex i
		int64_t fixed_area;
		int64_t scale; // grid points per pixel
		int64_t center; // pixel center on the grid
		float z_offset; // polygon offset
		bool front;
		bool affine; // the same inv_w at all vertices
		int32_t x0, y0, x1, y1; // pixels to test (inside of the scissor), x1/y1 exclusive
	};

	// pool: shades the vertices of bigger draws
	GPUPrimitiveAssembler(PhysicalMemory *physmem, GPUShader *shader, GPUWarnings *warnings, ThreadPool *pool);

	// Reads the render state of a draw; false if the draw has nothing to do
	// (primitive type not implemented, rasterization killed)
	bool begin(const uint32_t *regs, const GPUBackend::Draw &draw, const GPURenderState *state);

	// Shades the vertices of one instance and assembles its triangles, in
	// order. The vertices stay valid until the next call.
	void assemble(uint32_t instance, std::vector<Triangle> &triangles);

	// Rasterizer setup of a triangle; false if it is culled or covers no
	// pixel of the scissor
	static bool setup(const GPURenderState &state, const Triangle &triangle, Setup *setup);

	// Window coordinates of the shaded vertices, for the draw log
	std::string vertex_log;
	bool logging;

	// Index i of a draw (i itself for auto index draws)
	static uint32_t fetch_index(PhysicalMemory *physmem, const GPUBackend::Draw &draw, uint32_t i);

	// The input registers of the vertex shader: vertex and instance id
	static void first_input(const uint32_t *regs, uint32_t index, uint32_t instance, GPUVector *r0); // R0
	static void vertex_inputs(const uint32_t *regs, uint32_t index, uint32_t instance, GPUVector *gprs);

private:
	bool shade_vertex(uint32_t index, uint32_t instance, GPUVector *gprs, Vertex *vertex);
	void shade_block(const uint32_t *index, uint32_t count, uint32_t instance, int thread, Vertex *vertices);
	void check_vertex(uint32_t index, uint32_t instance, GPUVector *gprs, const Vertex &vertex);
	uint32_t find_slot(uint32_t index);
	void project(Vertex *vertex);
	bool clipping() const;
	void clip(std::vector<const Vertex *> &polygon, bool closed);
	void draw_polygon(const Vertex *v0, const Vertex *v1, const Vertex *v2);
	void draw_line(const Vertex *v0, const Vertex *v1);
	void draw_point(const Vertex *v);
	const Vertex *corner(const Vertex *v, float dx, float dy);
	void draw_triangle(const Vertex *v0, const Vertex *v1, const Vertex *v2, bool no_cull);
	void draw_rect(const Vertex *v0, const Vertex *v1, const Vertex *v2);
	void warn_once(uint32_t key, const char *message);

	PhysicalMemory *physmem;
	GPUShader *shader;
	GPUWarnings *warnings;
	ThreadPool *pool;

	const uint32_t *regs;
	const GPURenderState *state;
	GPUBackend::Draw draw;
	uint32_t prim;
	GPUShader::Context context;
	uint32_t vs_program;

	std::vector<GPUVector> gprs; // of the vertex shader, MAX_GPRS for each thread
	GPUVertexShader vertex_shader; // fast path of shader
	bool fast; // it can run the draw
	std::vector<GPUVertexShader::Worker> workers;
	std::atomic<uint64_t> checked{0}, different{0}; // GPU_VERTEX_CHECK

	// Post transform cache: the slot of a vertex index, valid for the current
	// instance only. Indices above 16 bits are in large_slots.
	struct IndexSlot {
		uint32_t serial;
		uint32_t slot;
	};
	std::vector<IndexSlot> small_slots;
	std::unordered_map<uint32_t, uint32_t> large_slots;
	uint32_t instance_serial;
	std::vector<uint32_t> slots; // of every index of the draw
	std::vector<const Vertex *> shaded; // the same, null: no position
	std::vector<uint32_t> indices; // of the instance, each one once
	std::vector<Vertex> vertices; // shaded vertices of the instance, like indices
	std::vector<uint8_t> valid; // the vertex has a position
	std::deque<Vertex> extra_vertices; // derived RECTLIST, line and point corners, clipped vertices
	std::vector<Triangle> *triangles; // output of assemble
};
