#include "hardware/gpurender.h"
#include "hardware/gputiling.h"

#include "common/logger.h"
#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>
#include <chrono>
#include <map>

#include <cmath>
#include <cstring>


// Register offsets (bytes) [R: R6xx/R7xx register reference]
enum {
	VGT_PRIMITIVE_TYPE = 0x8958,
	VGT_MAX_VTX_INDX = 0x28400,
	VGT_MIN_VTX_INDX = 0x28404,
	VGT_INDX_OFFSET = 0x28408,

	DB_DEPTH_SIZE = 0x28000,
	DB_DEPTH_VIEW = 0x28004,
	DB_DEPTH_BASE = 0x2800C,
	DB_DEPTH_INFO = 0x28010,
	PA_SC_SCREEN_SCISSOR_TL = 0x28030,
	PA_SC_SCREEN_SCISSOR_BR = 0x28034,
	CB_COLOR0_BASE = 0x28040,
	CB_COLOR0_SIZE = 0x28060,
	CB_COLOR0_VIEW = 0x28080,
	CB_COLOR0_INFO = 0x280A0,
	PA_SC_WINDOW_OFFSET = 0x28200,
	PA_SC_WINDOW_SCISSOR_TL = 0x28204,
	PA_SC_WINDOW_SCISSOR_BR = 0x28208,
	CB_TARGET_MASK = 0x28238,
	CB_SHADER_MASK = 0x2823C,
	PA_SC_GENERIC_SCISSOR_TL = 0x28240,
	PA_SC_GENERIC_SCISSOR_BR = 0x28244,
	PA_SC_VPORT_SCISSOR_0_TL = 0x28250,
	PA_SC_VPORT_SCISSOR_0_BR = 0x28254,
	SX_ALPHA_TEST_CONTROL = 0x28410,
	CB_BLEND_RED = 0x28414,
	SX_ALPHA_REF = 0x28438,
	PA_CL_VPORT_XSCALE_0 = 0x2843C,
	SPI_VS_OUT_ID_0 = 0x28614,
	SPI_PS_INPUT_CNTL_0 = 0x28644,
	SPI_VS_OUT_CONFIG = 0x286C4,
	SPI_PS_IN_CONTROL_0 = 0x286CC,
	SPI_PS_IN_CONTROL_1 = 0x286D0,
	CB_BLEND0_CONTROL = 0x28780,
	DB_DEPTH_CONTROL = 0x28800,
	CB_BLEND_CONTROL = 0x28804,
	CB_COLOR_CONTROL = 0x28808,
	DB_SHADER_CONTROL = 0x2880C,
	PA_CL_CLIP_CNTL = 0x28810,
	PA_SU_SC_MODE_CNTL = 0x28814,
	PA_CL_VTE_CNTL = 0x28818,
	SQ_PGM_START_PS = 0x28840,
	SQ_PGM_RESOURCES_PS = 0x28850,
	SQ_PGM_EXPORTS_PS = 0x28854,
	SQ_PGM_START_VS = 0x28858,
	SQ_PGM_RESOURCES_VS = 0x28868,
	SQ_PGM_START_FS = 0x28894,
	PA_SU_VTX_CNTL = 0x28C08,
	DB_RENDER_CONTROL = 0x28D0C,
	DB_DEPTH_CLEAR = 0x28D2C
};

// VGT_DI_PRIMITIVE_TYPE
enum {
	PRIM_POINTLIST = 0x01,
	PRIM_LINELIST = 0x02,
	PRIM_LINESTRIP = 0x03,
	PRIM_TRILIST = 0x04,
	PRIM_TRIFAN = 0x05,
	PRIM_TRISTRIP = 0x06,
	PRIM_RECTLIST = 0x11,
	PRIM_QUADLIST = 0x13
};

// NUMBER_TYPE of CB_COLOR*_INFO
enum {
	NUMBER_UNORM = 0,
	NUMBER_SNORM = 1,
	NUMBER_USCALED = 2,
	NUMBER_SSCALED = 3,
	NUMBER_UINT = 4,
	NUMBER_SINT = 5,
	NUMBER_SRGB = 6,
	NUMBER_FLOAT = 7
};

// FORMAT of DB_DEPTH_INFO
enum {
	DEPTH_16 = 1,
	DEPTH_X8_24 = 2,
	DEPTH_8_24 = 3,
	DEPTH_32_FLOAT = 6,
	DEPTH_X24_8_32_FLOAT = 7
};

static const uint32_t MAX_GPRS = 128;
static const uint32_t DRAW_LOG_LIMIT = 64;
static const uint32_t FLOAT_ONE = 0x3F800000;


static float as_float(uint32_t value) {
	float f;
	memcpy(&f, &value, 4);
	return f;
}

static uint32_t as_bits(float value) {
	uint32_t u;
	memcpy(&u, &value, 4);
	return u;
}

static bool compare(uint32_t func, float value, float reference) {
	switch (func) {
		case 0: return false;
		case 1: return value < reference;
		case 2: return value == reference;
		case 3: return value <= reference;
		case 4: return value > reference;
		case 5: return value != reference;
		case 6: return value >= reference;
	}
	return true;
}

static void swap_bytes(uint8_t *data, uint32_t size, uint32_t endian) {
	uint32_t unit = endian == 1 ? 2 : endian == 2 ? 4 : endian == 3 ? 8 : 1;
	for (uint32_t i = 0; i + unit <= size; i += unit) {
		std::reverse(data + i, data + i + unit);
	}
}

// Scissor register pair: x in the low, y in the high half. The screen scissor has 15 bit coordinates, the others 14 bit ones (bit 31
// of the window, generic and viewport scissor TL is WINDOW_OFFSET_DISABLE)
// [R: Mesa r600d.h, S_028030/S_028204/S_028240/S_028250]
static void intersect(int32_t *x0, int32_t *y0, int32_t *x1, int32_t *y1, uint32_t tl, uint32_t br, uint32_t mask) {
	*x0 = std::max(*x0, (int32_t)(tl & mask));
	*y0 = std::max(*y0, (int32_t)((tl >> 16) & mask));
	*x1 = std::min(*x1, (int32_t)(br & mask));
	*y1 = std::min(*y1, (int32_t)((br >> 16) & mask));
}


// Threads that shade pixels, including the GPU thread. The emulator itself
// keeps four threads busy (ARM and three PowerPC cores).
static int raster_threads() {
	int cores = (int)std::thread::hardware_concurrency();
	return std::max(1, std::min(cores - 4, 16));
}

// Draws with fewer pixels in their bounding boxes are shaded on the GPU
// thread alone
static const uint64_t PARALLEL_MIN_PIXELS = 4096;


GPURenderer::ThreadPool::ThreadPool(int count) {
	task = nullptr;
	generation = 0;
	pending = 0;
	stop = false;
	for (int i = 1; i < count; i++) {
		threads.emplace_back(&ThreadPool::loop, this, i);
	}
}

GPURenderer::ThreadPool::~ThreadPool() {
	{
		std::lock_guard<std::mutex> lock(mutex);
		stop = true;
	}
	start_cond.notify_all();
	for (std::thread &thread : threads) thread.join();
}

void GPURenderer::ThreadPool::run(const std::function<void(int)> &task) {
	{
		std::lock_guard<std::mutex> lock(mutex);
		this->task = &task;
		pending = (int)threads.size();
		generation++;
	}
	start_cond.notify_all();
	task(0);
	std::unique_lock<std::mutex> lock(mutex);
	done_cond.wait(lock, [this] { return pending == 0; });
	this->task = nullptr;
}

void GPURenderer::ThreadPool::loop(int index) {
	uint64_t seen = 0;
	while (true) {
		const std::function<void(int)> *current;
		{
			std::unique_lock<std::mutex> lock(mutex);
			start_cond.wait(lock, [&] { return stop || generation != seen; });
			if (stop) return;
			seen = generation;
			current = task;
		}
		(*current)(index);
		{
			std::lock_guard<std::mutex> lock(mutex);
			pending--;
		}
		done_cond.notify_one();
	}
}


GPURenderer::GPURenderer(PhysicalMemory *physmem, const GPUTiling *tiling) :
	textures(physmem, tiling),
	shader(physmem, &textures),
	pool(raster_threads())
{
	this->physmem = physmem;
	this->tiling = tiling;
	regs = nullptr;
	gprs.resize(MAX_GPRS);
	workers.resize(pool.size());
	for (Worker &worker : workers) worker.gprs.resize(MAX_GPRS);
	reset();
}

GPURenderer::~GPURenderer() {}

void GPURenderer::reset() {
	textures.reset();
	shader.reset();
	warned.clear();
	draw_count = 0;
	log_budget = DRAW_LOG_LIMIT;
	logging = false;
	total_pixels = 0;
	total_time = 0;
}

void GPURenderer::warn_once(uint32_t key, const char *message) {
	std::lock_guard<std::mutex> lock(warn_mutex);
	if (std::find(warned.begin(), warned.end(), key) == warned.end()) {
		warned.push_back(key);
		Logger::warning("GPU renderer: %s (logged once)", message);
	}
}

void GPURenderer::log_draws(uint32_t count) {
	log_budget = count;
}

void GPURenderer::log_draw(const Draw &draw) {
	logging = log_budget > 0;
	if (!logging) return;
	log_budget--;
	Logger::info(
		"GPU draw %i: prim 0x%X, %i vertices, %i instances%s, vs 0x%08X ps 0x%08X fs 0x%08X, "
		"cb0 base 0x%08X size 0x%08X info 0x%08X, target mask 0x%08X, color control 0x%08X, "
		"blend 0x%08X, depth control 0x%08X info 0x%08X render 0x%08X, mode 0x%08X, vte 0x%08X, "
		"viewport %f %f %f %f, scissor %i %i %i %i, shader mask 0x%08X, ps exports 0x%08X, ps inputs %i",
		draw_count, regs[VGT_PRIMITIVE_TYPE / 4], draw.count, draw.instances,
		std::string(draw.indexed ? ", indexed" : ""), vs_program, ps_program, context.fetch_program,
		regs[CB_COLOR0_BASE / 4] << 8, regs[CB_COLOR0_SIZE / 4], regs[CB_COLOR0_INFO / 4],
		regs[CB_TARGET_MASK / 4], regs[CB_COLOR_CONTROL / 4], regs[CB_BLEND0_CONTROL / 4],
		regs[DB_DEPTH_CONTROL / 4], regs[DB_DEPTH_INFO / 4], regs[DB_RENDER_CONTROL / 4],
		regs[PA_SU_SC_MODE_CNTL / 4], regs[PA_CL_VTE_CNTL / 4],
		viewport[0], viewport[1], viewport[2], viewport[3], scissor.x0, scissor.y0, scissor.x1, scissor.y1,
		regs[CB_SHADER_MASK / 4], regs[SQ_PGM_EXPORTS_PS / 4], ps_input_count
	);
}

void GPURenderer::setup_targets() {
	uint32_t target_mask = regs[CB_TARGET_MASK / 4];
	uint32_t shader_mask = regs[CB_SHADER_MASK / 4];
	uint32_t color_control = regs[CB_COLOR_CONTROL / 4];
	bool per_mrt_blend = (color_control >> 7) & 1;

	// SPECIAL_OP: 0 = normal, 1 = disable (no color writes, depth only)
	uint32_t special_op = (color_control >> 4) & 7;
	bool color_disabled = special_op == 1;
	if (special_op > 1) {
		warn_once(0x01000000 | special_op, StringUtils::format("CB special operation %i not implemented", special_op).c_str());
	}
	uint32_t rop3 = (color_control >> 16) & 0xFF;
	if (rop3 != 0xCC) {
		warn_once(0x02000000 | rop3, StringUtils::format("CB ROP3 0x%02X not implemented", rop3).c_str());
	}

	for (int i = 0; i < 8; i++) {
		Target &t = targets[i];
		uint32_t info = regs[CB_COLOR0_INFO / 4 + i];
		uint32_t size = regs[CB_COLOR0_SIZE / 4 + i];
		t.base = regs[CB_COLOR0_BASE / 4 + i] << 8;
		t.mask = (target_mask >> (i * 4)) & (shader_mask >> (i * 4)) & 0xF;
		t.format = (info >> 2) & 0x3F;
		t.enabled = t.base && t.mask && t.format && !color_disabled;
		if (!t.enabled) continue;

		t.endian = info & 3;
		t.tile_mode = (info >> 8) & 0xF;
		t.number_type = (info >> 12) & 7;
		t.comp_swap = (info >> 16) & 3;
		t.pitch = ((size & 0x3FF) + 1) * 8;
		t.height = (((size >> 10) & 0xFFFFF) + 1) * 64 / t.pitch;
		t.slice = regs[CB_COLOR0_VIEW / 4 + i] & 0x7FF;
		t.bpp = GPUTextureUnit::format_bits(t.format);
		t.blend = (color_control >> (8 + i)) & 1;
		t.blend_control = per_mrt_blend ? regs[CB_BLEND0_CONTROL / 4 + i] : regs[CB_BLEND_CONTROL / 4];
		if (!t.bpp) {
			warn_once(0x03000000 | t.format, StringUtils::format("color buffer format 0x%X not implemented", t.format).c_str());
			t.enabled = false;
		}
	}
}

void GPURenderer::setup_depth() {
	uint32_t control = regs[DB_DEPTH_CONTROL / 4];
	uint32_t info = regs[DB_DEPTH_INFO / 4];
	uint32_t size = regs[DB_DEPTH_SIZE / 4];

	if (control & 1) {
		warn_once(0x04000000, "stencil test not implemented");
	}

	depth.test = (control >> 1) & 1;
	depth.write = (control >> 2) & 1;
	depth.func = (control >> 4) & 7;
	depth.clear = regs[DB_RENDER_CONTROL / 4] & 1;
	depth.clear_value = as_float(regs[DB_DEPTH_CLEAR / 4]);
	depth.base = regs[DB_DEPTH_BASE / 4] << 8;
	depth.format = info & 7;
	depth.tile_mode = (info >> 15) & 0xF;
	depth.pitch = ((size & 0x3FF) + 1) * 8;
	depth.height = (((size >> 10) & 0xFFFFF) + 1) * 64 / depth.pitch;

	switch (depth.format) {
		case DEPTH_16: depth.bpp = 16; break;
		case DEPTH_X8_24:
		case DEPTH_8_24:
		case DEPTH_32_FLOAT: depth.bpp = 32; break;
		case DEPTH_X24_8_32_FLOAT: depth.bpp = 64; break;
		default: depth.bpp = 0; break;
	}

	depth.enabled = depth.base && (depth.test || depth.clear);
	if (depth.enabled && !depth.bpp) {
		warn_once(0x05000000 | depth.format, StringUtils::format("depth format %i not implemented", depth.format).c_str());
		depth.enabled = false;
	}
}

void GPURenderer::setup_state() {
	vs_program = regs[SQ_PGM_START_VS / 4] << 8;
	ps_program = regs[SQ_PGM_START_PS / 4] << 8;
	context.regs = regs;
	context.fetch_program = regs[SQ_PGM_START_FS / 4] << 8;

	uint32_t mode = regs[PA_SU_SC_MODE_CNTL / 4];
	cull_front = mode & 1;
	cull_back = (mode >> 1) & 1;
	front_ccw = !((mode >> 2) & 1);
	provoking_last = (mode >> 19) & 1;
	pixel_center = (regs[PA_SU_VTX_CNTL / 4] & 1) ? 0.5f : 0.0f;

	vte_control = regs[PA_CL_VTE_CNTL / 4];
	for (int i = 0; i < 6; i++) {
		viewport[i] = as_float(regs[PA_CL_VPORT_XSCALE_0 / 4 + i]);
	}

	uint32_t alpha = regs[SX_ALPHA_TEST_CONTROL / 4];
	alpha_test = (alpha >> 3) & 1;
	alpha_func = alpha & 7;
	alpha_ref = as_float(regs[SX_ALPHA_REF / 4]);

	// Scissor: screen, window, generic and viewport scissor together
	int32_t x0 = 0, y0 = 0, x1 = 0x4000, y1 = 0x4000;
	intersect(&x0, &y0, &x1, &y1, regs[PA_SC_SCREEN_SCISSOR_TL / 4], regs[PA_SC_SCREEN_SCISSOR_BR / 4], 0x7FFF);
	intersect(&x0, &y0, &x1, &y1, regs[PA_SC_WINDOW_SCISSOR_TL / 4], regs[PA_SC_WINDOW_SCISSOR_BR / 4], 0x3FFF);
	intersect(&x0, &y0, &x1, &y1, regs[PA_SC_GENERIC_SCISSOR_TL / 4], regs[PA_SC_GENERIC_SCISSOR_BR / 4], 0x3FFF);
	intersect(&x0, &y0, &x1, &y1, regs[PA_SC_VPORT_SCISSOR_0_TL / 4], regs[PA_SC_VPORT_SCISSOR_0_BR / 4], 0x3FFF);
	scissor.x0 = x0;
	scissor.y0 = y0;
	scissor.x1 = x1;
	scissor.y1 = y1;
	if (regs[PA_SC_WINDOW_OFFSET / 4]) {
		warn_once(0x06000000, "window offset not implemented");
	}

	// Parameter exports of the vertex shader, by semantic
	for (int i = 0; i < 32; i++) {
		vs_semantic[i] = (regs[SPI_VS_OUT_ID_0 / 4 + i / 4] >> ((i % 4) * 8)) & 0xFF;
	}

	uint32_t in0 = regs[SPI_PS_IN_CONTROL_0 / 4];
	uint32_t in1 = regs[SPI_PS_IN_CONTROL_1 / 4];
	ps_input_count = std::min<uint32_t>(in0 & 0x3F, 32);
	ps_position = (in0 >> 8) & 1;
	ps_position_gpr = (in0 >> 10) & 0x1F;
	ps_face = (in1 >> 8) & 1;
	ps_face_chan = (in1 >> 9) & 3;
	ps_face_all_bits = (in1 >> 11) & 1;
	ps_face_gpr = (in1 >> 12) & 0x1F;
	for (uint32_t i = 0; i < 32; i++) {
		ps_input_cntl[i] = regs[SPI_PS_INPUT_CNTL_0 / 4 + i];
	}

	setup_targets();
	setup_depth();

	// Nothing is written outside of the bound surfaces, so the scan
	// converter does not need to visit those pixels (GX2 leaves the generic
	// scissor at 8192x8192).
	int32_t width = 0, height = 0;
	for (int i = 0; i < 8; i++) {
		if (targets[i].enabled) {
			width = std::max(width, (int32_t)targets[i].pitch);
			height = std::max(height, (int32_t)targets[i].height);
		}
	}
	if (depth.enabled) {
		width = std::max(width, (int32_t)depth.pitch);
		height = std::max(height, (int32_t)depth.height);
	}
	scissor.x1 = std::min(scissor.x1, width);
	scissor.y1 = std::min(scissor.y1, height);
}

uint32_t GPURenderer::fetch_index(const Draw &draw, uint32_t i) {
	if (!draw.indexed) return i;
	if (draw.immediate) {
		if (draw.index_type == 1) return draw.immediate[i];
		return (draw.immediate[i / 2] >> ((i % 2) * 16)) & 0xFFFF; // [V] first index in the low half
	}

	uint32_t size = draw.index_type == 1 ? 4 : 2;
	uint8_t data[4];
	physmem->read(draw.index_addr + i * size, data, size);
	swap_bytes(data, size, draw.index_swap);
	if (size == 4) return data[0] | (data[1] << 8) | (data[2] << 16) | ((uint32_t)data[3] << 24);
	return data[0] | (data[1] << 8);
}

bool GPURenderer::shade_vertex(uint32_t index, uint32_t instance, Vertex *vertex) {
	uint32_t num_gprs = std::min<uint32_t>(regs[SQ_PGM_RESOURCES_VS / 4] & 0xFF, MAX_GPRS);
	for (uint32_t i = 0; i < std::max<uint32_t>(num_gprs, 1); i++) {
		gprs[i] = GPUVector{{0, 0, 0, 0}};
	}
	// [V] vertex id in R0.x, instance id in R0.w (R6xx fetch shader convention)
	gprs[0].v[0] = index + regs[VGT_INDX_OFFSET / 4];
	gprs[0].v[3] = instance;

	GPUShader::Exports exports;
	exports.pos_mask = 0;
	exports.param_mask = 0;
	exports.pixel_mask = 0;
	exports.killed = false;
	shader.run(context, GPUShader::TYPE_VERTEX, vs_program, gprs.data(), &exports);

	if (!(exports.pos_mask & 1)) {
		warn_once(0x07000000, "vertex shader without position export");
		return false;
	}

	float x = as_float(exports.pos[0].v[0]);
	float y = as_float(exports.pos[0].v[1]);
	float z = as_float(exports.pos[0].v[2]);
	float w = as_float(exports.pos[0].v[3]);

	// PA_CL_VTE_CNTL: VTX_XY_FMT (8), VTX_Z_FMT (9): coordinates are not
	// divided by w; VTX_W0_FMT (10): w is not 1/w yet [R: R6xx register
	// reference; GX2 and r600 drivers always set it].
	float inv_w = (vte_control >> 10) & 1 ? 1.0f / w : w;
	if (!((vte_control >> 8) & 1)) {
		if (!(w > 0)) return false; // [V] behind the eye, no near plane clipping
		x *= inv_w;
		y *= inv_w;
	}
	if (!((vte_control >> 9) & 1)) z *= inv_w;

	// Viewport: scale and offset enables in bits 0-5
	if (vte_control & 1) x *= viewport[0];
	if (vte_control & 2) x += viewport[1];
	if (vte_control & 4) y *= viewport[2];
	if (vte_control & 8) y += viewport[3];
	if (vte_control & 16) z *= viewport[4];
	if (vte_control & 32) z += viewport[5];

	vertex->x = x;
	vertex->y = y;
	vertex->z = z;
	vertex->inv_w = inv_w;
	vertex->param_mask = exports.param_mask;
	memcpy(vertex->param, exports.param, sizeof(exports.param));
	return true;
}

void GPURenderer::draw(const uint32_t *regs, const Draw &draw) {
	auto start = std::chrono::steady_clock::now();
	draw_triangles(regs, draw);
	total_time += std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
	total_pixels += stat_pixels;
	if (draw_count % 1024 == 0) {
		Logger::info("GPU renderer: %i draws, %i pixels, %i ms", draw_count, (int)total_pixels, (int)(total_time * 1000));
	}
}

void GPURenderer::draw_triangles(const uint32_t *regs, const Draw &draw) {
	this->regs = regs;
	setup_state();
	log_draw(draw);
	draw_count++;
	stat_pixels = 0;
	stat_writes = 0;
	stat_color = GPUVector{{0, 0, 0, 0}};
	stat_vertices.clear();

	bool any_target = depth.enabled && depth.write;
	for (int i = 0; i < 8; i++) any_target |= targets[i].enabled;
	if (!any_target || !draw.count) return;

	uint32_t prim = regs[VGT_PRIMITIVE_TYPE / 4] & 0x3F;
	if (prim != PRIM_TRILIST && prim != PRIM_TRISTRIP && prim != PRIM_TRIFAN &&
		prim != PRIM_RECTLIST && prim != PRIM_QUADLIST) {
		warn_once(0x08000000 | prim, StringUtils::format("primitive type 0x%X not implemented", prim).c_str());
		return;
	}

	for (uint32_t instance = 0; instance < std::max<uint32_t>(draw.instances, 1); instance++) {
		// Every vertex is shaded once per instance (post transform cache)
		std::map<uint32_t, Vertex> cache;
		std::vector<const Vertex *> vertices(draw.count);
		for (uint32_t i = 0; i < draw.count; i++) {
			uint32_t index = fetch_index(draw, i);
			auto it = cache.find(index);
			if (it == cache.end()) {
				Vertex vertex;
				if (!shade_vertex(index, instance, &vertex)) {
					vertices[i] = nullptr;
					continue;
				}
				it = cache.emplace(index, vertex).first;
				if (logging && stat_vertices.size() < 400) {
					stat_vertices += StringUtils::format(" (%f %f %f)", vertex.x, vertex.y, vertex.z);
				}
			}
			vertices[i] = &it->second;
		}

		auto triangle = [&](uint32_t a, uint32_t b, uint32_t c) {
			if (vertices[a] && vertices[b] && vertices[c]) {
				draw_triangle(vertices[a], vertices[b], vertices[c], false);
			}
		};

		if (prim == PRIM_TRILIST) {
			for (uint32_t i = 0; i + 2 < draw.count; i += 3) triangle(i, i + 1, i + 2);
		}
		else if (prim == PRIM_TRISTRIP) {
			for (uint32_t i = 0; i + 2 < draw.count; i++) {
				if (i & 1) triangle(i + 1, i, i + 2);
				else triangle(i, i + 1, i + 2);
			}
		}
		else if (prim == PRIM_TRIFAN) {
			for (uint32_t i = 1; i + 1 < draw.count; i++) triangle(0, i, i + 1);
		}
		else if (prim == PRIM_QUADLIST) {
			for (uint32_t i = 0; i + 3 < draw.count; i += 4) {
				triangle(i, i + 1, i + 2);
				triangle(i, i + 2, i + 3);
			}
		}
		else if (prim == PRIM_RECTLIST) {
			for (uint32_t i = 0; i + 2 < draw.count; i += 3) {
				if (vertices[i] && vertices[i + 1] && vertices[i + 2]) {
					draw_rect(vertices[i], vertices[i + 1], vertices[i + 2]);
				}
			}
		}

		rasterize();
	}

	if (logging) {
		Logger::info(
			"GPU draw %i: %i pixels, %i writes, first color %08X %08X %08X %08X, vertices%s",
			draw_count - 1, stat_pixels, stat_writes, stat_color.v[0], stat_color.v[1],
			stat_color.v[2], stat_color.v[3], stat_vertices
		);
	}
}

// RECTLIST: three corners of a screen aligned rectangle, the fourth one is
// derived. The corner with the right angle is the one that shares x with one
// and y with the other vertex.
void GPURenderer::draw_rect(const Vertex *v0, const Vertex *v1, const Vertex *v2) {
	const Vertex *v[3] = {v0, v1, v2};
	int corner = 0;
	for (int i = 0; i < 3; i++) {
		const Vertex *a = v[(i + 1) % 3], *b = v[(i + 2) % 3];
		bool shares_x = v[i]->x == a->x || v[i]->x == b->x;
		bool shares_y = v[i]->y == a->y || v[i]->y == b->y;
		if (shares_x && shares_y) {
			corner = i;
			break;
		}
	}
	const Vertex *c = v[corner], *a = v[(corner + 1) % 3], *b = v[(corner + 2) % 3];

	Vertex d;
	d.x = a->x + b->x - c->x;
	d.y = a->y + b->y - c->y;
	d.z = a->z + b->z - c->z;
	d.inv_w = a->inv_w + b->inv_w - c->inv_w;
	d.param_mask = a->param_mask & b->param_mask & c->param_mask;
	for (int p = 0; p < 32; p++) {
		for (int i = 0; i < 4; i++) {
			d.param[p].v[i] = as_bits(as_float(a->param[p].v[i]) + as_float(b->param[p].v[i]) - as_float(c->param[p].v[i]));
		}
	}

	extra_vertices.push_back(d);
	draw_triangle(c, a, b, true);
	draw_triangle(a, &extra_vertices.back(), b, true);
}

void GPURenderer::draw_triangle(const Vertex *v0, const Vertex *v1, const Vertex *v2, bool rect) {
	Triangle triangle;
	triangle.v[0] = v0;
	triangle.v[1] = v1;
	triangle.v[2] = v2;
	triangle.rect = rect;
	triangles.push_back(triangle);
}

// Shades the triangles of the current instance, in order
void GPURenderer::rasterize() {
	uint64_t area = 0;
	for (const Triangle &t : triangles) {
		float minx = std::min({t.v[0]->x, t.v[1]->x, t.v[2]->x});
		float maxx = std::max({t.v[0]->x, t.v[1]->x, t.v[2]->x});
		float miny = std::min({t.v[0]->y, t.v[1]->y, t.v[2]->y});
		float maxy = std::max({t.v[0]->y, t.v[1]->y, t.v[2]->y});
		float w = std::max(0.0f, std::min(maxx, (float)scissor.x1) - std::max(minx, (float)scissor.x0));
		float h = std::max(0.0f, std::min(maxy, (float)scissor.y1) - std::max(miny, (float)scissor.y0));
		if (std::isfinite(w) && std::isfinite(h)) area += (uint64_t)w * (uint64_t)h;
	}

	int rows = area >= PARALLEL_MIN_PIXELS ? pool.size() : 1;
	for (int i = 0; i < rows; i++) {
		workers[i].pixels = 0;
		workers[i].writes = 0;
	}
	auto task = [&](int row) {
		for (const Triangle &t : triangles) {
			rasterize_triangle(t, workers[row], row, rows);
		}
	};
	if (rows == 1) task(0);
	else pool.run(task);

	for (int i = 0; i < rows; i++) {
		if (!stat_writes && workers[i].writes) stat_color = workers[i].color;
		stat_pixels += workers[i].pixels;
		stat_writes += workers[i].writes;
	}
	triangles.clear();
	extra_vertices.clear();
}

// Shades the pixels of the rows y with y % rows == row
void GPURenderer::rasterize_triangle(const Triangle &triangle, Worker &worker, int row, int rows) {
	const Vertex *v0 = triangle.v[0], *v1 = triangle.v[1], *v2 = triangle.v[2];
	bool rect = triangle.rect;
	float area = (v1->x - v0->x) * (v2->y - v0->y) - (v1->y - v0->y) * (v2->x - v0->x);
	if (area == 0 || std::isnan(area)) return;

	// [V] window coordinates have y pointing down, so a triangle that is
	// counter-clockwise on the screen has a negative area here
	bool ccw = area < 0;
	bool front = ccw == front_ccw;
	if (!rect) {
		if (front && cull_front) return;
		if (!front && cull_back) return;
	}

	const Vertex *v[3] = {v0, v1, v2};
	if (area < 0) {
		std::swap(v[1], v[2]);
		area = -area;
	}

	float minx = std::min({v[0]->x, v[1]->x, v[2]->x});
	float maxx = std::max({v[0]->x, v[1]->x, v[2]->x});
	float miny = std::min({v[0]->y, v[1]->y, v[2]->y});
	float maxy = std::max({v[0]->y, v[1]->y, v[2]->y});

	int32_t x0 = scissor.x0, y0 = scissor.y0, x1 = scissor.x1, y1 = scissor.y1;
	x0 = std::max(x0, (int32_t)std::max(-16384.0f, std::floor(minx - pixel_center)));
	y0 = std::max(y0, (int32_t)std::max(-16384.0f, std::floor(miny - pixel_center)));
	x1 = std::min(x1, (int32_t)std::min(16384.0f, std::ceil(maxx - pixel_center) + 1));
	y1 = std::min(y1, (int32_t)std::min(16384.0f, std::ceil(maxy - pixel_center) + 1));
	if (x0 >= x1 || y0 >= y1) return;

	// Edge i is opposite of vertex i. Pixels on an edge belong to the
	// triangle on one side only (top-left rule).
	struct Edge {
		float a, b, c;
		bool inclusive;
	};
	Edge edges[3];
	for (int i = 0; i < 3; i++) {
		const Vertex *p = v[(i + 1) % 3], *q = v[(i + 2) % 3];
		float dx = q->x - p->x, dy = q->y - p->y;
		edges[i].a = -dy;
		edges[i].b = dx;
		edges[i].c = dy * p->x - dx * p->y;
		edges[i].inclusive = dy < 0 || (dy == 0 && dx > 0);
	}

	const Vertex *provoking = provoking_last ? v2 : v0;
	const Vertex *ordered[4] = {v[0], v[1], v[2], provoking};

	int32_t first = y0 + ((row - y0 % rows) % rows + rows) % rows;
	for (int32_t y = first; y < y1; y += rows) {
		float py = y + pixel_center;
		for (int32_t x = x0; x < x1; x++) {
			float px = x + pixel_center;
			float w[3];
			bool inside = true;
			for (int i = 0; i < 3 && inside; i++) {
				w[i] = edges[i].a * px + edges[i].b * py + edges[i].c;
				inside = w[i] > 0 || (w[i] == 0 && edges[i].inclusive);
			}
			if (!inside) continue;

			float bary_linear[3] = {w[0] / area, w[1] / area, w[2] / area};
			float z = bary_linear[0] * v[0]->z + bary_linear[1] * v[1]->z + bary_linear[2] * v[2]->z;

			float bary[3];
			float sum = 0;
			for (int i = 0; i < 3; i++) {
				bary[i] = bary_linear[i] * v[i]->inv_w;
				sum += bary[i];
			}
			for (int i = 0; i < 3; i++) bary[i] = sum != 0 ? bary[i] / sum : bary_linear[i];

			worker.pixels++;
			shade_pixel(worker, x, y, z, bary, bary_linear, ordered, front);
		}
	}
}

void GPURenderer::shade_pixel(Worker &worker, int32_t x, int32_t y, float z, const float *bary, const float *bary_linear,
	const Vertex *const *v, bool front)
{
	uint32_t num_gprs = std::min<uint32_t>(regs[SQ_PGM_RESOURCES_PS / 4] & 0xFF, MAX_GPRS);
	for (uint32_t i = ps_input_count; i < num_gprs; i++) {
		worker.gprs[i] = GPUVector{{0, 0, 0, 0}};
	}

	// Interpolated inputs: SPI_PS_INPUT_CNTL_n selects the parameter by
	// semantic: SEMANTIC (7-0), DEFAULT_VAL (9-8), FLAT_SHADE (10),
	// SEL_LINEAR (12)
	for (uint32_t i = 0; i < ps_input_count; i++) {
		uint32_t cntl = ps_input_cntl[i];
		uint32_t semantic = cntl & 0xFF;
		int param = -1;
		for (int p = 0; p < 32; p++) {
			if ((v[0]->param_mask >> p) & 1 && vs_semantic[p] == semantic) {
				param = p;
				break;
			}
		}

		GPUVector &gpr = worker.gprs[i];
		if (param < 0) {
			uint32_t def = (cntl >> 8) & 3;
			uint32_t xyz = def >= 2 ? FLOAT_ONE : 0;
			gpr.v[0] = gpr.v[1] = gpr.v[2] = xyz;
			gpr.v[3] = def & 1 ? FLOAT_ONE : 0;
			continue;
		}

		if ((cntl >> 10) & 1) {
			gpr = v[3]->param[param];
			continue;
		}
		const float *b = (cntl >> 12) & 1 ? bary_linear : bary;
		for (int c = 0; c < 4; c++) {
			float value = 0;
			for (int k = 0; k < 3; k++) value += b[k] * as_float(v[k]->param[param].v[c]);
			gpr.v[c] = as_bits(value);
		}
	}

	if (ps_position) {
		GPUVector &gpr = worker.gprs[ps_position_gpr];
		gpr.v[0] = as_bits(x + pixel_center);
		gpr.v[1] = as_bits(y + pixel_center);
		gpr.v[2] = as_bits(z);
		gpr.v[3] = as_bits(bary[0] * v[0]->inv_w + bary[1] * v[1]->inv_w + bary[2] * v[2]->inv_w);
	}
	if (ps_face) {
		// [V] front facing: 1.0 (or all bits set) / back facing: 0
		uint32_t value = front ? (ps_face_all_bits ? 0xFFFFFFFF : FLOAT_ONE) : 0;
		worker.gprs[ps_face_gpr].v[ps_face_chan] = value;
	}

	GPUShader::Exports exports;
	exports.pos_mask = 0;
	exports.param_mask = 0;
	exports.pixel_mask = 0;
	exports.killed = false;
	shader.run(context, GPUShader::TYPE_PIXEL, ps_program, worker.gprs.data(), &exports);
	if (exports.killed) return;

	if (alpha_test && (exports.pixel_mask & 1)) {
		if (!compare(alpha_func, as_float(exports.pixel[0].v[3]), alpha_ref)) return;
	}

	if (!depth_test(x, y, z)) return;

	for (int i = 0; i < 8; i++) {
		if (targets[i].enabled && (exports.pixel_mask >> i) & 1) {
			if (!worker.writes++) worker.color = exports.pixel[i];
			write_target(targets[i], x, y, exports.pixel[i]);
		}
	}
}

bool GPURenderer::depth_test(int32_t x, int32_t y, float z) {
	if (!depth.enabled) return true;
	if (x < 0 || y < 0 || (uint32_t)x >= depth.pitch || (uint32_t)y >= depth.height) return true;

	GPUTiling::Surface surface;
	surface.base = depth.base;
	surface.pitch = depth.pitch;
	surface.height = depth.height;
	surface.bpp = depth.bpp;
	surface.tile_mode = depth.tile_mode;
	surface.tile_type = GPUTiling::TILE_DEPTH_SAMPLE_ORDER;
	uint32_t addr = tiling->address(surface, x, y);

	uint8_t data[8];
	physmem->read(addr, data, depth.bpp / 8);
	uint32_t raw = data[0] | (data[1] << 8) | (data[2] << 16) | ((uint32_t)data[3] << 24);

	float stored;
	switch (depth.format) {
		case DEPTH_16: stored = (raw & 0xFFFF) / 65535.0f; break;
		case DEPTH_X8_24:
		case DEPTH_8_24: stored = (raw & 0xFFFFFF) / 16777215.0f; break;
		default: stored = as_float(raw); break;
	}

	if (depth.clear) z = depth.clear_value;
	else if (depth.test && !compare(depth.func, z, stored)) return false;

	if (depth.write || depth.clear) {
		z = std::max(0.0f, std::min(z, 1.0f));
		switch (depth.format) {
			case DEPTH_16:
				raw = (raw & 0xFFFF0000) | (uint32_t)std::nearbyint(z * 65535.0f);
				break;
			case DEPTH_X8_24:
			case DEPTH_8_24:
				raw = (raw & 0xFF000000) | (uint32_t)std::nearbyint(z * 16777215.0f);
				break;
			default:
				raw = as_bits(z);
				break;
		}
		data[0] = raw;
		data[1] = raw >> 8;
		data[2] = raw >> 16;
		data[3] = raw >> 24;
		physmem->write(addr, data, depth.bpp == 16 ? 2 : 4);
	}
	return true;
}

static float blend_factor(uint32_t factor, int c, const float *src, const float *dst, const float *constant) {
	switch (factor) {
		case 0: return 0;
		case 1: return 1;
		case 2: return src[c];
		case 3: return 1 - src[c];
		case 4: return src[3];
		case 5: return 1 - src[3];
		case 6: return dst[3];
		case 7: return 1 - dst[3];
		case 8: return dst[c];
		case 9: return 1 - dst[c];
		case 10: return c == 3 ? 1 : std::min(src[3], 1 - dst[3]);
		case 13: return constant[c];
		case 14: return 1 - constant[c];
		case 15: return constant[3];
		case 16: return 1 - constant[3];
	}
	return 1;
}

static float blend_combine(uint32_t func, float src, float dst) {
	switch (func) {
		case 0: return src + dst;
		case 1: return src - dst;
		case 2: return std::min(src, dst);
		case 3: return std::max(src, dst);
		case 4: return dst - src;
	}
	return src + dst;
}

void GPURenderer::write_target(const Target &target, int32_t x, int32_t y, const GPUVector &color) {
	if (x < 0 || y < 0 || (uint32_t)x >= target.pitch || (uint32_t)y >= target.height) return;

	GPUTextureUnit::Element element;
	element.format = target.format;
	element.srgb = target.number_type == NUMBER_SRGB;
	bool sign = target.number_type == NUMBER_SNORM || target.number_type == NUMBER_SSCALED || target.number_type == NUMBER_SINT;
	for (int i = 0; i < 4; i++) element.format_signed[i] = sign;
	if (target.number_type == NUMBER_UINT || target.number_type == NUMBER_SINT) element.num_format = GPUTextureUnit::NUM_INT;
	else if (target.number_type == NUMBER_USCALED || target.number_type == NUMBER_SSCALED) element.num_format = GPUTextureUnit::NUM_SCALED;
	else element.num_format = GPUTextureUnit::NUM_NORM;

	GPUTiling::Surface surface;
	surface.base = target.base;
	surface.pitch = target.pitch;
	surface.height = target.height;
	surface.bpp = target.bpp;
	surface.tile_mode = target.tile_mode;
	surface.tile_type = GPUTiling::TILE_DISPLAYABLE;
	uint32_t addr = tiling->address(surface, x, y, target.slice);
	uint32_t bytes = target.bpp / 8;

	// COMP_SWAP: which shader output goes to the memory components x-w [R]
	static const int SWAP[4][4] = {
		{0, 1, 2, 3}, // STD: RGBA
		{2, 1, 0, 3}, // ALT: BGRA
		{3, 2, 1, 0}, // STD_REV: ABGR
		{3, 0, 1, 2}  // ALT_REV: ARGB
	};
	const int *swap = SWAP[target.comp_swap];
	if (target.comp_swap && bytes < 4) {
		warn_once(0x09000000 | target.format, "component swap of a small color format [V]");
	}

	uint8_t data[16];
	uint32_t old[4] = {0};
	bool read = target.blend || target.mask != 0xF;
	if (read) {
		physmem->read(addr, data, bytes);
		swap_bytes(data, bytes, target.endian);
		GPUTextureUnit::decode(element, data, old);
	}

	// In shader order (RGBA)
	uint32_t src[4], dst[4];
	for (int c = 0; c < 4; c++) {
		src[c] = color.v[c];
		dst[c] = old[c];
	}
	uint32_t dst_rgba[4];
	for (int c = 0; c < 4; c++) dst_rgba[swap[c]] = dst[c];

	uint32_t out_rgba[4];
	if (target.blend && element.num_format != GPUTextureUnit::NUM_INT) {
		float s[4], d[4], k[4], r[4];
		for (int c = 0; c < 4; c++) {
			s[c] = as_float(src[c]);
			d[c] = as_float(dst_rgba[c]);
			k[c] = as_float(regs[CB_BLEND_RED / 4 + c]);
		}
		uint32_t b = target.blend_control;
		uint32_t color_src = b & 0x1F, color_func = (b >> 5) & 7, color_dst = (b >> 8) & 0x1F;
		uint32_t alpha_src = color_src, alpha_func = color_func, alpha_dst = color_dst;
		if ((b >> 29) & 1) {
			alpha_src = (b >> 16) & 0x1F;
			alpha_func = (b >> 21) & 7;
			alpha_dst = (b >> 24) & 0x1F;
		}
		for (int c = 0; c < 4; c++) {
			uint32_t fs = c == 3 ? alpha_src : color_src;
			uint32_t fd = c == 3 ? alpha_dst : color_dst;
			uint32_t fn = c == 3 ? alpha_func : color_func;
			float a = s[c], bb = d[c];
			if (fn <= 1 || fn == 4) {
				a *= blend_factor(fs, c, s, d, k);
				bb *= blend_factor(fd, c, s, d, k);
			}
			r[c] = blend_combine(fn, a, bb);
			out_rgba[c] = as_bits(r[c]);
		}
	}
	else {
		for (int c = 0; c < 4; c++) out_rgba[c] = src[c];
	}

	for (int c = 0; c < 4; c++) {
		if (!((target.mask >> c) & 1)) out_rgba[c] = dst_rgba[c];
	}

	uint32_t out[4];
	for (int c = 0; c < 4; c++) out[c] = out_rgba[swap[c]];

	if (!GPUTextureUnit::encode(element, out, data)) return;
	swap_bytes(data, bytes, target.endian);
	physmem->write(addr, data, bytes);
}
