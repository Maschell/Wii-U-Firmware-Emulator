#include "hardware/gpurender.h"
#include "hardware/gpuregs.h"
#include "hardware/gputiling.h"

#include "common/logger.h"
#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>
#include <chrono>
#include <map>

#include <cmath>
#include <cstring>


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
	pool(raster_threads()),
	warnings("GPU renderer")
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
	warnings.reset();
	draw_count = 0;
	log_budget = DRAW_LOG_LIMIT;
	logging = false;
	total_pixels = 0;
	total_time = 0;
}

void GPURenderer::warn_once(uint32_t key, const char *message) {
	warnings.warn(key, message);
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
		state.viewport[0], state.viewport[1], state.viewport[2], state.viewport[3], state.scissor.x0, state.scissor.y0, state.scissor.x1, state.scissor.y1,
		regs[CB_SHADER_MASK / 4], regs[SQ_PGM_EXPORTS_PS / 4], state.ps_input_count
	);
}

void GPURenderer::setup_state() {
	vs_program = regs[SQ_PGM_START_VS / 4] << 8;
	ps_program = regs[SQ_PGM_START_PS / 4] << 8;
	context.regs = regs;
	context.fetch_program = regs[SQ_PGM_START_FS / 4] << 8;
	state.read(regs, warnings);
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
	// [V] vertex id in R0.x, instance id in R0.w (R6xx fetch shader convention).
	// R0.y and R0.z hold the instance id divided by VGT_INSTANCE_STEP_RATE_0
	// and _1: GX2 fetch shaders read per instance attributes with a divisor
	// other than 1 through them (fetch shader dumps and values of the
	// gx2t_vertex inst_div2/3 cases on the console) [V]
	gprs[0].v[0] = index + regs[VGT_INDX_OFFSET / 4];
	uint32_t rate0 = regs[VGT_INSTANCE_STEP_RATE_0 / 4], rate1 = regs[VGT_INSTANCE_STEP_RATE_1 / 4];
	gprs[0].v[1] = rate0 ? instance / rate0 : 0;
	gprs[0].v[2] = rate1 ? instance / rate1 : 0;
	gprs[0].v[3] = instance;

	GPUShader::Exports exports;
	exports.pos_mask = 0;
	exports.param_mask = 0;
	exports.pixel_mask = 0;
	exports.killed = false;
	exports.depth_written = false;
	shader.run(context, GPUShader::TYPE_VERTEX, vs_program, gprs.data(), &exports);

	if (!(exports.pos_mask & 1)) {
		warn_once(0x07000000, "vertex shader without position export");
		return false;
	}

	for (int i = 0; i < 4; i++) vertex->clip[i] = as_float(exports.pos[0].v[i]);
	vertex->param_mask = exports.param_mask;
	memcpy(vertex->param, exports.param, sizeof(exports.param));
	project(vertex);
	return true;
}

// Clip space to window coordinates
void GPURenderer::project(Vertex *vertex) {
	float x = vertex->clip[0];
	float y = vertex->clip[1];
	float z = vertex->clip[2];
	float w = vertex->clip[3];

	// PA_CL_VTE_CNTL: VTX_XY_FMT (8), VTX_Z_FMT (9): coordinates are not
	// divided by w; VTX_W0_FMT (10): w is not 1/w yet [R: R6xx register
	// reference; GX2 and r600 drivers always set it].
	float inv_w = (state.vte_control >> 10) & 1 ? 1.0f / w : w;
	if (!((state.vte_control >> 8) & 1)) {
		x *= inv_w;
		y *= inv_w;
	}
	if (!((state.vte_control >> 9) & 1)) z *= inv_w;

	// Viewport: scale and offset enables in bits 0-5
	if (state.vte_control & 1) x *= state.viewport[0];
	if (state.vte_control & 2) x += state.viewport[1];
	if (state.vte_control & 4) y *= state.viewport[2];
	if (state.vte_control & 8) y += state.viewport[3];
	if (state.vte_control & 16) z *= state.viewport[4];
	if (state.vte_control & 32) z += state.viewport[5];

	vertex->x = state.snap(x);
	vertex->y = state.snap(y);
	vertex->z = z;
	vertex->inv_w = inv_w;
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

	// A draw without colour output still writes depth and stencil (shadow
	// volumes) [V console, gx2t_depthstencil shadow_*]
	bool any_target = state.depth.enabled && (state.depth.write || state.depth.stencil || state.depth.clear || state.depth.stencil_clear);
	for (int i = 0; i < 8; i++) any_target |= state.targets[i].enabled;
	if (!any_target || !draw.count) return;

	uint32_t prim = regs[VGT_PRIMITIVE_TYPE / 4] & 0x3F;
	if (prim != PRIM_POINTLIST && prim != PRIM_LINELIST && prim != PRIM_LINESTRIP && prim != PRIM_LINELOOP &&
		prim != PRIM_TRILIST && prim != PRIM_TRISTRIP && prim != PRIM_TRIFAN &&
		prim != PRIM_RECTLIST && prim != PRIM_QUADLIST && prim != PRIM_QUADSTRIP) {
		warn_once(0x08000000 | prim, StringUtils::format("primitive type 0x%X not implemented", prim).c_str());
		return;
	}

	// PA_CL_CLIP_CNTL: UCP_ENA_0-5 (5-0), DX_RASTERIZATION_KILL (22) [R] R6xx
	// register reference
	if (state.clip_control & 0x3F) {
		warn_once(0x0B000000, "user clip planes not implemented");
	}
	if ((state.clip_control >> 22) & 1) return;
	// PA_SU_SC_MODE_CNTL.POLY_OFFSET_PARA_ENABLE (13): polygon offset of points
	// and lines [R] R6xx register reference
	if ((regs[PA_SU_SC_MODE_CNTL / 4] >> 13) & 1) {
		warn_once(0x0D000000, "polygon offset of points and lines not implemented");
	}
	if (prim == PRIM_POINTLIST && (regs[PA_CL_VS_OUT_CNTL / 4] & 1)) {
		warn_once(0x0C000000, "point size from the vertex shader not implemented");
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
				draw_polygon(vertices[a], vertices[b], vertices[c]);
			}
		};
		auto line = [&](uint32_t a, uint32_t b) {
			if (vertices[a] && vertices[b]) draw_line(vertices[a], vertices[b]);
		};

		if (prim == PRIM_POINTLIST) {
			for (uint32_t i = 0; i < draw.count; i++) {
				if (vertices[i]) draw_point(vertices[i]);
			}
		}
		else if (prim == PRIM_LINELIST) {
			for (uint32_t i = 0; i + 1 < draw.count; i += 2) line(i, i + 1);
		}
		else if (prim == PRIM_LINESTRIP || prim == PRIM_LINELOOP) {
			for (uint32_t i = 0; i + 1 < draw.count; i++) line(i, i + 1);
			if (prim == PRIM_LINELOOP && draw.count > 2) line(draw.count - 1, 0);
		}
		else if (prim == PRIM_QUADSTRIP) {
			// Quad i: vertices 2i, 2i + 1, 2i + 3, 2i + 2 [V]
			for (uint32_t i = 0; i + 3 < draw.count; i += 2) {
				triangle(i, i + 1, i + 3);
				triangle(i, i + 3, i + 2);
			}
		}
		else if (prim == PRIM_TRILIST) {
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
	// a + (b - c): no overflow for large values (clear colors as depth)
	d.x = a->x + (b->x - c->x);
	d.y = a->y + (b->y - c->y);
	d.z = a->z + (b->z - c->z);
	d.inv_w = a->inv_w + (b->inv_w - c->inv_w);
	d.param_mask = a->param_mask & b->param_mask & c->param_mask;
	for (int p = 0; p < 32; p++) {
		for (int i = 0; i < 4; i++) {
			d.param[p].v[i] = as_bits(as_float(a->param[p].v[i]) + (as_float(b->param[p].v[i]) - as_float(c->param[p].v[i])));
		}
	}

	extra_vertices.push_back(d);
	draw_triangle(c, a, b, true);
	draw_triangle(a, &extra_vertices.back(), b, true);
}

// PA_CL_CLIP_CNTL.CLIP_DISABLE (16) [R] R6xx register reference. Without the
// division by w (VTE VTX_XY_FMT) the coordinates are window coordinates.
bool GPURenderer::clipping() const {
	return !((state.clip_control >> 16) & 1) && !((state.vte_control >> 8) & 1);
}

// Clips a polygon (closed) or a line in clip space. The z planes match the
// console with DX_CLIP_SPACE_DEF (19) off: -w <= z <= w, as GX2 sets it [V
// console, gx2t_raster clip_z]; ZCLIP_NEAR_DISABLE (26) and ZCLIP_FAR_DISABLE
// (27) turn them off [R] R6xx register reference. The x and y planes are the
// guard band: -GB_HORZ_CLIP_ADJ * w <= x <= GB_HORZ_CLIP_ADJ * w, the same for
// y [R] R6xx register reference. Outside of the viewport they do not change
// which pixels are covered, but keep w positive, so that a vertex behind the
// eye gives the part of the primitive in front of it [V console, gx2t_raster
// clip_w].
void GPURenderer::clip(std::vector<const Vertex *> &polygon, bool closed) {
	struct Plane {
		float x, y, z, w, c; // inside: x * cx + y * cy + z * cz + w * cw - c >= 0
	};
	std::vector<Plane> planes;
	if (!((state.clip_control >> 26) & 1)) {
		bool dx = (state.clip_control >> 19) & 1;
		planes.push_back(Plane{0, 0, 1, dx ? 0.0f : 1.0f, 0});
	}
	if (!((state.clip_control >> 27) & 1)) planes.push_back(Plane{0, 0, -1, 1, 0});
	float band_x = as_float(regs[PA_CL_GB_HORZ_CLIP_ADJ / 4]);
	float band_y = as_float(regs[PA_CL_GB_VERT_CLIP_ADJ / 4]);
	planes.push_back(Plane{-1, 0, 0, band_x, 0});
	planes.push_back(Plane{1, 0, 0, band_x, 0});
	planes.push_back(Plane{0, -1, 0, band_y, 0});
	planes.push_back(Plane{0, 1, 0, band_y, 0});
	planes.push_back(Plane{0, 0, 0, 1, 1e-20f});

	auto distance = [](const Plane &p, const Vertex *v) {
		return p.x * v->clip[0] + p.y * v->clip[1] + p.z * v->clip[2] + p.w * v->clip[3] - p.c;
	};
	auto intersect = [&](const Vertex *a, const Vertex *b, float da, float db) {
		float t = da / (da - db);
		Vertex v;
		for (int i = 0; i < 4; i++) v.clip[i] = a->clip[i] + t * (b->clip[i] - a->clip[i]);
		v.param_mask = a->param_mask & b->param_mask;
		for (int p = 0; p < 32; p++) {
			for (int c = 0; c < 4; c++) {
				float pa = as_float(a->param[p].v[c]), pb = as_float(b->param[p].v[c]);
				v.param[p].v[c] = as_bits(pa + t * (pb - pa));
			}
		}
		project(&v);
		extra_vertices.push_back(v);
		return (const Vertex *)&extra_vertices.back();
	};

	for (const Plane &plane : planes) {
		if (polygon.empty()) return;
		bool inside = true;
		for (const Vertex *v : polygon) inside &= distance(plane, v) >= 0;
		if (inside) continue;

		std::vector<const Vertex *> result;
		size_t n = polygon.size();
		size_t edges = closed ? n : n - 1;
		for (size_t i = 0; i < edges; i++) {
			const Vertex *a = polygon[i], *b = polygon[(i + 1) % n];
			float da = distance(plane, a), db = distance(plane, b);
			if (closed) {
				// Sutherland-Hodgman
				if (da >= 0) result.push_back(a);
				if ((da >= 0) != (db >= 0)) result.push_back(intersect(a, b, da, db));
			}
			else {
				if (da < 0 && db < 0) {
					polygon.clear();
					return;
				}
				result.push_back(da >= 0 ? a : intersect(a, b, da, db));
				result.push_back(db >= 0 ? b : intersect(a, b, da, db));
			}
		}
		polygon = result;
	}
}

// A triangle of the primitive: clipped, then drawn as triangles or, with
// POLY_MODE, as the points or lines of the polygon
void GPURenderer::draw_polygon(const Vertex *v0, const Vertex *v1, const Vertex *v2) {
	std::vector<const Vertex *> polygon = {v0, v1, v2};
	if (clipping()) clip(polygon, true);
	else if (!((state.vte_control >> 8) & 1)) {
		for (const Vertex *v : polygon) {
			if (!(v->clip[3] > 0)) return; // [V] behind the eye
		}
	}
	if (polygon.size() < 3) return;

	if (state.poly_mode) {
		// Facing like rasterize_triangle: window coordinates have y pointing down
		float area = 0;
		for (size_t i = 0; i < polygon.size(); i++) {
			const Vertex *a = polygon[i], *b = polygon[(i + 1) % polygon.size()];
			area += a->x * b->y - b->x * a->y;
		}
		if (area == 0) return;
		bool front = (area < 0) == state.front_ccw;
		if ((front && state.cull_front) || (!front && state.cull_back)) return;
		uint32_t type = state.poly_type[front ? 0 : 1];
		if (type == 0) {
			for (const Vertex *v : polygon) draw_point(v);
			return;
		}
		if (type == 1) {
			for (size_t i = 0; i < polygon.size(); i++) draw_line(polygon[i], polygon[(i + 1) % polygon.size()]);
			return;
		}
	}

	for (size_t i = 1; i + 1 < polygon.size(); i++) {
		draw_triangle(polygon[0], polygon[i], polygon[i + 1], false);
	}
}

// A copy of the vertex, moved in window coordinates
const GPURenderer::Vertex *GPURenderer::corner(const Vertex *v, float dx, float dy) {
	extra_vertices.push_back(*v);
	extra_vertices.back().x += dx;
	extra_vertices.back().y += dy;
	return &extra_vertices.back();
}

// A line is the parallelogram that reaches half the line width to both sides
// along the minor axis and ends at the end points [V console, gx2t_raster
// lines_w1, lines_w3: one pixel per column (x major) or row, top-left rule]
void GPURenderer::draw_line(const Vertex *v0, const Vertex *v1) {
	std::vector<const Vertex *> line = {v0, v1};
	if (clipping()) clip(line, false);
	else if (!((state.vte_control >> 8) & 1) && !(v0->clip[3] > 0 && v1->clip[3] > 0)) return;
	if (line.size() < 2) return;

	float half = state.line_width / 2;
	bool x_major = std::fabs(line[1]->x - line[0]->x) >= std::fabs(line[1]->y - line[0]->y); // [V] on a tie
	float dx = x_major ? 0 : half, dy = x_major ? half : 0;
	const Vertex *a0 = corner(line[0], -dx, -dy), *a1 = corner(line[0], dx, dy);
	const Vertex *b0 = corner(line[1], -dx, -dy), *b1 = corner(line[1], dx, dy);
	draw_triangle(a0, b0, b1, true);
	draw_triangle(a0, b1, a1, true);
}

// A point is a rectangle of PA_SU_POINT_SIZE around the vertex [V console,
// gx2t_raster points_*]; PA_SU_POINT_MINMAX does not limit it.
void GPURenderer::draw_point(const Vertex *v) {
	if (clipping()) {
		std::vector<const Vertex *> point = {v, v};
		clip(point, false);
		if (point.size() < 2 || point[0] != v) return;
	}
	else if (!((state.vte_control >> 8) & 1) && !(v->clip[3] > 0)) return;

	float w = state.point_width / 2, h = state.point_height / 2;
	const Vertex *c0 = corner(v, -w, -h), *c1 = corner(v, w, -h), *c2 = corner(v, w, h), *c3 = corner(v, -w, h);
	draw_triangle(c0, c1, c2, true);
	draw_triangle(c0, c2, c3, true);
}

void GPURenderer::draw_triangle(const Vertex *v0, const Vertex *v1, const Vertex *v2, bool no_cull) {
	Triangle triangle;
	triangle.v[0] = v0;
	triangle.v[1] = v1;
	triangle.v[2] = v2;
	triangle.no_cull = no_cull;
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
		float w = std::max(0.0f, std::min(maxx, (float)state.scissor.x1) - std::max(minx, (float)state.scissor.x0));
		float h = std::max(0.0f, std::min(maxy, (float)state.scissor.y1) - std::max(miny, (float)state.scissor.y0));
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

// A window coordinate on a grid with scale points per pixel. The range
// keeps the edge functions of rasterize_triangle inside 64 bits.
static const double INTERP_ONE = 4096; // interpolated values have 12 fractional bits

static int64_t fixed_coordinate(float value, int64_t scale) {
	double limit = (double)(1 << 27);
	double scaled = std::nearbyint((double)value * scale);
	return (int64_t)std::max(-limit, std::min(limit, scaled));
}

// Shades the pixels of the rows y with y % rows == row
void GPURenderer::rasterize_triangle(const Triangle &triangle, Worker &worker, int row, int rows) {
	const Vertex *v0 = triangle.v[0], *v1 = triangle.v[1], *v2 = triangle.v[2];
	bool no_cull = triangle.no_cull;

	// The coverage test runs on the subpixel grid in integers like in the
	// hardware: in floats the edge functions of long edges far from the
	// origin round, and pixels on or near an edge go to the wrong side.
	// The grid is twice as fine as the vertex grid, so that pixel centers
	// at half a pixel are on it too.
	const Vertex *corners[3] = {v0, v1, v2};
	int64_t scale = (int64_t)state.subpixels * 2;
	int64_t fx[3], fy[3];
	for (int i = 0; i < 3; i++) {
		if (std::isnan(corners[i]->x) || std::isnan(corners[i]->y)) return;
		fx[i] = fixed_coordinate(corners[i]->x, scale);
		fy[i] = fixed_coordinate(corners[i]->y, scale);
	}
	int64_t fixed_area = (fx[1] - fx[0]) * (fy[2] - fy[0]) - (fy[1] - fy[0]) * (fx[2] - fx[0]);
	if (fixed_area == 0) return;
	float area = (float)fixed_area / (float)(scale * scale);

	// [V] window coordinates have y pointing down, so a triangle that is
	// counter-clockwise on the screen has a negative area here
	bool ccw = area < 0;
	bool front = ccw == state.front_ccw;
	if (!no_cull) {
		if (front && state.cull_front) return;
		if (!front && state.cull_back) return;
	}

	// Polygon offset, one value per triangle: scale / 16 times the bigger of
	// the depth slopes per pixel along x and y, plus offset units of 2^-bits
	// (float formats: 2^(exponent of the biggest vertex z - 23)), limited by
	// a non-zero clamp [V console, gx2t_depthstencil poffset_*: D16 and D24
	// +16 steps for offset 16, D32F 16 * 2^-24 at z 0.125 .. 0.875, scale 2
	// adds twice the x slope]
	float z_offset = 0;
	int face = front ? 0 : 1;
	if (state.poly_offset[face]) {
		double ax = v1->x - v0->x, ay = v1->y - v0->y, az = v1->z - v0->z;
		double bx = v2->x - v0->x, by = v2->y - v0->y, bz = v2->z - v0->z;
		double det = ax * by - bx * ay;
		double slope = 0;
		if (det != 0) {
			double dzdx = (az * by - bz * ay) / det;
			double dzdy = (ax * bz - bx * az) / det;
			slope = std::max(std::fabs(dzdx), std::fabs(dzdy));
		}
		int bits = state.poly_offset_bits;
		if (state.poly_offset_float) {
			int exponent;
			std::frexp(std::max({std::fabs(v0->z), std::fabs(v1->z), std::fabs(v2->z)}), &exponent);
			bits = 24 - exponent;
		}
		double offset = state.poly_offset_scale[face] / 16.0 * slope + state.poly_offset_units[face] * std::ldexp(1.0, -bits);
		float clamp = state.poly_offset_clamp;
		if (clamp > 0) offset = std::min(offset, (double)clamp);
		else if (clamp < 0) offset = std::max(offset, (double)clamp);
		z_offset = (float)offset;
	}

	const Vertex *v[3] = {v0, v1, v2};
	int order[3] = {0, 1, 2};
	if (area < 0) {
		std::swap(v[1], v[2]);
		std::swap(order[1], order[2]);
		area = -area;
		fixed_area = -fixed_area;
	}

	float minx = std::min({v[0]->x, v[1]->x, v[2]->x});
	float maxx = std::max({v[0]->x, v[1]->x, v[2]->x});
	float miny = std::min({v[0]->y, v[1]->y, v[2]->y});
	float maxy = std::max({v[0]->y, v[1]->y, v[2]->y});

	int32_t x0 = state.scissor.x0, y0 = state.scissor.y0, x1 = state.scissor.x1, y1 = state.scissor.y1;
	x0 = std::max(x0, (int32_t)std::max(-16384.0f, std::floor(minx - state.pixel_center)));
	y0 = std::max(y0, (int32_t)std::max(-16384.0f, std::floor(miny - state.pixel_center)));
	x1 = std::min(x1, (int32_t)std::min(16384.0f, std::ceil(maxx - state.pixel_center) + 1));
	y1 = std::min(y1, (int32_t)std::min(16384.0f, std::ceil(maxy - state.pixel_center) + 1));
	if (x0 >= x1 || y0 >= y1) return;

	// Edge i is opposite of vertex i. Pixels on an edge belong to the
	// triangle on one side only (top-left rule).
	struct Edge {
		int64_t a, b, c;
		bool inclusive;
	};
	Edge edges[3];
	for (int i = 0; i < 3; i++) {
		int p = order[(i + 1) % 3], q = order[(i + 2) % 3];
		int64_t dx = fx[q] - fx[p], dy = fy[q] - fy[p];
		edges[i].a = -dy;
		edges[i].b = dx;
		edges[i].c = dy * fx[p] - dx * fy[p];
		edges[i].inclusive = dy < 0 || (dy == 0 && dx > 0);
	}
	int64_t center = (int64_t)(state.pixel_center * scale);

	const Vertex *provoking = state.provoking_last ? v2 : v0;
	const Vertex *ordered[4] = {v[0], v[1], v[2], provoking};
	bool affine = v[0]->inv_w == v[1]->inv_w && v[1]->inv_w == v[2]->inv_w;

	// MSAA: the samples at the positions of PA_SC_AA_SAMPLE_LOCS (1/16 pixel
	// from the pixel center) are tested against the edges like the pixel
	// center with one sample; PA_SC_AA_MASK masks the coverage per quad
	// pixel. The pixel shader runs once for a pixel with covered samples,
	// with the values at the pixel center; z is interpolated per sample [V
	// console, gx2t_msaa edge_*, mask_*, depth_*].
	uint32_t samples = state.samples;
	int64_t sample_dx[8] = {0}, sample_dy[8] = {0};
	if (samples > 1) {
		if (scale % 16) warn_once(0x0D000000, "MSAA sample positions not on the subpixel grid");
		for (uint32_t s = 0; s < samples; s++) {
			sample_dx[s] = state.sample_x[s] * scale / 16;
			sample_dy[s] = state.sample_y[s] * scale / 16;
		}
	}

	int32_t first = y0 + ((row - y0 % rows) % rows + rows) % rows;
	for (int32_t y = first; y < y1; y += rows) {
		int64_t py = y * scale + center;
		for (int32_t x = x0; x < x1; x++) {
			int64_t px = x * scale + center;
			int64_t w[3];
			for (int i = 0; i < 3; i++) w[i] = edges[i].a * px + edges[i].b * py + edges[i].c;
			uint32_t coverage = 0;
			for (uint32_t s = 0; s < samples; s++) {
				bool inside = true;
				for (int i = 0; i < 3 && inside; i++) {
					int64_t ws = w[i] + edges[i].a * sample_dx[s] + edges[i].b * sample_dy[s];
					inside = ws > 0 || (ws == 0 && edges[i].inclusive);
				}
				if (inside) coverage |= 1 << s;
			}
			coverage &= state.aa_mask[(x & 1) + (y & 1) * 2];
			if (!coverage) continue;

			float bary_linear[3];
			for (int i = 0; i < 3; i++) bary_linear[i] = (float)((double)w[i] / (double)fixed_area);
			// Plane equation form: a constant z (a clear value) stays exact
			float z = v[0]->z + bary_linear[1] * (v[1]->z - v[0]->z) + bary_linear[2] * (v[2]->z - v[0]->z);
			z += z_offset;
			float sample_z[8];
			sample_z[0] = z;
			for (uint32_t s = 0; s < samples && samples > 1; s++) {
				float b1 = (float)((double)(w[1] + edges[1].a * sample_dx[s] + edges[1].b * sample_dy[s]) / (double)fixed_area);
				float b2 = (float)((double)(w[2] + edges[2].a * sample_dx[s] + edges[2].b * sample_dy[s]) / (double)fixed_area);
				sample_z[s] = v[0]->z + b1 * (v[1]->z - v[0]->z) + b2 * (v[2]->z - v[0]->z) + z_offset;
			}

			float bary[3];
			float sum = 0;
			for (int i = 0; i < 3; i++) {
				bary[i] = bary_linear[i] * v[i]->inv_w;
				sum += bary[i];
			}
			for (int i = 0; i < 3; i++) bary[i] = sum != 0 ? bary[i] / sum : bary_linear[i];

			// Interpolation weights of the parameters, exact (linear: on the
			// subpixel grid) up to double precision
			double weight_linear[3], weight[3];
			for (int i = 0; i < 3; i++) weight_linear[i] = (double)w[i] / (double)fixed_area;
			double total = 0;
			for (int i = 0; i < 3; i++) {
				weight[i] = affine ? weight_linear[i] : (double)w[i] * v[i]->inv_w;
				total += weight[i];
			}
			if (!affine) {
				for (int i = 0; i < 3; i++) weight[i] = total != 0 ? weight[i] / total : weight_linear[i];
			}

			worker.pixels++;
			shade_pixel(worker, x, y, z, coverage, sample_z, bary, weight, weight_linear, ordered, front);


		}
	}
}

void GPURenderer::shade_pixel(Worker &worker, int32_t x, int32_t y, float z, uint32_t coverage, const float *sample_z,
	const float *bary, const double *weight, const double *weight_linear, const Vertex *const *v, bool front)
{
	if (state.depth.enabled && state.depth.copy) {
		copy_depth(x, y);
		return;
	}
	if (state.special_op == GPURenderState::SPECIAL_RESOLVE_BOX) {
		resolve_pixel(x, y);
		return;
	}
	if (state.special_op == GPURenderState::SPECIAL_EXPAND_SAMPLES) {
		expand_pixel(x, y);
		return;
	}

	uint32_t num_gprs = std::min<uint32_t>(regs[SQ_PGM_RESOURCES_PS / 4] & 0xFF, MAX_GPRS);
	for (uint32_t i = state.ps_input_count; i < num_gprs; i++) {
		worker.gprs[i] = GPUVector{{0, 0, 0, 0}};
	}

	// Interpolated inputs: SPI_PS_INPUT_CNTL_n selects the parameter by
	// semantic: SEMANTIC (7-0), DEFAULT_VAL (9-8), FLAT_SHADE (10),
	// SEL_LINEAR (12)
	for (uint32_t i = 0; i < state.ps_input_count; i++) {
		uint32_t cntl = state.ps_input_cntl[i];
		int param = state.vs_param(i, v[0]->param_mask);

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
		// The interpolated value is rounded down to 12 fractional bits [V
		// console, gx2t_raster: matches tri_list, clip_z_off, indexed_u16; in
		// tri_strip 30 of 702 pixels are one step off]
		// TODO: the console computes the barycentrics in float (gx2t_shader
		// inter_*: up to 2^19 ULP off with this rounding, about 2^11
		// without it, but level 2 needs it); find the hardware arithmetic
		const double *b = (cntl >> 12) & 1 ? weight_linear : weight;
		for (int c = 0; c < 4; c++) {
			double value = 0;
			for (int k = 0; k < 3; k++) value += b[k] * as_float(v[k]->param[param].v[c]);
			gpr.v[c] = as_bits((float)(std::floor(value * INTERP_ONE) / INTERP_ONE));
		}
	}

	if (state.ps_position) {
		GPUVector &gpr = worker.gprs[state.ps_position_gpr];
		gpr.v[0] = as_bits(x + state.pixel_center);
		gpr.v[1] = as_bits(y + state.pixel_center);
		gpr.v[2] = as_bits(z);
		gpr.v[3] = as_bits(bary[0] * v[0]->inv_w + bary[1] * v[1]->inv_w + bary[2] * v[2]->inv_w);
	}
	if (state.ps_face) {
		// [V] front facing: 1.0 (or all bits set) / back facing: 0
		uint32_t value = front ? (state.ps_face_all_bits ? 0xFFFFFFFF : FLOAT_ONE) : 0;
		worker.gprs[state.ps_face_gpr].v[state.ps_face_chan] = value;
	}

	GPUShader::Exports exports;
	exports.pos_mask = 0;
	exports.param_mask = 0;
	exports.pixel_mask = 0;
	exports.killed = false;
	exports.depth_written = false;
	shader.run(context, GPUShader::TYPE_PIXEL, ps_program, worker.gprs.data(), &exports, state.ps_input_count);
	if (exports.killed) return;

	if (state.alpha_test && (exports.pixel_mask & 1)) {
		if (!compare(state.alpha_func, as_float(exports.pixel[0].v[3]), state.alpha_ref)) return;
	}

	if (state.alpha_to_mask && (exports.pixel_mask & 1)) {
		coverage &= alpha_to_mask(x, y, as_float(exports.pixel[0].v[3]));
		if (!coverage) return;
	}

	// gl_FragDepth replaces the rasterized z before the depth test
	bool shader_z = state.depth.shader_z && exports.depth_written;
	for (uint32_t s = 0; s < state.samples; s++) {
		if (!((coverage >> s) & 1)) continue;
		if (!depth_test(x, y, s, shader_z ? as_float(exports.depth) : sample_z[s], front)) continue;
		for (int i = 0; i < 8; i++) {
			if (state.targets[i].enabled && (exports.pixel_mask >> i) & 1) {
				if (!worker.writes++) worker.color = exports.pixel[i];
				write_target(state.targets[i], x, y, s, exports.pixel[i]);
			}
		}
	}
}

// Alpha to mask: the samples covered for the alpha of color export 0. With
// n samples, floor(alpha * n + OFFSETq / 4 (+ 1/8 with OFFSET_ROUND))
// samples are covered, q = (x & 1) + (y & 1) * 2 [V console, gx2t_output
// a2m_* with one sample: non dithered alpha >= 0.5, the dithered modes 1/8,
// 3/8, 5/8, 7/8 by quad position; gx2t_msaa a2m_*: the same rule gives the
// sample counts of 2, 4 and 8 samples]. The samples covered are the first
// ones [V].
uint32_t GPURenderer::alpha_to_mask(int32_t x, int32_t y, float alpha) const {
	uint32_t offset = (state.alpha_to_mask_offsets >> (((x & 1) + (y & 1) * 2) * 2)) & 3;
	float count = alpha * state.samples + offset / 4.0f + (state.alpha_to_mask_round ? 0.125f : 0.0f);
	if (!(count >= 1.0f)) return 0;
	uint32_t covered = std::min<uint32_t>((uint32_t)count, state.samples);
	return (1u << covered) - 1;
}

// Stencil operations of DB_DEPTH_CONTROL: KEEP, ZERO, REPLACE, INCR_CLAMP,
// DECR_CLAMP, INVERT, INCR_WRAP, DECR_WRAP [R] radeon r600d.h
static uint8_t stencil_op(uint32_t op, uint8_t value, uint8_t ref) {
	switch (op) {
		case 1: return 0;
		case 2: return ref;
		case 3: return value == 0xFF ? value : value + 1;
		case 4: return value == 0 ? value : value - 1;
		case 5: return ~value;
		case 6: return value + 1;
		case 7: return value - 1;
	}
	return value;
}

bool GPURenderer::depth_test(int32_t x, int32_t y, uint32_t sample, float z, bool front) {
	if (!state.depth.enabled) return true;
	if (x < 0 || y < 0 || (uint32_t)x >= state.depth.pitch || (uint32_t)y >= state.depth.height) return true;

	GPUTiling::Surface surface;
	surface.base = state.depth.base;
	surface.pitch = state.depth.pitch;
	surface.height = state.depth.height;
	surface.bpp = state.depth.bpp;
	surface.tile_mode = state.depth.tile_mode;
	surface.tile_type = GPUTiling::TILE_DEPTH_SAMPLE_ORDER;
	surface.samples = state.depth.samples;
	uint32_t depth_addr, stencil_addr;
	GPUDepthLayout::address(tiling, surface, state.depth.format, x, y, sample, &depth_addr, &stencil_addr);
	uint32_t depth_bytes = GPUDepthLayout::depth_bytes(state.depth.format);

	uint8_t data[4];
	physmem->read(depth_addr, data, depth_bytes);
	float stored = GPUDepthLayout::decode(state.depth.format, data);

	// Stencil test first, then the depth test; the stencil operation depends
	// on both results
	bool stencil = state.depth.stencil && stencil_addr && !state.depth.stencil_clear;
	if (state.depth.stencil_clear && stencil_addr) physmem->write(stencil_addr, &state.depth.stencil_clear_value, 1);
	const GPURenderState::StencilFace &face = state.depth.face[state.depth.backface && !front ? 1 : 0];
	uint8_t old_stencil = 0;
	uint32_t stencil_op_index = 0;
	bool passed = true;
	if (stencil) {
		physmem->read(stencil_addr, &old_stencil, 1);
		if (!compare(face.func, (float)(face.ref & face.mask), (float)(old_stencil & face.mask))) {
			stencil_op_index = face.fail;
			passed = false;
		}
	}

	if (state.depth.clamp) z = std::max(state.depth.zmin, std::min(z, state.depth.zmax));
	if (state.depth.clear) z = state.depth.clear_value;
	// The incoming z is compared in the precision of the depth format: a draw
	// at the depth of the stored value is EQUAL [V console, gx2t_depthstencil
	// cmp_d16_*, cmp_d24s8_*: k / 16 against k / 16]
	GPUDepthLayout::encode(state.depth.format, z, data);
	float quantized = GPUDepthLayout::decode(state.depth.format, data);
	if (!state.depth.clear && passed && state.depth.test && !compare(state.depth.func, quantized, stored)) {
		stencil_op_index = face.zfail;
		passed = false;
	}
	if (passed) stencil_op_index = face.zpass;

	if (stencil) {
		uint8_t value = stencil_op(stencil_op_index, old_stencil, face.ref);
		value = (value & face.write_mask) | (old_stencil & ~face.write_mask);
		if (value != old_stencil) physmem->write(stencil_addr, &value, 1);
	}
	if (!passed) return false;

	if ((state.depth.test && state.depth.write) || state.depth.clear) {
		GPUDepthLayout::encode(state.depth.format, z, data);
		physmem->write(depth_addr, data, depth_bytes);
	}
	return true;
}

// DEPTH_COPY / STENCIL_COPY: the element of the depth buffer goes unchanged
// into color target 0, in its color tiling. The color format GX2 selects
// holds both parts: 16 (d16), 8_24 and 8_24_FLOAT (depth in the low 24 bits,
// stencil in the high 8), 32_FLOAT (d32f), X24_8_32_FLOAT (depth float, then
// the stencil in the low byte of the second word) [V console,
// gx2t_depthstencil dtex_*: the texel fetch of the converted d24s8 returns
// the depth and the stencil / 255]. The shader does not run. A copy of only
// one part is not measured.
void GPURenderer::copy_depth(int32_t x, int32_t y) {
	const GPURenderState::Target &target = state.targets[0];
	if (!target.enabled) return;
	if (x < 0 || y < 0 || (uint32_t)x >= state.depth.pitch || (uint32_t)y >= state.depth.height) return;
	if ((uint32_t)x >= target.pitch || (uint32_t)y >= target.height) return;

	GPUTiling::Surface surface;
	surface.base = state.depth.base;
	surface.pitch = state.depth.pitch;
	surface.height = state.depth.height;
	surface.bpp = state.depth.bpp;
	surface.tile_mode = state.depth.tile_mode;
	surface.tile_type = GPUTiling::TILE_DEPTH_SAMPLE_ORDER;
	uint32_t depth_addr, stencil_addr;
	GPUDepthLayout::address(tiling, surface, state.depth.format, x, y, 0, &depth_addr, &stencil_addr);
	uint32_t depth_bytes = GPUDepthLayout::depth_bytes(state.depth.format);

	uint8_t data[8] = {0};
	physmem->read(depth_addr, data, depth_bytes);
	uint8_t stencil = 0;
	if (stencil_addr) physmem->read(stencil_addr, &stencil, 1);
	if (state.depth.format == DEPTH_X24_8_32_FLOAT) data[4] = stencil;
	else if (depth_bytes == 3) data[3] = stencil;

	uint32_t bytes = std::min<uint32_t>(target.bpp / 8, sizeof(data));
	surface.base = target.base;
	surface.pitch = target.pitch;
	surface.height = target.height;
	surface.bpp = target.bpp;
	surface.tile_mode = target.tile_mode;
	surface.tile_type = GPUTiling::TILE_DISPLAYABLE;
	uint32_t addr = tiling->address(surface, x, y, target.slice);
	swap_bytes(data, bytes, target.endian);
	physmem->write(addr, data, bytes);
}
// BLEND_* factor of CB_BLENDn_CONTROL [R] R6xx register reference; GX2 writes
// the GX2BlendMode values unchanged ([RE] gx2.rpl GX2InitBlendControlReg).
// BOTH_SRC_ALPHA (11) and BOTH_INV_SRC_ALPHA (12) as source factor also set
// the destination factor to the inverse; as destination factor they give 0
// [V console, gx2t_output blend_*_bothsrca, rows bothsrca/bothisrca]. 15-18
// take the second color export (dual source blending), not modelled.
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
		case 11: return src[3];
		case 12: return 1 - src[3];
		case 13: return constant[c];
		case 14: return 1 - constant[c];
		case 19: return constant[3];
		case 20: return 1 - constant[3];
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

// ROP3 of two bit patterns: bit i of the code is the result for source bit
// (i >> 1) & 1 and destination bit i & 1 (0xCC copies the source, 0xAA keeps
// the destination) [R] R6xx CB_COLOR_CONTROL.ROP3; the pattern bit (i >> 2)
// is 0 here (GX2 logic ops repeat the low nibble).
static uint8_t rop3_bits(uint32_t rop3, uint8_t src, uint8_t dst) {
	uint8_t result = 0;
	for (int i = 0; i < 4; i++) {
		if ((rop3 >> i) & 1) {
			result |= (i & 2 ? src : ~src) & (i & 1 ? dst : ~dst);
		}
	}
	return result;
}

// Resolve (CB_COLOR_CONTROL SPECIAL_OP 7, GX2ResolveAAColorBuffer): the
// samples of target 0 (multisampled) averaged into target 1 (one sample) [RE
// gx2.rpl GX2ResolveAAColorBuffer: RECTLIST with CB0 = source, CB1 =
// destination]. The normalized values are averaged and rounded to the
// nearest step [V console, gx2t_msaa res lines; at an average exactly between
// two steps the console rounds up or down depending on the sample values, a
// rule not found yet (also not round half up or to even on the stored
// values); TODO].
void GPURenderer::resolve_pixel(int32_t x, int32_t y) {
	const GPURenderState::Target &src = state.targets[0];
	if (x < 0 || y < 0 || (uint32_t)x >= src.pitch || (uint32_t)y >= src.height) return;
	uint32_t samples = std::max<uint32_t>(src.samples, 1);

	float sum[4] = {0, 0, 0, 0};
	for (uint32_t s = 0; s < samples; s++) {
		GPUVector v = read_target(src, x, y, s);
		for (int c = 0; c < 4; c++) sum[c] += as_float(v.v[c]);
	}
	GPUVector color;
	for (int c = 0; c < 4; c++) color.v[c] = as_bits(sum[c] / samples);
	write_target(state.targets[1], x, y, 0, color);
}

// Expand (SPECIAL_OP 6, GX2ExpandAAColorBuffer): writes all samples of a
// compressed (FMASK/CMASK) target uncompressed [RE gx2.rpl]. The renderer
// always writes all samples, so the color data is already expanded.
// TODO: the FMASK and CMASK contents after the expand
void GPURenderer::expand_pixel(int32_t x, int32_t y) {
	(void)x;
	(void)y;
}

// One sample of a target in shader order (RGBA), as float bits for the
// normalized and float formats
GPUVector GPURenderer::read_target(const GPURenderState::Target &target, int32_t x, int32_t y, uint32_t sample) {
	GPUTextureUnit::Element element;
	element.format = target.format;
	element.srgb = target.srgb;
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
	surface.samples = target.samples;
	uint32_t addr = tiling->address(surface, x, y, target.slice, sample);
	uint32_t bytes = target.bpp / 8;
	uint8_t data[16];
	uint32_t mem[4] = {0};
	physmem->read(addr, data, bytes);
	swap_bytes(data, bytes, target.endian);
	GPUTextureUnit::decode(element, data, mem);
	static const int SWAP[4][4] = {{0, 1, 2, 3}, {2, 1, 0, 3}, {3, 2, 1, 0}, {3, 0, 1, 2}};
	GPUVector v;
	for (int c = 0; c < 4; c++) v.v[SWAP[target.comp_swap][c]] = mem[c];
	return v;
}

void GPURenderer::write_target(const GPURenderState::Target &target, int32_t x, int32_t y, uint32_t sample, const GPUVector &color) {
	if (x < 0 || y < 0 || (uint32_t)x >= target.pitch || (uint32_t)y >= target.height) return;

	GPUTextureUnit::Element element;
	element.format = target.format;
	element.srgb = target.srgb;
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
	surface.samples = target.samples;
	uint32_t addr = tiling->address(surface, x, y, target.slice, sample);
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

	bool integer = element.num_format == GPUTextureUnit::NUM_INT;
	bool blend = target.blend && !integer;
	uint8_t old_data[16];
	uint32_t old[4] = {0};
	bool read = blend || target.mask != 0xF || target.rop3 != 0xCC;
	if (read) {
		physmem->read(addr, old_data, bytes);
		swap_bytes(old_data, bytes, target.endian);
		GPUTextureUnit::decode(element, old_data, old);
	}

	// In shader order (RGBA)
	uint32_t out_rgba[4];
	if (blend) {
		uint32_t dst_rgba[4];
		for (int c = 0; c < 4; c++) dst_rgba[swap[c]] = old[c];
		// The blend constant is clamped to the range of a normalized target
		// [V console, gx2t_output const_clamp_rgba8: 1.5 and 2 act as 1, -0.5
		// as 0; const_clamp_rgba16f: not clamped]
		uint32_t component_bits[4];
		bool is_float = true;
		GPUTextureUnit::format_components(target.format, component_bits, &is_float);
		bool clamp = !is_float && element.num_format == GPUTextureUnit::NUM_NORM;
		float s[4], d[4], k[4];
		for (int c = 0; c < 4; c++) {
			s[c] = as_float(color.v[c]);
			d[c] = as_float(dst_rgba[c]);
			k[c] = as_float(regs[CB_BLEND_RED / 4 + c]);
			if (clamp) k[c] = std::max(sign ? -1.0f : 0.0f, std::min(k[c], 1.0f));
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
			if ((fs >= 15 && fs <= 18) || (fd >= 15 && fd <= 18)) {
				warn_once(0x0C000000, "dual source blending not implemented");
			}
			float a = s[c], bb = d[c];
			if (fn <= 1 || fn == 4) {
				float src_factor = blend_factor(fs, c, s, d, k);
				float dst_factor = fd == 11 || fd == 12 ? 0 : blend_factor(fd, c, s, d, k);
				if (fs == 11 || fs == 12) dst_factor = 1 - src_factor;
				a *= src_factor;
				bb *= dst_factor;
			}
			out_rgba[c] = as_bits(blend_combine(fn, a, bb));
		}
	}
	else {
		for (int c = 0; c < 4; c++) out_rgba[c] = color.v[c];
	}

	uint32_t out[4];
	for (int c = 0; c < 4; c++) out[c] = out_rgba[swap[c]];

	uint8_t data[16];
	if (!GPUTextureUnit::encode(element, out, data, blend)) return;

	if (read) {
		// The logic operation works on the bits of the element, after
		// blending [V console, gx2t_output rop_*: XOR of FLOAT_32 targets
		// changes the float bits, rop_xor_blend_rgba8 gives (src + dst) ^ dst]
		if (target.rop3 != 0xCC) {
			for (uint32_t i = 0; i < bytes; i++) data[i] = rop3_bits(target.rop3, data[i], old_data[i]);
		}
		// Components without their write mask bit keep their bits
		uint32_t bits[4];
		bool is_float;
		if (target.mask != 0xF && GPUTextureUnit::format_components(target.format, bits, &is_float)) {
			uint32_t pos = 0;
			for (int c = 0; c < 4 && bits[c]; c++) {
				if (!((target.mask >> swap[c]) & 1)) {
					for (uint32_t bit = pos; bit < pos + bits[c]; bit++) {
						uint8_t m = 1 << (bit & 7);
						data[bit / 8] = (data[bit / 8] & ~m) | (old_data[bit / 8] & m);
					}
				}
				pos += bits[c];
			}
		}
	}
	swap_bytes(data, bytes, target.endian);
	physmem->write(addr, data, bytes);
}
