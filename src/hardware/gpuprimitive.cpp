#include "hardware/gpuprimitive.h"
#include "hardware/gpuregs.h"

#include "common/logger.h"
#include "common/stringutils.h"
#include "common/threadpool.h"

#include "physicalmemory.h"
#include "config.h"

#include <algorithm>
#include <atomic>

#include <cmath>
#include <cstring>


static const uint32_t MAX_GPRS = 128;

// Draws with fewer vertices are shaded on the GPU thread alone; the threads
// take blocks of vertices
static const size_t PARALLEL_MIN_VERTICES = 32;
static const size_t VERTEX_BLOCK = GPUVertexShader::LANES;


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

static void swap_bytes(uint8_t *data, uint32_t size, uint32_t endian) {
	uint32_t unit = endian == 1 ? 2 : endian == 2 ? 4 : endian == 3 ? 8 : 1;
	for (uint32_t i = 0; i + unit <= size; i += unit) {
		std::reverse(data + i, data + i + unit);
	}
}


GPUPrimitiveAssembler::GPUPrimitiveAssembler(PhysicalMemory *physmem, GPUShader *shader, GPUWarnings *warnings,
	ThreadPool *pool) :
	vertex_shader(physmem, shader)
{
	this->physmem = physmem;
	this->shader = shader;
	this->warnings = warnings;
	this->pool = pool;
	regs = nullptr;
	state = nullptr;
	prim = 0;
	vs_program = 0;
	logging = false;
	triangles = nullptr;
	gprs.resize(MAX_GPRS * pool->size());
	fast = false;
	workers.resize(pool->size());
	small_slots.assign(0x10000, IndexSlot{0, 0});
	instance_serial = 0;
}

void GPUPrimitiveAssembler::warn_once(uint32_t key, const char *message) {
	warnings->warn(key, message);
}

bool GPUPrimitiveAssembler::begin(const uint32_t *regs, const GPUBackend::Draw &draw, const GPURenderState *state) {
	this->regs = regs;
	this->state = state;
	this->draw = draw;
	vs_program = regs[SQ_PGM_START_VS / 4] << 8;
	context.regs = regs;
	context.fetch_program = regs[SQ_PGM_START_FS / 4] << 8;
	vertex_log.clear();

	prim = regs[VGT_PRIMITIVE_TYPE / 4] & 0x3F;
	if (prim != PRIM_POINTLIST && prim != PRIM_LINELIST && prim != PRIM_LINESTRIP && prim != PRIM_LINELOOP &&
		prim != PRIM_TRILIST && prim != PRIM_TRISTRIP && prim != PRIM_TRIFAN &&
		prim != PRIM_RECTLIST && prim != PRIM_QUADLIST && prim != PRIM_QUADSTRIP) {
		warn_once(0x08000000 | prim, StringUtils::format("primitive type 0x%X not implemented", prim).c_str());
		return false;
	}

	// PA_CL_CLIP_CNTL: UCP_ENA_0-5 (5-0), DX_RASTERIZATION_KILL (22) [R] R6xx
	// register reference
	if (state->clip_control & 0x3F) {
		warn_once(0x0B000000, "user clip planes not implemented");
	}
	if ((state->clip_control >> 22) & 1) return false;
	// PA_SU_SC_MODE_CNTL.POLY_OFFSET_PARA_ENABLE (13): polygon offset of points
	// and lines [R] R6xx register reference
	if ((regs[PA_SU_SC_MODE_CNTL / 4] >> 13) & 1) {
		warn_once(0x0D000000, "polygon offset of points and lines not implemented");
	}
	if (prim == PRIM_POINTLIST && (regs[PA_CL_VS_OUT_CNTL / 4] & 1)) {
		warn_once(0x0C000000, "point size from the vertex shader not implemented");
	}
	fast = vertex_shader.prepare(regs);
	return true;
}

uint32_t GPUPrimitiveAssembler::fetch_index(PhysicalMemory *physmem, const GPUBackend::Draw &draw, uint32_t i) {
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

// gprs: MAX_GPRS registers
void GPUPrimitiveAssembler::vertex_inputs(const uint32_t *regs, uint32_t index, uint32_t instance, GPUVector *gprs) {
	uint32_t num_gprs = std::min<uint32_t>(regs[SQ_PGM_RESOURCES_VS / 4] & 0xFF, MAX_GPRS);
	for (uint32_t i = 0; i < std::max<uint32_t>(num_gprs, 1); i++) {
		gprs[i] = GPUVector{{0, 0, 0, 0}};
	}
	first_input(regs, index, instance, &gprs[0]);
}

void GPUPrimitiveAssembler::first_input(const uint32_t *regs, uint32_t index, uint32_t instance, GPUVector *r0) {
	// [V] vertex id in R0.x, instance id in R0.w (R6xx fetch shader convention).
	// R0.y and R0.z hold the instance id divided by VGT_INSTANCE_STEP_RATE_0
	// and _1: GX2 fetch shaders read per instance attributes with a divisor
	// other than 1 through them (fetch shader dumps and values of the
	// gx2t_vertex inst_div2/3 cases on the console) [V]
	r0->v[0] = index + regs[VGT_INDX_OFFSET / 4];
	uint32_t rate0 = regs[VGT_INSTANCE_STEP_RATE_0 / 4], rate1 = regs[VGT_INSTANCE_STEP_RATE_1 / 4];
	r0->v[1] = rate0 ? instance / rate0 : 0;
	r0->v[2] = rate1 ? instance / rate1 : 0;
	r0->v[3] = instance;
}

bool GPUPrimitiveAssembler::shade_vertex(uint32_t index, uint32_t instance, GPUVector *gprs, Vertex *vertex) {
	vertex_inputs(regs, index, instance, gprs);

	GPUShader::Exports exports;
	exports.pos_mask = 0;
	exports.param_mask = 0;
	exports.pixel_mask = 0;
	exports.killed = false;
	exports.stream = nullptr;
	exports.depth_written = false;
	shader->run(context, GPUShader::TYPE_VERTEX, vs_program, gprs, &exports);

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

// Up to VERTEX_BLOCK vertices with the fast path
void GPUPrimitiveAssembler::shade_block(const uint32_t *index, uint32_t count, uint32_t instance, int thread,
	Vertex *vertices)
{
	GPUVector inputs[VERTEX_BLOCK];
	GPUVertexShader::Output outputs[VERTEX_BLOCK];
	for (uint32_t i = 0; i < count; i++) {
		first_input(regs, index[i], instance, &inputs[i]);
		outputs[i].param = vertices[i].param;
	}
	vertex_shader.run(workers[thread], inputs, count, outputs);
	for (uint32_t i = 0; i < count; i++) {
		for (int c = 0; c < 4; c++) vertices[i].clip[c] = as_float(outputs[i].pos.v[c]);
		vertices[i].param_mask = outputs[i].param_mask;
		project(&vertices[i]);
#if GPU_VERTEX_CHECK
		check_vertex(index[i], instance, &gprs[thread * MAX_GPRS], vertices[i]);
#endif
	}
}

// GPU_VERTEX_CHECK: the interpreter exports the same bits
void GPUPrimitiveAssembler::check_vertex(uint32_t index, uint32_t instance, GPUVector *gprs, const Vertex &vertex) {
	Vertex expected;
	bool same = shade_vertex(index, instance, gprs, &expected) && expected.param_mask == vertex.param_mask &&
		memcmp(expected.clip, vertex.clip, sizeof(vertex.clip)) == 0;
	for (int p = 0; p < 32 && same; p++) {
		if ((vertex.param_mask >> p) & 1) same = memcmp(&expected.param[p], &vertex.param[p], sizeof(GPUVector)) == 0;
	}
	uint64_t n = ++checked;
	if (!same && ++different <= 100) {
		Logger::error("GPU vertex check: vs 0x%08X fs 0x%08X vertex %i differs", vs_program, context.fetch_program, index);
	}
	if (n % 1000000 == 0) Logger::info("GPU vertex check: %i vertices, %i differ", (int)n, (int)different);
}

// Clip space to window coordinates
void GPUPrimitiveAssembler::project(Vertex *vertex) {
	float x = vertex->clip[0];
	float y = vertex->clip[1];
	float z = vertex->clip[2];
	float w = vertex->clip[3];

	// PA_CL_VTE_CNTL: VTX_XY_FMT (8), VTX_Z_FMT (9): coordinates are not
	// divided by w; VTX_W0_FMT (10): w is not 1/w yet [R: R6xx register
	// reference; GX2 and r600 drivers always set it].
	float inv_w = (state->vte_control >> 10) & 1 ? 1.0f / w : w;
	if (!((state->vte_control >> 8) & 1)) {
		x *= inv_w;
		y *= inv_w;
	}
	if (!((state->vte_control >> 9) & 1)) z *= inv_w;

	// Viewport: scale and offset enables in bits 0-5
	if (state->vte_control & 1) x *= state->viewport[0];
	if (state->vte_control & 2) x += state->viewport[1];
	if (state->vte_control & 4) y *= state->viewport[2];
	if (state->vte_control & 8) y += state->viewport[3];
	if (state->vte_control & 16) z *= state->viewport[4];
	if (state->vte_control & 32) z += state->viewport[5];

	vertex->x = state->snap(x);
	vertex->y = state->snap(y);
	vertex->z = z;
	vertex->inv_w = inv_w;
}

// The slot of a vertex index in indices, a new one for its first use in the
// instance
uint32_t GPUPrimitiveAssembler::find_slot(uint32_t index) {
	if (index >= small_slots.size()) {
		auto entry = large_slots.emplace(index, (uint32_t)indices.size());
		if (entry.second) indices.push_back(index);
		return entry.first->second;
	}
	IndexSlot &entry = small_slots[index];
	if (entry.serial != instance_serial) {
		entry.serial = instance_serial;
		entry.slot = indices.size();
		indices.push_back(index);
	}
	return entry.slot;
}

void GPUPrimitiveAssembler::assemble(uint32_t instance, std::vector<Triangle> &triangles) {
	this->triangles = &triangles;
	extra_vertices.clear();

	// Every vertex is shaded once per instance (post transform cache)
	large_slots.clear();
	if (++instance_serial == 0) { // the old serials would be valid again
		small_slots.assign(small_slots.size(), IndexSlot{0, 0});
		instance_serial = 1;
	}
	slots.resize(draw.count);
	indices.clear();
	for (uint32_t i = 0; i < draw.count; i++) {
		slots[i] = find_slot(fetch_index(physmem, draw, i));
	}
	vertices.resize(indices.size());
	valid.assign(indices.size(), fast);

	// The vertices do not depend on each other
	std::atomic<size_t> next(0);
	auto shade = [&](int thread) {
		for (size_t start = next.fetch_add(VERTEX_BLOCK); start < indices.size(); start = next.fetch_add(VERTEX_BLOCK)) {
			size_t end = std::min(start + VERTEX_BLOCK, indices.size());
			if (fast) {
				shade_block(&indices[start], end - start, instance, thread, &vertices[start]);
				continue;
			}
			for (size_t i = start; i < end; i++) {
				valid[i] = shade_vertex(indices[i], instance, &gprs[thread * MAX_GPRS], &vertices[i]);
			}
		}
	};
	if (indices.size() < PARALLEL_MIN_VERTICES) shade(0);
	else pool->run_shared(shade);

	shaded.resize(draw.count);
	for (uint32_t i = 0; i < draw.count; i++) {
		shaded[i] = valid[slots[i]] ? &vertices[slots[i]] : nullptr;
	}
	for (size_t i = 0; logging && i < vertices.size() && vertex_log.size() < 400; i++) {
		if (!valid[i]) continue;
		vertex_log += StringUtils::format(" (%f %f %f)", vertices[i].x, vertices[i].y, vertices[i].z);
	}

	auto triangle = [&](uint32_t a, uint32_t b, uint32_t c) {
		if (shaded[a] && shaded[b] && shaded[c]) {
			draw_polygon(shaded[a], shaded[b], shaded[c]);
		}
	};
	auto line = [&](uint32_t a, uint32_t b) {
		if (shaded[a] && shaded[b]) draw_line(shaded[a], shaded[b]);
	};

	uint32_t count = draw.count;
	if (prim == PRIM_POINTLIST) {
		for (uint32_t i = 0; i < count; i++) {
			if (shaded[i]) draw_point(shaded[i]);
		}
	}
	else if (prim == PRIM_LINELIST) {
		for (uint32_t i = 0; i + 1 < count; i += 2) line(i, i + 1);
	}
	else if (prim == PRIM_LINESTRIP || prim == PRIM_LINELOOP) {
		for (uint32_t i = 0; i + 1 < count; i++) line(i, i + 1);
		if (prim == PRIM_LINELOOP && count > 2) line(count - 1, 0);
	}
	else if (prim == PRIM_QUADSTRIP) {
		// Quad i: vertices 2i, 2i + 1, 2i + 3, 2i + 2 [V]
		for (uint32_t i = 0; i + 3 < count; i += 2) {
			triangle(i, i + 1, i + 3);
			triangle(i, i + 3, i + 2);
		}
	}
	else if (prim == PRIM_TRILIST) {
		for (uint32_t i = 0; i + 2 < count; i += 3) triangle(i, i + 1, i + 2);
	}
	else if (prim == PRIM_TRISTRIP) {
		for (uint32_t i = 0; i + 2 < count; i++) {
			if (i & 1) triangle(i + 1, i, i + 2);
			else triangle(i, i + 1, i + 2);
		}
	}
	else if (prim == PRIM_TRIFAN) {
		for (uint32_t i = 1; i + 1 < count; i++) triangle(0, i, i + 1);
	}
	else if (prim == PRIM_QUADLIST) {
		for (uint32_t i = 0; i + 3 < count; i += 4) {
			triangle(i, i + 1, i + 2);
			triangle(i, i + 2, i + 3);
		}
	}
	else if (prim == PRIM_RECTLIST) {
		for (uint32_t i = 0; i + 2 < count; i += 3) {
			if (shaded[i] && shaded[i + 1] && shaded[i + 2]) {
				draw_rect(shaded[i], shaded[i + 1], shaded[i + 2]);
			}
		}
	}
	this->triangles = nullptr;
}

void GPUPrimitiveAssembler::draw_triangle(const Vertex *v0, const Vertex *v1, const Vertex *v2, bool no_cull) {
	Triangle triangle;
	triangle.v[0] = v0;
	triangle.v[1] = v1;
	triangle.v[2] = v2;
	triangle.no_cull = no_cull;
	triangles->push_back(triangle);
}

// RECTLIST: three corners of a screen aligned rectangle, the fourth one is
// derived. The corner with the right angle is the one that shares x with one
// and y with the other vertex.
void GPUPrimitiveAssembler::draw_rect(const Vertex *v0, const Vertex *v1, const Vertex *v2) {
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
bool GPUPrimitiveAssembler::clipping() const {
	return !((state->clip_control >> 16) & 1) && !((state->vte_control >> 8) & 1);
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
void GPUPrimitiveAssembler::clip(std::vector<const Vertex *> &polygon, bool closed) {
	struct Plane {
		float x, y, z, w, c; // inside: x * cx + y * cy + z * cz + w * cw - c >= 0
	};
	std::vector<Plane> planes;
	if (!((state->clip_control >> 26) & 1)) {
		bool dx = (state->clip_control >> 19) & 1;
		planes.push_back(Plane{0, 0, 1, dx ? 0.0f : 1.0f, 0});
	}
	if (!((state->clip_control >> 27) & 1)) planes.push_back(Plane{0, 0, -1, 1, 0});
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
void GPUPrimitiveAssembler::draw_polygon(const Vertex *v0, const Vertex *v1, const Vertex *v2) {
	std::vector<const Vertex *> polygon = {v0, v1, v2};
	if (clipping()) clip(polygon, true);
	else if (!((state->vte_control >> 8) & 1)) {
		for (const Vertex *v : polygon) {
			if (!(v->clip[3] > 0)) return; // [V] behind the eye
		}
	}
	if (polygon.size() < 3) return;

	if (state->poly_mode) {
		// Facing like setup: window coordinates have y pointing down
		float area = 0;
		for (size_t i = 0; i < polygon.size(); i++) {
			const Vertex *a = polygon[i], *b = polygon[(i + 1) % polygon.size()];
			area += a->x * b->y - b->x * a->y;
		}
		if (area == 0) return;
		bool front = (area < 0) == state->front_ccw;
		if ((front && state->cull_front) || (!front && state->cull_back)) return;
		uint32_t type = state->poly_type[front ? 0 : 1];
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
const GPUPrimitiveAssembler::Vertex *GPUPrimitiveAssembler::corner(const Vertex *v, float dx, float dy) {
	extra_vertices.push_back(*v);
	extra_vertices.back().x += dx;
	extra_vertices.back().y += dy;
	return &extra_vertices.back();
}

// A line is the parallelogram that reaches half the line width to both sides
// along the minor axis and ends at the end points [V console, gx2t_raster
// lines_w1, lines_w3: one pixel per column (x major) or row, top-left rule]
void GPUPrimitiveAssembler::draw_line(const Vertex *v0, const Vertex *v1) {
	std::vector<const Vertex *> line = {v0, v1};
	if (clipping()) clip(line, false);
	else if (!((state->vte_control >> 8) & 1) && !(v0->clip[3] > 0 && v1->clip[3] > 0)) return;
	if (line.size() < 2) return;

	float half = state->line_width / 2;
	bool x_major = std::fabs(line[1]->x - line[0]->x) >= std::fabs(line[1]->y - line[0]->y); // [V] on a tie
	float dx = x_major ? 0 : half, dy = x_major ? half : 0;
	const Vertex *a0 = corner(line[0], -dx, -dy), *a1 = corner(line[0], dx, dy);
	const Vertex *b0 = corner(line[1], -dx, -dy), *b1 = corner(line[1], dx, dy);
	draw_triangle(a0, b0, b1, true);
	draw_triangle(a0, b1, a1, true);
}

// A point is a rectangle of PA_SU_POINT_SIZE around the vertex [V console,
// gx2t_raster points_*]; PA_SU_POINT_MINMAX does not limit it.
void GPUPrimitiveAssembler::draw_point(const Vertex *v) {
	if (clipping()) {
		std::vector<const Vertex *> point = {v, v};
		clip(point, false);
		if (point.size() < 2 || point[0] != v) return;
	}
	else if (!((state->vte_control >> 8) & 1) && !(v->clip[3] > 0)) return;

	float w = state->point_width / 2, h = state->point_height / 2;
	const Vertex *c0 = corner(v, -w, -h), *c1 = corner(v, w, -h), *c2 = corner(v, w, h), *c3 = corner(v, -w, h);
	draw_triangle(c0, c1, c2, true);
	draw_triangle(c0, c2, c3, true);
}


// A window coordinate on a grid with scale points per pixel. The range
// keeps the edge functions inside 64 bits.
static int64_t fixed_coordinate(float value, int64_t scale) {
	double limit = (double)(1 << 27);
	double scaled = std::nearbyint((double)value * scale);
	return (int64_t)std::max(-limit, std::min(limit, scaled));
}

bool GPUPrimitiveAssembler::setup(const GPURenderState &state, const Triangle &triangle, Setup *setup) {
	const Vertex *v0 = triangle.v[0], *v1 = triangle.v[1], *v2 = triangle.v[2];
	bool no_cull = triangle.no_cull;

	const Vertex *corners[3] = {v0, v1, v2};
	int64_t scale = (int64_t)state.subpixels * 2;
	int64_t fx[3], fy[3];
	for (int i = 0; i < 3; i++) {
		if (std::isnan(corners[i]->x) || std::isnan(corners[i]->y)) return false;
		fx[i] = fixed_coordinate(corners[i]->x, scale);
		fy[i] = fixed_coordinate(corners[i]->y, scale);
	}
	int64_t fixed_area = (fx[1] - fx[0]) * (fy[2] - fy[0]) - (fy[1] - fy[0]) * (fx[2] - fx[0]);
	if (fixed_area == 0) return false;
	float area = (float)fixed_area / (float)(scale * scale);

	// [V] window coordinates have y pointing down, so a triangle that is
	// counter-clockwise on the screen has a negative area here
	bool ccw = area < 0;
	bool front = ccw == state.front_ccw;
	if (!no_cull) {
		if (front && state.cull_front) return false;
		if (!front && state.cull_back) return false;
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
	if (x0 >= x1 || y0 >= y1) return false;

	// Edge i is opposite of vertex i. Pixels on an edge belong to the
	// triangle on one side only (top-left rule).
	for (int i = 0; i < 3; i++) {
		int p = order[(i + 1) % 3], q = order[(i + 2) % 3];
		int64_t dx = fx[q] - fx[p], dy = fy[q] - fy[p];
		setup->edges[i].a = -dy;
		setup->edges[i].b = dx;
		setup->edges[i].c = dy * fx[p] - dx * fy[p];
		setup->edges[i].inclusive = dy < 0 || (dy == 0 && dx > 0);
	}
	for (int i = 0; i < 3; i++) setup->v[i] = v[i];
	setup->provoking = state.provoking_last ? v2 : v0;
	setup->fixed_area = fixed_area;
	setup->scale = scale;
	setup->center = (int64_t)(state.pixel_center * scale);
	setup->z_offset = z_offset;
	setup->front = front;
	setup->affine = v[0]->inv_w == v[1]->inv_w && v[1]->inv_w == v[2]->inv_w;
	setup->x0 = x0;
	setup->y0 = y0;
	setup->x1 = x1;
	setup->y1 = y1;
	return true;
}
