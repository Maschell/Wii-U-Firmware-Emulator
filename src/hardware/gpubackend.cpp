#include "hardware/gpubackend.h"
#include "hardware/gpuregs.h"
#include "hardware/gpurender.h"
#include "hardware/gputexture.h"
#include "hardware/gpuvulkan.h"

#include "common/exceptions.h"
#include "common/logger.h"
#include "common/stringutils.h"

#include <algorithm>
#include <cmath>
#include <cstring>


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

// Scissor register pair: x in the low, y in the high half. The screen
// scissor has 15 bit coordinates, the others 14 bit ones (bit 31 of the
// window, generic and viewport scissor TL is WINDOW_OFFSET_DISABLE)
// [R: Mesa r600d.h, S_028030/S_028204/S_028240/S_028250]
static void intersect(int32_t *x0, int32_t *y0, int32_t *x1, int32_t *y1, uint32_t tl, uint32_t br, uint32_t mask) {
	*x0 = std::max(*x0, (int32_t)(tl & mask));
	*y0 = std::max(*y0, (int32_t)((tl >> 16) & mask));
	*x1 = std::min(*x1, (int32_t)(br & mask));
	*y1 = std::min(*y1, (int32_t)((br >> 16) & mask));
}


uint32_t GPUDepthLayout::depth_bytes(uint32_t format) {
	switch (format) {
		case DEPTH_16: return 2;
		case DEPTH_X8_24:
		case DEPTH_8_24:
		case DEPTH_X8_24_FLOAT:
		case DEPTH_8_24_FLOAT: return 3;
		default: return 4;
	}
}

// The X8 formats have the same layout, their stencil part is not used [V]
bool GPUDepthLayout::has_stencil(uint32_t format) {
	return depth_bytes(format) == 3 || format == DEPTH_X24_8_32_FLOAT;
}

void GPUDepthLayout::address(const GPUTiling *tiling, const GPUTiling::Surface &surface, uint32_t format,
	uint32_t x, uint32_t y, uint32_t sample, uint32_t *depth, uint32_t *stencil)
{
	if (!has_stencil(format) || surface.tile_mode < GPUTiling::TILED_1D_THIN1) {
		// Linear depth buffers: not measured, one element per pixel [V]
		*depth = tiling->address(surface, x, y, 0, sample);
		*stencil = 0;
		return;
	}
	uint32_t samples = surface.samples ? surface.samples : 1;
	uint32_t element = tiling->micro_tile_index(surface, x, y) * samples + sample;
	*stencil = tiling->micro_tile_address(surface, x, y, element);
	*depth = tiling->micro_tile_address(surface, x, y, 64 * samples + element * depth_bytes(format));
}

float GPUDepthLayout::decode(uint32_t format, const uint8_t *data) {
	uint32_t raw = data[0] | (data[1] << 8);
	if (depth_bytes(format) >= 3) raw |= data[2] << 16;
	if (depth_bytes(format) == 4) raw |= (uint32_t)data[3] << 24;
	switch (format) {
		case DEPTH_16: return raw / 65535.0f;
		case DEPTH_X8_24:
		case DEPTH_8_24: return raw / 16777215.0f;
		case DEPTH_X8_24_FLOAT:
		case DEPTH_8_24_FLOAT: {
			uint32_t exponent = raw >> 20, mantissa = raw & 0xFFFFF;
			if (!exponent) return std::ldexp((float)mantissa, -14 - 20);
			return std::ldexp((float)(mantissa | 0x100000), (int)exponent - 15 - 20);
		}
		default: return as_float(raw);
	}
}

void GPUDepthLayout::encode(uint32_t format, float z, uint8_t *data) {
	double unorm = std::max(0.0, std::min((double)z, 1.0));
	uint32_t raw;
	switch (format) {
		case DEPTH_16: raw = (uint32_t)std::floor(unorm * 65535.0 + 0.5); break;
		case DEPTH_X8_24:
		case DEPTH_8_24: raw = (uint32_t)std::floor(unorm * 16777215.0 + 0.5); break;
		case DEPTH_X8_24_FLOAT:
		case DEPTH_8_24_FLOAT: {
			// Rounding of the mantissa not measured: to nearest [V]
			int exponent;
			double mantissa = std::frexp(unorm, &exponent); // unorm = mantissa * 2^exponent, mantissa 0.5 - 1
			exponent += 14;
			if (unorm == 0) raw = 0;
			else if (exponent <= 0) raw = (uint32_t)std::floor(std::ldexp(unorm, 14 + 20) + 0.5);
			else {
				raw = (uint32_t)std::floor(std::ldexp(mantissa, 21) + 0.5) - 0x100000;
				if (raw == 0x100000) { // rounded up to the next power of two
					raw = 0;
					exponent++;
				}
				raw |= exponent << 20;
			}
			break;
		}
		default: raw = as_bits(z); break;
	}
	for (uint32_t i = 0; i < depth_bytes(format); i++) {
		data[i] = raw >> (i * 8);
	}
}


GPUWarnings::GPUWarnings(const char *prefix) {
	this->prefix = prefix;
}

void GPUWarnings::reset() {
	std::lock_guard<std::mutex> lock(mutex);
	warned.clear();
}

void GPUWarnings::warn(uint32_t key, const std::string &message) {
	std::lock_guard<std::mutex> lock(mutex);
	if (std::find(warned.begin(), warned.end(), key) == warned.end()) {
		warned.push_back(key);
		Logger::warning("%s: %s (logged once)", std::string(prefix), message);
	}
}


void GPURenderState::read_targets(const uint32_t *regs, GPUWarnings &warnings) {
	uint32_t target_mask = regs[CB_TARGET_MASK / 4];
	uint32_t shader_mask = regs[CB_SHADER_MASK / 4];
	uint32_t color_control = regs[CB_COLOR_CONTROL / 4];

	// SPECIAL_OP: 0 = normal, 1 = disable (no color writes, depth only), 6 =
	// expand samples, 7 = resolve box [R] R6xx register reference. GX2
	// draws a rectangle with 6 for GX2ExpandAAColorBuffer (target 0) and
	// with 7 for GX2ResolveAAColorBuffer (target 0 the multisampled source,
	// target 1 the destination, CB_TARGET_MASK only enables target 0) [V
	// command stream of gx2t_msaa]
	special_op = (color_control >> 4) & 7;
	bool color_disabled = special_op == SPECIAL_DISABLE;
	if (special_op > 1 && special_op != SPECIAL_EXPAND_SAMPLES && special_op != SPECIAL_RESOLVE_BOX) {
		warnings.warn(0x01000000 | special_op, StringUtils::format("CB special operation %i not implemented", special_op));
		color_disabled = true;
	}
	uint32_t rop3 = (color_control >> 16) & 0xFF;
	// CB_SHADER_CONTROL.RTn_ENABLE (bit n) [R] R6xx register reference, from
	// the pixel shader ([RE] gx2.rpl GX2SetPixelShader 0x02030628 writes
	// cb_shader_control to context register 0x1E8). A target without it is
	// not written, whatever the masks say [V console, gx2t_output mrt4 and
	// mrt8: the CafeGLSL shaders enable only render targets 0 and 1]
	uint32_t shader_control = regs[CB_SHADER_CONTROL / 4];

	for (int i = 0; i < 8; i++) {
		Target &t = targets[i];
		uint32_t info = regs[CB_COLOR0_INFO / 4 + i];
		uint32_t size = regs[CB_COLOR0_SIZE / 4 + i];
		t.base = regs[CB_COLOR0_BASE / 4 + i] << 8;
		t.mask = (target_mask >> (i * 4)) & (shader_mask >> (i * 4)) & 0xF;
		t.format = (info >> 2) & 0x3F;
		t.enabled = t.base && t.mask && t.format && !color_disabled && ((shader_control >> i) & 1);
		// The resolve writes target 1 with the write mask of target 0 [V]
		if (special_op == SPECIAL_RESOLVE_BOX) {
			t.enabled = t.base && t.format && i < 2;
			t.mask = target_mask & shader_mask & 0xF;
		}
		else if (special_op == SPECIAL_EXPAND_SAMPLES) t.enabled = t.base && t.format && i == 0;
		t.rop3 = rop3;
		if (!t.enabled) continue;

		t.endian = info & 3;
		t.tile_mode = (info >> 8) & 0xF;
		t.number_type = (info >> 12) & 7;
		// DEGAMMA_ENABLE (3) treats UNORM COLOR_8_8_8_8 targets as sRGB [R] R6xx
		// register reference; GX2ClearColor on GX2 SRGB_R8_G8_B8_A8 uses it
		// [V console, gx2t_surfaces]
		bool degamma = (color_control >> 3) & 1;
		t.srgb = t.number_type == NUMBER_SRGB || (degamma && t.format == GPUTextureUnit::FMT_8_8_8_8 && t.number_type == NUMBER_UNORM);
		t.comp_swap = (info >> 16) & 3;
		t.pitch = ((size & 0x3FF) + 1) * 8;
		t.height = (((size >> 10) & 0xFFFFF) + 1) * 64 / t.pitch;
		t.slice = regs[CB_COLOR0_VIEW / 4 + i] & 0x7FF;
		// All targets have the samples of PA_SC_AA_CONFIG, the destination of
		// a resolve one. TILE_MODE (19-18) 2 (FRAG_ENABLE): the target has an
		// aux buffer, FMASK at CB_COLOR*_FRAG, CMASK at CB_COLOR*_TILE [R] R6xx
		// register reference; GX2InitColorBufferRegs sets it for AA buffers
		// ([RE] gx2.rpl 0x0203598c)
		t.samples = special_op == SPECIAL_RESOLVE_BOX && i == 1 ? 1 : samples;
		t.fmask = ((info >> 18) & 3) == 2 && t.samples > 1;
		t.fmask_base = regs[CB_COLOR0_FRAG / 4 + i] << 8;
		t.cmask_base = regs[CB_COLOR0_TILE / 4 + i] << 8;
		t.fmask_tile_max = regs[CB_COLOR0_MASK / 4 + i] >> 12;
		t.bpp = GPUTextureUnit::format_bits(t.format);
		t.blend = (color_control >> (8 + i)) & 1;
		// R7xx blends with CB_BLENDn_CONTROL, PER_MRT_BLEND (7) and CB_BLEND_CONTROL
		// are R600 only [R] mesa r600_state.c; GX2SetBlendControl writes only
		// CB_BLENDn_CONTROL and blends [V console, gx2t_raster instances3]
		t.blend_control = regs[CB_BLEND0_CONTROL / 4 + i];
		// The copy of a DEPTH_8_24_FLOAT buffer (DB_RENDER_CONTROL.DEPTH_COPY)
		// writes the raw elements: only the size is needed
		if (t.format == GPUTextureUnit::FMT_8_24_FLOAT && ((regs[DB_RENDER_CONTROL / 4] >> 2) & 3)) t.bpp = 32;
		if (!t.bpp) {
			warnings.warn(0x03000000 | t.format, StringUtils::format("color buffer format 0x%X not implemented", t.format));
			t.enabled = false;
		}
	}
}

void GPURenderState::read_depth(const uint32_t *regs, GPUWarnings &warnings) {
	uint32_t control = regs[DB_DEPTH_CONTROL / 4];
	uint32_t info = regs[DB_DEPTH_INFO / 4];
	uint32_t size = regs[DB_DEPTH_SIZE / 4];

	depth.test = (control >> 1) & 1;
	depth.write = (control >> 2) & 1;
	depth.func = (control >> 4) & 7;
	// STENCIL_ENABLE (0), BACKFACE_ENABLE (7), STENCILFUNC (10-8), STENCILFAIL
	// (13-11), STENCILZPASS (16-14), STENCILZFAIL (19-17), the same for back
	// faces in 31-20; DB_STENCILREFMASK: STENCILREF (7-0), STENCILMASK (15-8),
	// STENCILWRITEMASK (23-16) [R] radeon r600d.h
	depth.stencil = control & 1;
	depth.backface = (control >> 7) & 1;
	for (int i = 0; i < 2; i++) {
		StencilFace &face = depth.face[i];
		uint32_t ops = control >> (8 + i * 12);
		uint32_t refmask = regs[(i ? DB_STENCILREFMASK_BF : DB_STENCILREFMASK) / 4];
		face.func = ops & 7;
		face.fail = (ops >> 3) & 7;
		face.zpass = (ops >> 6) & 7;
		face.zfail = (ops >> 9) & 7;
		face.ref = refmask & 0xFF;
		face.mask = (refmask >> 8) & 0xFF;
		face.write_mask = (refmask >> 16) & 0xFF;
	}
	// DB_RENDER_CONTROL.DEPTH_CLEAR_ENABLE (0), STENCIL_CLEAR_ENABLE (1): the
	// draw writes DB_DEPTH_CLEAR and DB_STENCIL_CLEAR (7-0) without a test.
	// GX2 draws such a rectangle to clear a buffer with HiZ [R] radeon r600d.h,
	// [V console, gx2t_depthstencil hiz_on_*]
	depth.clear = regs[DB_RENDER_CONTROL / 4] & 1;
	depth.clear_value = as_float(regs[DB_DEPTH_CLEAR / 4]);
	depth.stencil_clear = (regs[DB_RENDER_CONTROL / 4] >> 1) & 1;
	depth.stencil_clear_value = regs[DB_STENCIL_CLEAR / 4] & 0xFF;
	// DB_RENDER_CONTROL.DEPTH_COPY (2), STENCIL_COPY (3) [R] radeon r600d.h.
	// GX2ConvertDepthBufferToTextureSurface (gx2.rpl debug 0x02061f0c) sets
	// both (0x80C) and draws a rectangle into color target 0 [V command
	// stream of gx2t_depthstencil dtex_*]
	depth.copy = (regs[DB_RENDER_CONTROL / 4] >> 2) & 3;
	// DB_RENDER_OVERRIDE.DISABLE_VIEWPORT_CLAMP (16). GX2 sets it to clear color
	// buffers through a depth buffer at the same address: the clear color is
	// the depth value, written unchanged.
	depth.clamp = !((regs[DB_RENDER_OVERRIDE / 4] >> 16) & 1);
	// DB_SHADER_CONTROL.Z_EXPORT_ENABLE (0): the pixel shader exports z
	// (PIXEL 61) [R] radeon r600d.h; GX2 sets it for gl_FragDepth
	depth.shader_z = regs[DB_SHADER_CONTROL / 4] & 1;
	depth.zmin = as_float(regs[PA_SC_VPORT_ZMIN_0 / 4]);
	depth.zmax = as_float(regs[PA_SC_VPORT_ZMAX_0 / 4]);
	depth.base = regs[DB_DEPTH_BASE / 4] << 8;
	depth.format = info & 7;
	depth.tile_mode = (info >> 15) & 0xF;
	depth.pitch = ((size & 0x3FF) + 1) * 8;
	depth.height = (((size >> 10) & 0xFFFFF) + 1) * 64 / depth.pitch;
	depth.samples = samples;

	switch (depth.format) {
		case DEPTH_16: depth.bpp = 16; break;
		case DEPTH_X8_24:
		case DEPTH_8_24:
		case DEPTH_X8_24_FLOAT:
		case DEPTH_8_24_FLOAT:
		case DEPTH_32_FLOAT: depth.bpp = 32; break;
		case DEPTH_X24_8_32_FLOAT: depth.bpp = 64; break;
		default: depth.bpp = 0; break;
	}

	depth.enabled = depth.base && (depth.test || depth.clear || depth.stencil || depth.stencil_clear || depth.copy);
	if (depth.enabled && !depth.bpp) {
		warnings.warn(0x05000000 | depth.format, StringUtils::format("depth format %i not implemented", depth.format));
		depth.enabled = false;
	}
}

void GPURenderState::read(const uint32_t *regs, GPUWarnings &warnings) {
	uint32_t mode = regs[PA_SU_SC_MODE_CNTL / 4];
	cull_front = mode & 1;
	cull_back = (mode >> 1) & 1;
	front_ccw = !((mode >> 2) & 1);
	provoking_last = (mode >> 19) & 1;
	pixel_center = (regs[PA_SU_VTX_CNTL / 4] & 1) ? 0.5f : 0.0f;
	static const float QUANT_SUBPIXELS[] = {16, 8, 4, 2, 1, 256, 1024, 4096};
	subpixels = QUANT_SUBPIXELS[(regs[PA_SU_VTX_CNTL / 4] >> 3) & 7];
	round_mode = (regs[PA_SU_VTX_CNTL / 4] >> 1) & 3;

	// POLY_MODE (3), POLYMODE_FRONT_PTYPE (7-5), POLYMODE_BACK_PTYPE (10-8) [R]
	// R6xx register reference
	poly_mode = (mode >> 3) & 1;
	poly_type[0] = (mode >> 5) & 7;
	poly_type[1] = (mode >> 8) & 7;
	// Polygon offset: POLY_OFFSET_FRONT_ENABLE (11), POLY_OFFSET_BACK_ENABLE
	// (12) [R] R6xx register reference. PA_SU_POLY_OFFSET_DB_FMT_CNTL:
	// POLY_OFFSET_NEG_NUM_DB_BITS (7-0), POLY_OFFSET_DB_IS_FLOAT_FMT (8) [R];
	// GX2 writes 0xF0 for D16, 0xE8 for the 24 bit formats, 0x1E9 for D32F
	// and 16 times the GX2SetPolygonOffset scale [V emulator log of
	// gx2t_depthstencil poffset_*]
	poly_offset[0] = (mode >> 11) & 1;
	poly_offset[1] = (mode >> 12) & 1;
	poly_offset_scale[0] = as_float(regs[PA_SU_POLY_OFFSET_FRONT_SCALE / 4]);
	poly_offset_units[0] = as_float(regs[PA_SU_POLY_OFFSET_FRONT_OFFSET / 4]);
	poly_offset_scale[1] = as_float(regs[PA_SU_POLY_OFFSET_BACK_SCALE / 4]);
	poly_offset_units[1] = as_float(regs[PA_SU_POLY_OFFSET_BACK_OFFSET / 4]);
	poly_offset_clamp = as_float(regs[PA_SU_POLY_OFFSET_CLAMP / 4]);
	uint32_t db_fmt = regs[PA_SU_POLY_OFFSET_DB_FMT_CNTL / 4];
	poly_offset_bits = -(int)(int8_t)(db_fmt & 0xFF);
	poly_offset_float = (db_fmt >> 8) & 1;
	// PA_SU_LINE_CNTL.WIDTH (15-0), PA_SU_POINT_SIZE HEIGHT (15-0) and WIDTH
	// (31-16): half the size in 12.4 fixed point [R] R6xx register reference,
	// sizes [V console, gx2t_raster lines_w3, points_12x4_limit8]
	line_width = (regs[PA_SU_LINE_CNTL / 4] & 0xFFFF) / 8.0f;
	point_height = (regs[PA_SU_POINT_SIZE / 4] & 0xFFFF) / 8.0f;
	point_width = (regs[PA_SU_POINT_SIZE / 4] >> 16) / 8.0f;

	vte_control = regs[PA_CL_VTE_CNTL / 4];
	clip_control = regs[PA_CL_CLIP_CNTL / 4];
	for (int i = 0; i < 6; i++) {
		viewport[i] = as_float(regs[PA_CL_VPORT_XSCALE_0 / 4 + i]);
	}

	uint32_t alpha = regs[SX_ALPHA_TEST_CONTROL / 4];
	alpha_test = (alpha >> 3) & 1;
	alpha_func = alpha & 7;
	alpha_ref = as_float(regs[SX_ALPHA_REF / 4]);

	// DB_ALPHA_TO_MASK: ALPHA_TO_MASK_ENABLE (0), ALPHA_TO_MASK_OFFSET0-3
	// (15-8), OFFSET_ROUND (16) [R] R6xx register reference; GX2 writes 0xAA
	// offsets for GX2_ALPHA_TO_MASK_MODE_NON_DITHERED and 0x78, 0xC6, 0x2D,
	// 0x93 with OFFSET_ROUND for DITHER_0/90/180/270 [RE] gx2.rpl
	// GX2InitAlphaToMaskReg
	uint32_t a2m = regs[DB_ALPHA_TO_MASK / 4];
	alpha_to_mask = a2m & 1;
	alpha_to_mask_offsets = (a2m >> 8) & 0xFF;
	alpha_to_mask_round = (a2m >> 16) & 1;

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
		warnings.warn(0x06000000, "window offset not implemented");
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

	// DB_RENDER_CONTROL.PERFECT_ZPASS_COUNTS (15) [R] radeon r600d.h: set by
	// GX2QueryBegin of an occlusion query, cleared by GX2QueryEnd [RE gx2.rpl
	// 0x0202bc34, 0x0202bf7c]. Only then the renderers count.
	zpass_counts = (regs[DB_RENDER_CONTROL / 4] >> 15) & 1;

	// PA_SC_AA_CONFIG.MSAA_NUM_SAMPLES (1-0); PA_SC_AA_SAMPLE_LOCS_MCTX: x and
	// y of samples 0-3 (4 bit signed, 1/16 pixel), _8S_WD1_MCTX samples 4-7;
	// PA_SC_AA_MASK: one byte per quad pixel (ULC, URC, LLC, LRC) [R] R6xx
	// register reference. Positions of GX2SetAAMode [RE] gx2.rpl 0x02036484
	// (2x: (4, 4), (-4, -4); 4x: (-2, -6), (6, -2), (-6, 2), (2, 6); 8x: (1,
	// -3), (-1, 3), (5, 1), (-3, -5), (-5, 5), (-7, -1), (3, 7), (7, -7)),
	// GX2SetAAModeEx writes its own (0x020366a8).
	uint32_t aa_config = regs[PA_SC_AA_CONFIG / 4];
	samples = 1 << (aa_config & 3);
	for (int s = 0; s < 8; s++) {
		uint32_t locs = regs[(s < 4 ? PA_SC_AA_SAMPLE_LOCS_MCTX : PA_SC_AA_SAMPLE_LOCS_8S_WD1_MCTX) / 4] >> ((s & 3) * 8);
		sample_x[s] = (int)((locs & 0xF) ^ 8) - 8;
		sample_y[s] = (int)(((locs >> 4) & 0xF) ^ 8) - 8;
	}
	uint32_t aa_mask_reg = regs[PA_SC_AA_MASK / 4];
	for (int i = 0; i < 4; i++) aa_mask[i] = (aa_mask_reg >> (i * 8)) & 0xFF;

	read_targets(regs, warnings);
	read_depth(regs, warnings);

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
	// An occlusion query counts the samples inside of the scissors without a
	// surface written too (console, gx2t_pipeline occ_nomask: 256 samples of
	// a 16x16 target with all channel masks 0)
	if (!zpass_counts) {
		scissor.x1 = std::min(scissor.x1, width);
		scissor.y1 = std::min(scissor.y1, height);
	}
}

// SPI_PS_INPUT_CNTL_n selects the parameter by semantic: SEMANTIC (7-0)
// The setup unit converts the window coordinates to fixed point with
// QUANT_MODE fractional bits (GX2: 1/256, truncated). Truncation of the
// fixed point value rounds towards minus infinity [V].
float GPURenderState::snap(float value) const {
	float scaled = value * subpixels;
	float lower = std::floor(scaled);
	switch (round_mode) {
		case 0: scaled = lower; break;
		case 1: scaled = std::floor(scaled + 0.5f); break;
		case 2: scaled = std::nearbyint(scaled); break; // the default rounding mode rounds to even
		default: scaled = scaled == lower || std::fmod(lower, 2.0f) != 0 ? lower : lower + 1; break;
	}
	return scaled / subpixels;
}

int GPURenderState::vs_param(uint32_t input, uint32_t param_mask) const {
	uint32_t semantic = ps_input_cntl[input] & 0xFF;
	for (int p = 0; p < 32; p++) {
		if ((param_mask >> p) & 1 && vs_semantic[p] == semantic) {
			return p;
		}
	}
	return -1;
}


GPUBackend *GPUBackend::create(const std::string &name, PhysicalMemory *physmem, const GPUTiling *tiling) {
	if (name == "sw") {
		return new GPURenderer(physmem, tiling);
	}
	if (name == "vk") {
		return new GPUVulkanRenderer(physmem, tiling, false);
	}
	if (name == "compare") {
		return new GPUCompareBackend(new GPURenderer(physmem, tiling), new GPUVulkanRenderer(physmem, tiling, true));
	}
	runtime_error("Unknown GPU backend: %s", name);
	return nullptr;
}


GPUCompareBackend::GPUCompareBackend(GPUBackend *reference, GPUBackend *test) :
	reference(reference),
	test(test)
{}

void GPUCompareBackend::reset() {
	reference->reset();
	test->reset();
}

// The test renderer reads its input from memory before the reference
// renderer changes it
void GPUCompareBackend::draw(const uint32_t *regs, const Draw &draw) {
	test->draw(regs, draw);
	reference->draw(regs, draw);
}

void GPUCompareBackend::flush() {
	reference->flush();
	test->flush();
}

void GPUCompareBackend::log_draws(uint32_t count) {
	reference->log_draws(count);
	test->log_draws(count);
}

// The counts of the software renderer, which stays responsible for memory
uint64_t GPUCompareBackend::zpass_count(int rb) {
	return reference->zpass_count(rb);
}
