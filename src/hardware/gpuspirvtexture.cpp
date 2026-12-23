#include "hardware/gpuspirv.h"
#include "hardware/gputexture.h"

#include "common/spirv.h"
#include "common/stringutils.h"

#include <cmath>


// Texture fetches of the Vulkan renderer's pixel shader: GPUTextureUnit
// (gputexture.cpp) operation by operation, with the texels that
// GPUTextureUnit::read_texels decoded into the draw data. What the resource
// and sampler registers select is known at translation time, but not the size
// of the texture (TextureData).

typedef SPIRVModule S;

static const uint32_t FLOAT_ONE = 0x3F800000;

// DIM of SQ_TEX_RESOURCE_WORD0
static const uint32_t DIM_1D = 0;
static const uint32_t DIM_3D = 2;
static const uint32_t DIM_CUBEMAP = 3;
static const uint32_t DIM_1D_ARRAY = 4;
static const uint32_t DIM_2D_ARRAY = 5;
static const uint32_t DIM_2D_ARRAY_MSAA = 7;

// TEX_INST
static const uint32_t TEX_LD = 0x03;
static const uint32_t TEX_GET_RESINFO = 0x04;
static const uint32_t TEX_GET_LOD = 0x06;
static const uint32_t TEX_FETCH4 = 0x0F;
static const uint32_t TEX_SAMPLE = 0x10;
static const uint32_t TEX_SAMPLE_L = 0x11;
static const uint32_t TEX_SAMPLE_LB = 0x12;
static const uint32_t TEX_SAMPLE_LZ = 0x13;
static const uint32_t TEX_SAMPLE_G = 0x14;
static const uint32_t TEX_SAMPLE_G_LZ = 0x17;
static const uint32_t TEX_SAMPLE_C = 0x18;
static const uint32_t TEX_SAMPLE_C_LB = 0x1A;
static const uint32_t TEX_SAMPLE_C_LZ = 0x1B;
static const uint32_t TEX_SAMPLE_C_G = 0x1C;
static const uint32_t TEX_SAMPLE_C_G_LZ = 0x1F;

// CLAMP_X/Y/Z of SQ_TEX_SAMPLER_WORD0
static const uint32_t CLAMP_WRAP = 0;
static const uint32_t CLAMP_MIRROR = 1;
static const uint32_t CLAMP_MIRROR_ONCE_LAST_TEXEL = 3;
static const uint32_t CLAMP_HALF_BORDER = 4;
static const uint32_t CLAMP_MIRROR_ONCE_HALF_BORDER = 5;
static const uint32_t CLAMP_BORDER = 6;
static const uint32_t CLAMP_MIRROR_ONCE_BORDER = 7;


// Bits of the filter result of a component [V console, see sample_level of
// gputexture.cpp]
static uint32_t filter_width(const uint32_t *comp_bits, int n) {
	if (comp_bits[n] == 4) return 8;
	if (comp_bits[n] > 2) return comp_bits[n];
	return std::max(std::max(comp_bits[0], comp_bits[1]), std::max(comp_bits[2], comp_bits[3]));
}

// The filter result is rounded to 1 / filter_step of a code, 0: not rounded
static uint32_t filter_step(uint32_t width) {
	return width >= 5 && width <= 8 ? 8 : width >= 10 && width <= 16 ? 4 : 0;
}

// The code of 1.0
static uint32_t max_code(uint32_t bits, bool sign) {
	return sign ? (1u << (bits - 1)) - 1 : (1u << bits) - 1;
}

static bool is_compare(uint32_t inst) {
	return inst >= TEX_SAMPLE_C && inst <= TEX_SAMPLE_C_G_LZ;
}


uint32_t GPUShaderTranslator::dadd(uint32_t a, uint32_t b) {
	return m->op(S::OpFAdd, t_double, {a, b});
}

uint32_t GPUShaderTranslator::dsub(uint32_t a, uint32_t b) {
	return m->op(S::OpFSub, t_double, {a, b});
}

uint32_t GPUShaderTranslator::dmul(uint32_t a, uint32_t b) {
	return m->op(S::OpFMul, t_double, {a, b});
}

uint32_t GPUShaderTranslator::double_min(uint32_t a, uint32_t b) {
	return select_type(t_double, m->op(S::OpFOrdLessThan, t_bool, {b, a}), b, a);
}

uint32_t GPUShaderTranslator::double_max(uint32_t a, uint32_t b) {
	return select_type(t_double, m->op(S::OpFOrdLessThan, t_bool, {a, b}), b, a);
}

// Field of a level of the view (TD_LEVELS): 0 width, 1 height, 2 slices,
// 3 dword of the texels
uint32_t GPUShaderTranslator::tex_level(const TexFetch &fetch, uint32_t level, uint32_t field) {
	uint32_t base = DD_TEXTURES + fetch.slot * TD_SIZE + TD_LEVELS + field;
	return data(m->op(S::OpIAdd, t_uint, {c(base), m->op(S::OpIMul, t_uint, {level, c(4)})}));
}

// read_texel_raw (codes: the texel as NUM_INT)
void GPUShaderTranslator::tex_read(const TexFetch &fetch, uint32_t level, uint32_t x, uint32_t y, uint32_t slice,
	uint32_t sample, bool codes, uint32_t *raw)
{
	uint32_t stride = GPUTextureUnit::filters_codes(fetch.texture.element) ? 8 : 4;
	uint32_t width = tex_level(fetch, level, 0), height = tex_level(fetch, level, 1);
	auto add = [&](uint32_t a, uint32_t b) { return m->op(S::OpIAdd, t_uint, {a, b}); };
	auto mul = [&](uint32_t a, uint32_t b) { return m->op(S::OpIMul, t_uint, {a, b}); };
	uint32_t index = add(mul(add(mul(slice, height), y), width), x);
	index = add(mul(index, c(fetch.texture.samples)), sample);
	index = add(mul(index, c(stride)), tex_level(fetch, level, 3));
	if (codes) index = add(index, c(4));
	uint32_t &buffer = v_texels[fetch.slot];
	if (!buffer) {
		buffer = m->variable(m->type_pointer(S::STORAGE_BUFFER, t_readonly_block), S::STORAGE_BUFFER);
		m->decorate(buffer, S::DECORATION_DESCRIPTOR_SET, {0});
		m->decorate(buffer, S::DECORATION_BINDING, {BINDING_TEXELS + fetch.slot});
	}
	for (uint32_t k = 0; k < 4; k++) {
		uint32_t ptr = m->op(S::OpAccessChain, m->type_pointer(S::STORAGE_BUFFER, t_uint), {buffer, c(0), add(index, c(k))});
		raw[k] = load(t_uint, ptr);
	}
}

// apply_clamp: the texel index of one axis, -1 for the border color
uint32_t GPUShaderTranslator::tex_clamp(uint32_t coord, uint32_t size, uint32_t mode, bool bilinear) {
	auto lt = [&](uint32_t a, uint32_t b) { return m->op(S::OpSLessThan, t_bool, {a, b}); };
	auto sub = [&](uint32_t a, uint32_t b) { return m->op(S::OpISub, t_int, {a, b}); };
	auto sel = [&](uint32_t cond, uint32_t a, uint32_t b) { return select_type(t_int, cond, a, b); };
	uint32_t zero = m->const_int(0), one = m->const_int(1);
	// The remainder of the floored division. Vulkan leaves OpSRem and OpSMod
	// undefined for negative operands, so it is unsigned: of -1 - coord for a
	// negative coordinate, counted from the end.
	auto wrap = [&](uint32_t length) {
		uint32_t negative = lt(coord, zero);
		uint32_t distance = as_uint(sel(negative, sub(m->const_int(-1), coord), coord));
		uint32_t r = m->op(S::OpBitcast, t_int, {m->op(S::OpUMod, t_uint, {distance, as_uint(length)})});
		return sel(negative, sub(sub(length, one), r), r);
	};
	if (mode == CLAMP_WRAP) return wrap(size);
	if (mode == CLAMP_MIRROR) {
		uint32_t period = m->op(S::OpIMul, t_int, {size, m->const_int(2)});
		uint32_t r = wrap(period);
		return sel(lt(r, size), r, sub(sub(period, one), r));
	}
	if (mode == CLAMP_MIRROR_ONCE_LAST_TEXEL || mode == CLAMP_MIRROR_ONCE_HALF_BORDER || mode == CLAMP_MIRROR_ONCE_BORDER) {
		coord = sel(lt(coord, zero), sub(m->const_int(-1), coord), coord);
	}
	bool border = mode == CLAMP_BORDER || mode == CLAMP_MIRROR_ONCE_BORDER ||
		(bilinear && (mode == CLAMP_HALF_BORDER || mode == CLAMP_MIRROR_ONCE_HALF_BORDER));
	if (border) {
		uint32_t outside = lor(lt(coord, zero), m->op(S::OpSGreaterThanEqual, t_bool, {coord, size}));
		return sel(outside, m->const_int(-1), coord);
	}
	return m->ext(S::GLSL_SMax, t_int, {zero, m->ext(S::GLSL_SMin, t_int, {coord, sub(size, one)})});
}

// depth_compare with depth_reference: 1.0 if the compare passes, else 0.0
uint32_t GPUShaderTranslator::tex_compare(const TexFetch &fetch, uint32_t texel) {
	const GPUTextureUnit::Element &element = fetch.texture.element;
	uint32_t ref = fetch.coord[3];
	uint32_t bits[4];
	bool is_float = true;
	if (element.num_format == GPUTextureUnit::NUM_NORM && !element.format_signed[0] &&
		GPUTextureUnit::format_components(element.format, bits, &is_float) && !is_float && bits[0])
	{
		double max = (double)((1ull << bits[0]) - 1);
		uint32_t value = double_min(double_max(to_double(ref), cd(0)), cd(1));
		value = m->ext(S::GLSL_Floor, t_double, {dadd(dmul(value, cd(max)), cd(0.5))});
		ref = to_float(div_double(value, cd(max)));
	}
	uint32_t func = (fetch.sampler[0] >> 26) & 7;
	uint32_t pass;
	switch (func) {
		case 1: pass = m->op(S::OpFOrdLessThan, t_bool, {ref, texel}); break;
		case 2: pass = m->op(S::OpFOrdEqual, t_bool, {ref, texel}); break;
		case 3: pass = m->op(S::OpFOrdLessThanEqual, t_bool, {ref, texel}); break;
		case 4: pass = m->op(S::OpFOrdGreaterThan, t_bool, {ref, texel}); break;
		case 5: pass = m->op(S::OpFUnordNotEqual, t_bool, {ref, texel}); break;
		case 6: pass = m->op(S::OpFOrdGreaterThanEqual, t_bool, {ref, texel}); break;
		case 7: pass = m->const_bool(true); break;
		default: pass = m->const_bool(false); break;
	}
	return select_type(t_float, pass, cf(1), cf(0));
}

// sample_level: one level, u and v texel coordinates of the level (float)
void GPUShaderTranslator::tex_sample_level(const TexFetch &fetch, uint32_t level, uint32_t u, uint32_t v,
	uint32_t slice, bool bilinear, uint32_t *raw)
{
	const GPUTextureUnit::Texture &texture = fetch.texture;
	const GPUTextureUnit::Element &element = texture.element;
	uint32_t clamp_x = fetch.sampler[0] & 7;
	uint32_t clamp_y = (fetch.sampler[0] >> 3) & 7;
	bool compare = is_compare(fetch.inst);
	bool integer_format = element.num_format == GPUTextureUnit::NUM_INT;

	uint32_t wu = tex_level(fetch, level, 0), hu = tex_level(fetch, level, 1);
	uint32_t w = m->op(S::OpBitcast, t_int, {wu}), h = m->op(S::OpBitcast, t_int, {hu});
	auto prepare = [&](uint32_t coord, uint32_t size, uint32_t mode) {
		uint32_t fsize = m->op(S::OpConvertSToF, t_float, {size});
		if (bilinear && mode == CLAMP_HALF_BORDER) coord = float_min(float_max(coord, cf(0)), fsize);
		if (bilinear && mode == CLAMP_MIRROR_ONCE_HALF_BORDER) {
			coord = float_min(float_max(coord, m->op(S::OpFNegate, t_float, {fsize})), fsize);
		}
		return coord;
	};
	u = prepare(u, w, clamp_x);
	v = prepare(v, h, clamp_y);

	uint32_t info = DD_TEXTURES + fetch.slot * TD_SIZE;
	uint32_t border[4], border_code[4];
	for (uint32_t k = 0; k < 4; k++) {
		border[k] = data(c(info + TD_BORDER + k));
		border_code[k] = data(c(info + TD_BORDER_CODES + k));
	}
	uint32_t comp_bits[4];
	bool comp_float = true;
	bool known = GPUTextureUnit::format_components(element.format, comp_bits, &comp_float) && !comp_float;
	if (!known) comp_bits[0] = comp_bits[1] = comp_bits[2] = comp_bits[3] = 0;
	uint32_t zero = m->const_int(0);
	auto negative = [&](uint32_t value) { return m->op(S::OpSLessThan, t_bool, {value, zero}); };
	auto to_uint = [&](uint32_t value) { return m->op(S::OpBitcast, t_uint, {m->ext(S::GLSL_SMax, t_int, {value, zero})}); };

	if (!bilinear) {
		uint32_t x = tex_clamp(m->op(S::OpBitcast, t_int, {float_to_int(m->ext(S::GLSL_Floor, t_float, {u}))}), w, clamp_x, false);
		uint32_t y = tex_clamp(m->op(S::OpBitcast, t_int, {float_to_int(m->ext(S::GLSL_Floor, t_float, {v}))}), h, clamp_y, false);
		uint32_t outside = lor(negative(x), negative(y));
		uint32_t texel[4];
		tex_read(fetch, level, to_uint(x), to_uint(y), slice, c(0), false, texel);
		for (int k = 0; k < 4; k++) raw[k] = select(outside, border[k], texel[k]);
		if (compare) {
			uint32_t value = as_uint(tex_compare(fetch, as_float(raw[0])));
			raw[0] = raw[1] = raw[2] = raw[3] = value;
		}
		return;
	}

	// Fixed point with 8 fractional bits, interpolated coordinates a little
	// lower (see sample_level). x / 256 is x * (1 / 256): both exact.
	uint32_t bias = select_type(t_float, fetch.interpolated, cf(1), cf(0));
	auto fixed = [&](uint32_t coord) {
		uint32_t value = m->ext(S::GLSL_RoundEven, t_float, {fmul(fsub(coord, cf(0.5f)), cf(65536.0f))});
		value = m->ext(S::GLSL_Floor, t_float, {fmul(fsub(value, bias), cf(1.0f / 256))});
		return fmul(value, cf(1.0f / 256));
	};
	uint32_t fu = fixed(u), fv = fixed(v);
	uint32_t x0 = m->op(S::OpBitcast, t_int, {float_to_int(m->ext(S::GLSL_Floor, t_float, {fu}))});
	uint32_t y0 = m->op(S::OpBitcast, t_int, {float_to_int(m->ext(S::GLSL_Floor, t_float, {fv}))});
	uint32_t fx = fsub(fu, m->op(S::OpConvertSToF, t_float, {x0}));
	uint32_t fy = fsub(fv, m->op(S::OpConvertSToF, t_float, {y0}));
	uint32_t x1 = m->op(S::OpIAdd, t_int, {x0, m->const_int(1)});
	uint32_t y1 = m->op(S::OpIAdd, t_int, {y0, m->const_int(1)});
	uint32_t xs[4] = {x0, x1, x0, x1}, ys[4] = {y0, y0, y1, y1};

	bool block = GPUTextureUnit::is_compressed(element.format);
	if (block) {
		for (int k = 0; k < 4; k++) comp_bits[k] = element.format == GPUTextureUnit::FMT_BC2 && k == 3 ? 4 : 8;
	}
	bool codes = element.num_format == GPUTextureUnit::NUM_NORM && !element.srgb && (known || block) && !compare;
	uint32_t color[4];

	// The filter with the double arithmetic of the interpreter
	auto filter_doubles = [&]() {
		uint32_t wx = to_double(fx), wy = to_double(fy);
		uint32_t one_x = dsub(cd(1), wx), one_y = dsub(cd(1), wy);
		uint32_t weight[4] = {dmul(one_x, one_y), dmul(wx, one_y), dmul(one_x, wy), dmul(wx, wy)};
	if (codes) {
			uint32_t code[4][4];
			for (int k = 0; k < 4; k++) {
				uint32_t x = tex_clamp(xs[k], w, clamp_x, true), y = tex_clamp(ys[k], h, clamp_y, true);
				uint32_t outside = lor(negative(x), negative(y));
				uint32_t value[4];
				tex_read(fetch, level, to_uint(x), to_uint(y), slice, c(0), !block, value);
				for (int n = 0; n < 4; n++) {
					uint32_t texel;
					if (block) {
						double max = element.format_signed[n] ? 127 : (double)((1u << comp_bits[n]) - 1);
						texel = dmul(to_double(as_float(value[n])), cd(max * 8));
						texel = dmul(m->ext(S::GLSL_Floor, t_double, {dadd(texel, cd(0.5))}), cd(0.125));
					}
					else if (element.format_signed[n]) {
						texel = m->op(S::OpConvertSToF, t_double, {m->op(S::OpBitcast, t_int, {value[n]})});
					}
					else texel = m->op(S::OpConvertUToF, t_double, {value[n]});
					code[k][n] = select_type(t_double, outside, m->op(S::OpConvertUToF, t_double, {border_code[n]}), texel);
				}
			}
			for (int n = 0; n < 4; n++) {
				uint32_t bits = comp_bits[n];
				if (!bits) {
					color[n] = cf(n == 3 ? 1.0f : 0.0f);
					continue;
				}
				bool sign = element.format_signed[n];
				double scale = sign ? (double)((1ull << (bits - 1)) - 1) : (double)((1ull << bits) - 1);
				uint32_t sum = cd(0);
				for (int k = 0; k < 4; k++) {
					uint32_t value = sign ? double_max(code[k][n], cd(-scale)) : code[k][n];
					sum = dadd(sum, dmul(weight[k], value));
				}
				uint32_t width = filter_width(comp_bits, n);
				double wide = sign ? (double)((1ull << (width - 1)) - 1) : (double)((1ull << width) - 1);
				double step = width >= 5 && width <= 8 ? 8 : width >= 10 && width <= 16 ? 4 : 0;
				if (step) {
					uint32_t value = dmul(div_double(dmul(sum, cd(wide)), cd(scale)), cd(step));
					if (block) value = m->ext(S::GLSL_Floor, t_double, {dadd(value, cd(0.5))});
					else value = m->ext(S::GLSL_Ceil, t_double, {dsub(value, cd(1e-6))});
					sum = dadd(dmul(value, cd(1 / step)), cd(0));
					scale = wide;
				}
				color[n] = to_float(double_max(div_double(sum, cd(scale)), cd(-1)));
			}
		}
		else {
			uint32_t t[4][4];
			for (int k = 0; k < 4; k++) {
				uint32_t x = tex_clamp(xs[k], w, clamp_x, true), y = tex_clamp(ys[k], h, clamp_y, true);
				uint32_t outside = lor(negative(x), negative(y));
				uint32_t value[4];
				tex_read(fetch, level, to_uint(x), to_uint(y), slice, c(0), false, value);
				for (int n = 0; n < 4; n++) {
					uint32_t texel = integer_format ? m->op(S::OpConvertUToF, t_float, {value[n]}) : as_float(value[n]);
					t[k][n] = select_type(t_float, outside, as_float(border[n]), texel);
				}
				if (compare) {
					uint32_t result = tex_compare(fetch, t[k][0]);
					t[k][0] = t[k][1] = t[k][2] = t[k][3] = result;
				}
			}
			// Like the software renderer's double sum compiled for x86: exact
			// denormals, the first NaN texel is the result (quieted), a NaN made
			// by the sum (inf * 0, inf - inf) is the default NaN 0xFFC00000. The
			// conversions of the host GPU may flush denormals and change NaNs.
			// The texels of the sRGB formats with integer components are neither.
			bool plain = element.srgb && known && clamp_x < CLAMP_HALF_BORDER && clamp_y < CLAMP_HALF_BORDER;
			for (int n = 0; n < 4; n++) {
				uint32_t sum = cd(0);
				for (int k = 0; k < 4; k++) {
					sum = dadd(sum, dmul(weight[k], plain ? to_double(t[k][n]) : bits_to_double(as_uint(t[k][n]))));
				}
				if (plain) {
					color[n] = select_type(t_float, m->op(S::OpIsNan, t_bool, {sum}), as_float(c(0xFFC00000)), to_float(sum));
					continue;
				}
				uint32_t bits = select(m->op(S::OpIsNan, t_bool, {sum}), c(0xFFC00000), double_to_bits(sum));
				for (int k = 3; k >= 0; k--) {
					uint32_t texel = as_uint(t[k][n]);
					bits = select(is_nan_bits(texel), m->op(S::OpBitwiseOr, t_uint, {texel, c(0x400000)}), bits);
				}
				color[n] = as_float(bits);
			}
		}
	};

	// The weights are integers / 65536 and the codes integers (of 1/8 for the
	// block compressed formats), so the filter of codes with up to 12 bits
	// and the sum of depth compare results are exact in 32 bit integers.
	uint32_t steps[4];
	bool integers = codes;
	for (int n = 0; n < 4 && codes; n++) {
		uint32_t bits = comp_bits[n], width = filter_width(comp_bits, n);
		steps[n] = filter_step(width);
		if (!bits) continue;
		uint32_t code = max_code(bits, element.format_signed[n]); // 0: one signed bit
		if (!steps[n] || width > 12 || !code || max_code(width, element.format_signed[n]) % code) integers = false;
	}
	auto filter_integers = [&]() {
		auto fixed_weight = [&](uint32_t f) {
			return m->op(S::OpConvertFToS, t_int, {fmul(f, cf(256))});
		};
		auto isub = [&](uint32_t a, uint32_t b) { return m->op(S::OpISub, t_int, {a, b}); };
		auto iadd = [&](uint32_t a, uint32_t b) { return m->op(S::OpIAdd, t_int, {a, b}); };
		auto imul = [&](uint32_t a, uint32_t b) { return m->op(S::OpIMul, t_int, {a, b}); };
		uint32_t ix = fixed_weight(fx), iy = fixed_weight(fy);
		uint32_t jx = isub(m->const_int(256), ix), jy = isub(m->const_int(256), iy);
		uint32_t iweight[4] = {imul(jx, jy), imul(ix, jy), imul(jx, iy), imul(ix, iy)};
		uint32_t sum[4] = {zero, zero, zero, zero};
		for (int k = 0; k < 4; k++) {
			uint32_t x = tex_clamp(xs[k], w, clamp_x, true), y = tex_clamp(ys[k], h, clamp_y, true);
			uint32_t outside = lor(negative(x), negative(y));
			uint32_t value[4];
			tex_read(fetch, level, to_uint(x), to_uint(y), slice, c(0), integers && !block, value);
			if (compare) {
				uint32_t texel = select_type(t_float, outside, as_float(border[0]), as_float(value[0]));
				uint32_t pass = m->op(S::OpFOrdNotEqual, t_bool, {tex_compare(fetch, texel), cf(0)});
				sum[0] = iadd(sum[0], select_type(t_int, pass, iweight[k], zero));
				continue;
			}
			for (int n = 0; n < 4; n++) {
				if (!comp_bits[n]) continue;
				uint32_t texel = value[n], outer = border_code[n];
				if (block) {
					// Never near the middle of two eighths: the decoder
					// interpolates in thirds, fifths and sevenths
					float max = element.format_signed[n] ? 127 : (float)((1u << comp_bits[n]) - 1);
					texel = m->ext(S::GLSL_Floor, t_float, {fadd(fmul(as_float(value[n]), cf(max * 8)), cf(0.5f))});
					texel = as_uint(m->op(S::OpConvertFToS, t_int, {texel}));
					outer = m->op(S::OpShiftLeftLogical, t_uint, {outer, c(3)});
				}
				uint32_t code = m->op(S::OpBitcast, t_int, {select(outside, outer, texel)});
				if (element.format_signed[n]) {
					int32_t low = -(int32_t)max_code(comp_bits[n], true) * (block ? 8 : 1);
					code = m->ext(S::GLSL_SMax, t_int, {code, m->const_int(low)});
				}
				sum[n] = iadd(sum[n], imul(iweight[k], code));
			}
		}
		for (int n = 0; n < 4; n++) {
			if (compare) {
				color[n] = fmul(m->op(S::OpConvertSToF, t_float, {sum[0]}), cf(1.0f / 65536));
			}
			else if (!comp_bits[n]) {
				color[n] = cf(n == 3 ? 1.0f : 0.0f);
				continue;
			}
			else {
				uint32_t wide = max_code(filter_width(comp_bits, n), element.format_signed[n]);
				uint32_t ratio = wide / max_code(comp_bits[n], element.format_signed[n]);
				uint32_t value = imul(sum[n], m->const_int(ratio * (block ? 1 : steps[n])));
				value = iadd(value, m->const_int(block ? 32768 : 65535)); // round / round up
				value = m->op(S::OpShiftRightArithmetic, t_int, {value, c(16)});
				color[n] = float_max(div_small(m->op(S::OpConvertSToF, t_float, {value}), (float)(wide * steps[n])), cf(-1));
			}
		}
	};
	if (integers || compare) {
		// A coordinate that is NaN or beyond the integer range has weights
		// outside of 0 to 1
		auto in_range = [&](uint32_t f) {
			return land(m->op(S::OpFOrdGreaterThanEqual, t_bool, {f, cf(0)}), m->op(S::OpFOrdLessThan, t_bool, {f, cf(1)}));
		};
		uint32_t valid = land(in_range(fx), in_range(fy));
		uint32_t result[4];
		for (int n = 0; n < 4; n++) result[n] = m->local(m->type_pointer(S::STORAGE_FUNCTION, t_float));
		begin_if(valid);
		filter_integers();
		for (int n = 0; n < 4; n++) store(result[n], color[n]);
		end_if();
		begin_if(lnot(valid));
		filter_doubles();
		for (int n = 0; n < 4; n++) store(result[n], color[n]);
		end_if();
		for (int n = 0; n < 4; n++) color[n] = load(t_float, result[n]);
	}
	else filter_doubles();
	for (int n = 0; n < 4; n++) raw[n] = integer_format ? float_to_uint(color[n]) : as_uint(color[n]);
}

// The filter of the magnification (magnify true) or minification filter
void GPUShaderTranslator::tex_sample_filter(const TexFetch &fetch, uint32_t level, uint32_t u, uint32_t v,
	uint32_t slice, uint32_t magnify, uint32_t *raw)
{
	uint32_t mag_filter = (fetch.sampler[0] >> 9) & 7;
	uint32_t min_filter = (fetch.sampler[0] >> 12) & 7;
	if ((mag_filter != 0) == (min_filter != 0)) {
		tex_sample_level(fetch, level, u, v, slice, mag_filter != 0, raw);
		return;
	}
	uint32_t point[4], bilinear[4];
	tex_sample_level(fetch, level, u, v, slice, false, point);
	tex_sample_level(fetch, level, u, v, slice, true, bilinear);
	uint32_t use_bilinear = select_type(t_bool, magnify, m->const_bool(mag_filter != 0), m->const_bool(min_filter != 0));
	for (int k = 0; k < 4; k++) raw[k] = select(use_bilinear, bilinear[k], point[k]);
}

// blend: linear filter between two levels or slices (fraction: double).
// blended: a and b are results of tex_blend
void GPUShaderTranslator::tex_blend(const TexFetch &fetch, const uint32_t *a, const uint32_t *b, uint32_t fraction,
	bool blended, uint32_t *result)
{
	const GPUTextureUnit::Element &element = fetch.texture.element;
	uint32_t comp_bits[4];
	bool comp_float = true;
	bool known = GPUTextureUnit::format_components(element.format, comp_bits, &comp_float) && !comp_float &&
		element.num_format == GPUTextureUnit::NUM_NORM && !element.srgb;
	auto blend = [&](int n) {
		uint32_t va = bits_to_double(a[n]), vb = bits_to_double(b[n]);
		double scale = 1;
		if (known && comp_bits[n] && !element.format_signed[n]) {
			scale = (double)((1ull << comp_bits[n]) - 1);
			va = dmul(m->ext(S::GLSL_Floor, t_double, {dadd(dmul(dmul(va, cd(scale)), cd(8)), cd(0.5))}), cd(0.125));
			vb = dmul(m->ext(S::GLSL_Floor, t_double, {dadd(dmul(dmul(vb, cd(scale)), cd(8)), cd(0.5))}), cd(0.125));
		}
		uint32_t value = dadd(dmul(va, dsub(cd(1), fraction)), dmul(vb, fraction));
		if (scale != 1) value = div_double(value, cd(scale));
		// NaNs and denormals as in tex_sample_level
		uint32_t bits = select(m->op(S::OpIsNan, t_bool, {value}), c(0xFFC00000), double_to_bits(value));
		bits = select(is_nan_bits(b[n]), m->op(S::OpBitwiseOr, t_uint, {b[n], c(0x400000)}), bits);
		return select(is_nan_bits(a[n]), m->op(S::OpBitwiseOr, t_uint, {a[n], c(0x400000)}), bits);
	};

	// Codes and filter results that were rounded to a step are not near the
	// middle of two eighths of a code, so float finds the same eighth
	// (checked for all of them). Values outside of 0 to 1 come from
	// coordinates beyond the integer range.
	bool eighths[4] = {false};
	uint32_t valid = m->const_bool(true);
	for (int n = 0; n < 4; n++) {
		eighths[n] = known && !blended && comp_bits[n] && comp_bits[n] <= 16 && !element.format_signed[n] &&
			filter_step(filter_width(comp_bits, n));
		if (!eighths[n]) continue;
		uint32_t larger = m->ext(S::GLSL_UMax, t_uint, {a[n], b[n]}); // negative numbers and NaNs are above
		valid = land(valid, m->op(S::OpULessThanEqual, t_bool, {larger, c(FLOAT_ONE)}));
	}
	uint32_t values[4];
	for (int n = 0; n < 4; n++) {
		if (element.num_format == GPUTextureUnit::NUM_INT) {
			result[n] = select(m->op(S::OpFOrdLessThan, t_bool, {fraction, cd(0.5)}), a[n], b[n]);
		}
		else if (!eighths[n]) result[n] = blend(n);
		else {
			float max = (float)max_code(comp_bits[n], false);
			auto round = [&](uint32_t value) {
				return to_double(m->ext(S::GLSL_Floor, t_float, {fadd(fmul(as_float(value), cf(max * 8)), cf(0.5f))}));
			};
			uint32_t sum = dadd(dmul(round(a[n]), dsub(cd(1), fraction)), dmul(round(b[n]), fraction));
			values[n] = m->local(m->type_pointer(S::STORAGE_FUNCTION, t_uint));
			store(values[n], as_uint(to_float(div_double(sum, cd(max * 8.0), cd(1 / (max * 8.0))))));
		}
	}
	if (!eighths[0] && !eighths[1] && !eighths[2] && !eighths[3]) return;
	begin_if(lnot(valid));
	for (int n = 0; n < 4; n++) {
		if (eighths[n]) store(values[n], blend(n));
	}
	end_if();
	for (int n = 0; n < 4; n++) {
		if (eighths[n]) result[n] = load(t_uint, values[n]);
	}
}

// fetch_texture
// Like lod_log2 of the interpreter: linear between the log2 of the
// mantissas 1 + k/8 (constants of the C library), rounded to 6 fractional
// bits. length: float above 0
uint32_t GPUShaderTranslator::lod_log2(uint32_t length) {
	uint32_t bits = as_uint(length);
	uint32_t exponent = m->op(S::OpISub, t_int, {m->op(S::OpBitcast, t_int,
		{m->op(S::OpShiftRightLogical, t_uint, {bits, c(23)})}), m->const_int(127)});
	uint32_t k = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {bits, c(20)}), c(7)});
	uint32_t t = m->op(S::OpFMul, t_double, {m->op(S::OpConvertUToF, t_double,
		{m->op(S::OpBitwiseAnd, t_uint, {bits, c(0xFFFFF)})}), cd(1.0 / 1048576.0)});
	uint32_t la = cd(std::log2(1 + 7 / 8.0)), lb = cd(std::log2(2.0));
	for (int n = 6; n >= 0; n--) {
		uint32_t is = m->op(S::OpIEqual, t_bool, {k, c(n)});
		la = select_type(t_double, is, cd(std::log2(1 + n / 8.0)), la);
		lb = select_type(t_double, is, cd(std::log2(1 + n / 8.0 + 1 / 8.0)), lb);
	}
	uint32_t value = m->op(S::OpFAdd, t_double, {m->op(S::OpConvertSToF, t_double, {exponent}),
		m->op(S::OpFMul, t_double, {la, m->op(S::OpFSub, t_double, {cd(1.0), t})})});
	value = m->op(S::OpFAdd, t_double, {value, m->op(S::OpFMul, t_double, {lb, t})});
	value = m->ext(S::GLSL_Floor, t_double, {m->op(S::OpFAdd, t_double, {m->op(S::OpFMul, t_double, {value, cd(64.0)}), cd(0.5)})});
	return to_float(m->op(S::OpFMul, t_double, {value, cd(1.0 / 64.0)}));
}

void GPUShaderTranslator::emit_texture_fetch(const TexFetch &fetch, uint32_t *result) {
	const GPUTextureUnit::Texture &texture = fetch.texture;
	bool integer_format = texture.element.num_format == GPUTextureUnit::NUM_INT;
	uint32_t levels = texture.last_level >= texture.base_level ? texture.last_level - texture.base_level + 1 : 1;
	if (levels > MAX_TEXTURE_LEVELS) {
		warn(0x13000000, "texture with more than 16 levels");
		levels = MAX_TEXTURE_LEVELS;
	}
	auto ult = [&](uint32_t a, uint32_t b) { return m->op(S::OpULessThan, t_bool, {a, b}); };
	auto uadd = [&](uint32_t a, uint32_t b) { return m->op(S::OpIAdd, t_uint, {a, b}); };
	// TD_WIDTH, TD_HEIGHT or TD_DEPTH
	auto full_size = [&](uint32_t field) { return data(c(DD_TEXTURES + fetch.slot * TD_SIZE + field)); };

	if (fetch.inst == TEX_GET_RESINFO) {
		uint32_t lod = fetch.coord_bits[0];
		uint32_t inside = ult(lod, c(levels));
		uint32_t level = m->ext(S::GLSL_UMin, t_uint, {uadd(c(texture.base_level), lod), c(31)});
		auto size = [&](uint32_t value) {
			return m->ext(S::GLSL_UMax, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {value, level}), c(1)});
		};
		result[0] = select(inside, size(full_size(TD_WIDTH)), c(0));
		result[1] = select(inside, size(full_size(TD_HEIGHT)), c(0));
		uint32_t depth = full_size(TD_DEPTH);
		result[2] = select(inside, texture.dim == DIM_3D ? size(depth) : depth, c(0));
		result[3] = c(levels);
		return;
	}

	bool array = texture.dim == DIM_1D_ARRAY || texture.dim == DIM_2D_ARRAY || texture.dim == DIM_2D_ARRAY_MSAA;
	uint32_t raw[4];

	if (fetch.inst == TEX_LD) {
		uint32_t x = uadd(fetch.coord_bits[0], c((uint32_t)fetch.offset[0]));
		uint32_t y = texture.dim == DIM_1D ? c(0) : uadd(fetch.coord_bits[1], c((uint32_t)fetch.offset[1]));
		uint32_t slice = array || texture.dim == DIM_3D ? fetch.coord_bits[texture.dim == DIM_1D_ARRAY ? 1 : 2] : c(0);
		uint32_t lod = fetch.coord_bits[3];
		uint32_t sample = c(0);
		if (texture.samples > 1) {
			sample = m->op(S::OpBitwiseAnd, t_uint, {lod, c(texture.samples - 1)});
			lod = c(0);
		}
		uint32_t level = m->ext(S::GLSL_UMin, t_uint, {lod, c(levels - 1)});
		uint32_t valid = land(ult(lod, c(levels)), land(ult(x, tex_level(fetch, level, 0)), ult(y, tex_level(fetch, level, 1))));
		// [V] The interpreter reads the slice without a limit
		uint32_t slices = tex_level(fetch, level, 2);
		slice = m->ext(S::GLSL_UMin, t_uint, {slice, m->op(S::OpISub, t_uint, {slices, c(1)})});
		uint32_t texel[4];
		tex_read(fetch, level, select(valid, x, c(0)), select(valid, y, c(0)), slice, sample, false, texel);
		for (int k = 0; k < 4; k++) raw[k] = select(valid, texel[k], c(0));
	}
	else {
		uint32_t mag_filter = (fetch.sampler[0] >> 9) & 7;
		uint32_t min_filter = (fetch.sampler[0] >> 12) & 7;

		uint32_t slice = c(0);
		if (array) {
			uint32_t s = fetch.coord[texture.dim == DIM_1D_ARRAY ? 1 : 2];
			uint32_t value = float_max(cf(0), m->ext(S::GLSL_Floor, t_float, {fadd(s, cf(0.5f))}));
			uint32_t last = m->op(S::OpISub, t_uint, {full_size(TD_DEPTH), c(1)});
			slice = float_to_uint(float_min(value, m->op(S::OpConvertUToF, t_float, {last})));
		}
		// Cube maps: the face in z, S and T in 1-2
		uint32_t coord[2] = {fetch.coord[0], fetch.coord[1]};
		if (texture.dim == DIM_CUBEMAP) {
			uint32_t value = float_max(cf(0), m->ext(S::GLSL_Floor, t_float, {fadd(fetch.coord[2], cf(0.5f))}));
			slice = float_to_uint(float_min(value, cf(5)));
			coord[0] = fsub(coord[0], cf(1));
			coord[1] = fsub(coord[1], cf(1));
		}

		// FETCH4: the first component of the four texels of bilinear
		// filtering in level 0, like the interpreter
		if (fetch.inst == TEX_FETCH4) {
			uint32_t width = m->op(S::OpConvertUToF, t_float, {tex_level(fetch, c(0), 0)});
			uint32_t height = m->op(S::OpConvertUToF, t_float, {tex_level(fetch, c(0), 1)});
			uint32_t lu = fetch.normalized[0] ? fmul(coord[0], width) : coord[0];
			uint32_t lv = fetch.normalized[1] ? fmul(coord[1], height) : coord[1];
			lu = fsub(fadd(lu, cf((float)fetch.offset[0])), cf(0.5f));
			lv = fsub(fadd(lv, cf((float)fetch.offset[1])), cf(0.5f));
			uint32_t u0 = m->ext(S::GLSL_Floor, t_float, {lu}), v0 = m->ext(S::GLSL_Floor, t_float, {lv});
			static const float du[4] = {1.5f, 0.5f, 1.5f, 0.5f}, dv[4] = {0.5f, 1.5f, 1.5f, 0.5f};
			uint32_t count = GPUTextureUnit::fetch_components(texture.element.format);
			uint32_t sel = texture.swizzle[0];
			for (int k = 0; k < 4; k++) {
				uint32_t texel[4];
				tex_sample_level(fetch, c(0), fadd(u0, cf(du[k])), fadd(v0, cf(dv[k])), slice, false, texel);
				for (uint32_t n = count; n < 4 && count; n++) texel[n] = texel[n % count];
				if (sel < 4) result[k] = texel[sel];
				else if (sel == 5) result[k] = c(integer_format ? 1 : FLOAT_ONE);
				else result[k] = c(0);
			}
			return;
		}

		uint32_t lod = cf(0);
		bool gradients = (fetch.inst >= TEX_SAMPLE_G && fetch.inst < TEX_SAMPLE_G_LZ) ||
			(fetch.inst >= TEX_SAMPLE_C_G && fetch.inst < TEX_SAMPLE_C_G_LZ);
		bool derivatives = fetch.quad && (fetch.inst == TEX_SAMPLE || fetch.inst == TEX_SAMPLE_LB ||
			fetch.inst == TEX_SAMPLE_C || fetch.inst == TEX_SAMPLE_C_LB || fetch.inst == TEX_GET_LOD);
		if (fetch.inst == TEX_SAMPLE_L) lod = fetch.coord[3];
		else if (gradients || derivatives) {
			const uint32_t (*g)[4] = gradients ? fetch.gradients : fetch.derivatives;
			uint32_t width = m->op(S::OpConvertUToF, t_float, {full_size(TD_WIDTH)});
			uint32_t height = m->op(S::OpConvertUToF, t_float, {full_size(TD_HEIGHT)});
			uint32_t length[2];
			for (int i = 0; i < 2; i++) {
				uint32_t gx = g[i][0], gy = g[i][1];
				if (fetch.normalized[0]) gx = fmul(gx, width);
				if (fetch.normalized[1]) gy = fmul(gy, height);
				// [V] sqrt of the double is the correctly rounded float sqrt
				uint32_t square = fadd(fmul(gx, gx), fmul(gy, gy));
				length[i] = to_float(m->ext(S::GLSL_Sqrt, t_double, {to_double(square)}));
			}
			uint32_t longest = float_max(length[0], length[1]);
			uint32_t positive = m->op(S::OpFOrdGreaterThan, t_bool, {longest, cf(0)});
			lod = select_type(t_float, positive, lod_log2(longest), cf(-1000.0f));
			if (fetch.inst == TEX_SAMPLE_LB || fetch.inst == TEX_SAMPLE_C_LB) lod = fadd(lod, fetch.coord[3]);
		}
		uint32_t computed_lod = lod;
		float min_lod = (fetch.sampler[1] & 0x3FF) / 64.0f;
		float max_lod = ((fetch.sampler[1] >> 10) & 0x3FF) / 64.0f;
		float lod_bias = ((int32_t)fetch.sampler[1] >> 20) / 64.0f;
		lod = float_max(float_min(fadd(lod, cf(lod_bias)), cf(max_lod)), cf(min_lod));

		uint32_t magnify = m->op(S::OpFOrdLessThanEqual, t_bool, {lod, cf(0)});
		uint32_t mip_filter = (fetch.sampler[0] >> 17) & 3;
		lod = float_min(float_max(lod, cf(0)), cf((float)(levels - 1)));
		uint32_t level = c(0);
		uint32_t fraction = cf(0);
		if (mip_filter == 1) level = float_to_uint(m->ext(S::GLSL_Floor, t_float, {fadd(lod, cf(0.5f))}));
		else if (mip_filter == 2) {
			level = float_to_uint(m->ext(S::GLSL_Floor, t_float, {lod}));
			fraction = fsub(lod, m->op(S::OpConvertUToF, t_float, {level}));
		}
		if (mag_filter > 1 || min_filter > 1) {
			warn(0x15000000, "texture filter other than point and bilinear, using bilinear");
		}

		auto sample_one = [&](uint32_t current, uint32_t *values) {
			uint32_t width = m->op(S::OpConvertUToF, t_float, {tex_level(fetch, current, 0)});
			uint32_t height = m->op(S::OpConvertUToF, t_float, {tex_level(fetch, current, 1)});
			uint32_t lu = fetch.normalized[0] ? fmul(coord[0], width) : coord[0];
			uint32_t lv = texture.dim == DIM_1D || texture.dim == DIM_1D_ARRAY ? cf(0) :
				fetch.normalized[1] ? fmul(coord[1], height) : coord[1];
			uint32_t u = fadd(lu, cf((float)fetch.offset[0]));
			uint32_t v = fadd(lv, cf((float)fetch.offset[1]));
			if (texture.dim != DIM_3D) {
				tex_sample_filter(fetch, current, u, v, slice, magnify, values);
				return;
			}
			uint32_t depth_u = tex_level(fetch, current, 2);
			uint32_t depth = m->op(S::OpBitcast, t_int, {depth_u});
			uint32_t z = fetch.normalized[2] ? fmul(fetch.coord[2], m->op(S::OpConvertUToF, t_float, {depth_u})) : fetch.coord[2];
			z = fadd(z, cf((float)fetch.offset[2]));
			uint32_t clamp_z = (fetch.sampler[0] >> 6) & 7;
			auto to_slice = [&](uint32_t zi) {
				return m->op(S::OpBitcast, t_uint, {m->ext(S::GLSL_SMax, t_int, {zi, m->const_int(0)})});
			};
			if (((fetch.sampler[0] >> 15) & 3) == 2) {
				uint32_t zf = fsub(z, cf(0.5f));
				uint32_t z0 = m->op(S::OpBitcast, t_int, {float_to_int(m->ext(S::GLSL_Floor, t_float, {zf}))});
				uint32_t slices[2][4];
				for (int k = 0; k < 2; k++) {
					uint32_t zi = tex_clamp(m->op(S::OpIAdd, t_int, {z0, m->const_int(k)}), depth, clamp_z, false);
					tex_sample_filter(fetch, current, u, v, to_slice(zi), magnify, slices[k]);
				}
				uint32_t weight = to_double(fsub(zf, m->op(S::OpConvertSToF, t_float, {z0})));
				tex_blend(fetch, slices[0], slices[1], weight, false, values);
			}
			else {
				uint32_t zi = tex_clamp(m->op(S::OpBitcast, t_int, {float_to_int(m->ext(S::GLSL_Floor, t_float, {z}))}), depth, clamp_z, false);
				tex_sample_filter(fetch, current, u, v, to_slice(zi), magnify, values);
			}
		};

		// The level may be outside of the view for a NaN LOD
		level = m->ext(S::GLSL_UMin, t_uint, {level, c(levels - 1)});
		if (fetch.inst == TEX_GET_LOD) {
			result[0] = as_uint(computed_lod);
			result[1] = mip_filter == 1 ? as_uint(m->op(S::OpConvertUToF, t_float, {level})) : mip_filter == 2 ? as_uint(lod) : c(0);
			result[2] = result[3] = c(0);
			return;
		}
		sample_one(level, raw);
		if (mip_filter == 2 && levels > 1) {
			uint32_t next = m->ext(S::GLSL_UMin, t_uint, {uadd(level, c(1)), c(levels - 1)});
			uint32_t second[4], blended[4];
			sample_one(next, second);
			tex_blend(fetch, raw, second, to_double(fraction),
				texture.dim == DIM_3D && ((fetch.sampler[0] >> 15) & 3) == 2, blended);
			uint32_t two = land(m->op(S::OpFOrdGreaterThan, t_bool, {fraction, cf(0)}), ult(uadd(level, c(1)), c(levels)));
			for (int k = 0; k < 4; k++) raw[k] = select(two, blended[k], raw[k]);
		}
	}

	// Components that are not in the format repeat the ones that are, then
	// DST_SEL of the resource: 0-3 = x-w, 4 = 0, 5 = 1
	uint32_t count = GPUTextureUnit::fetch_components(texture.element.format);
	for (uint32_t k = count; k < 4 && count; k++) raw[k] = raw[k % count];
	for (int k = 0; k < 4; k++) {
		uint32_t sel = texture.swizzle[k];
		if (sel < 4) result[k] = raw[sel];
		else if (sel == 5) result[k] = c(integer_format ? 1 : FLOAT_ONE);
		else result[k] = c(0);
	}
}
