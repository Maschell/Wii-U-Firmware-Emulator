#include "hardware/gputexture.h"
#include "hardware/gputiling.h"

#include "common/logger.h"
#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>

#include <cmath>
#include <cstring>
#include <thread>


static const uint32_t RESOURCE_BASE = 0x38000; // SQ_TEX_RESOURCE_WORD0_0, 7 dwords each
static const uint32_t SAMPLER_BASE = 0x3C000; // SQ_TEX_SAMPLER_WORD0_0, 3 dwords each

// TYPE of SQ_TEX_RESOURCE_WORD6 (bits 31-30)
static const uint32_t RESOURCE_TEXTURE = 2;
static const uint32_t RESOURCE_BUFFER = 3;

// DIM of SQ_TEX_RESOURCE_WORD0
static const uint32_t DIM_1D = 0;
static const uint32_t DIM_2D = 1;
static const uint32_t DIM_3D = 2;
static const uint32_t DIM_CUBEMAP = 3;
static const uint32_t DIM_1D_ARRAY = 4;
static const uint32_t DIM_2D_ARRAY = 5;
static const uint32_t DIM_2D_MSAA = 6;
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
static const uint32_t CLAMP_LAST_TEXEL = 2;
static const uint32_t CLAMP_MIRROR_ONCE_LAST_TEXEL = 3;
static const uint32_t CLAMP_HALF_BORDER = 4;
static const uint32_t CLAMP_MIRROR_ONCE_HALF_BORDER = 5;
static const uint32_t CLAMP_BORDER = 6;
static const uint32_t CLAMP_MIRROR_ONCE_BORDER = 7;

// BORDER_COLOR_TYPE of SQ_TEX_SAMPLER_WORD0 (bits 23-22) [RE gx2.rpl
// GX2InitSamplerBorderType]
static const uint32_t BORDER_TRANSPARENT_BLACK = 0;
static const uint32_t BORDER_BLACK = 1;
static const uint32_t BORDER_WHITE = 2;

// TD_PS_SAMPLER0_BORDER_RED, 4 floats (red, green, blue, alpha) per sampler;
// the vertex shader samplers at 0xA600, the geometry shader ones at 0xA800
// [RE gx2.rpl GX2SetPixelSamplerBorderColor, GX2SetVertexSamplerBorderColor,
// GX2SetGeometrySamplerBorderColor: SET_CONFIG_REG 0x900 / 0x980 / 0xA00 +
// sampler * 4]
static const uint32_t BORDER_COLOR_BASE = 0xA400;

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

// Unsigned or signed float with a 5 bit exponent (16, 11 and 10 bit floats).
// Every NaN gives 0xFFC00000 on the console, whatever its sign and payload;
// denormals are kept [V gx2t_vertex: FLOAT_16 and 10_11_11_FLOAT vertex data].
static uint32_t small_float_bits(uint32_t value, uint32_t mant_bits, bool has_sign) {
	uint32_t sign = has_sign ? (value >> (mant_bits + 5)) & 1 : 0;
	uint32_t exp = (value >> mant_bits) & 0x1F;
	uint32_t mant = value & ((1u << mant_bits) - 1);
	if (exp == 31 && mant) return 0xFFC00000;
	float f;
	if (exp == 0) f = std::ldexp((float)mant, -14 - (int)mant_bits);
	else if (exp == 31) f = INFINITY;
	else f = std::ldexp((float)(mant | (1u << mant_bits)), (int)exp - 15 - (int)mant_bits);
	return as_bits(sign ? -f : f);
}

// 32 bit float to a float with a 5 bit exponent, as the color block writes
// FLOAT_16 and the 11/10 bit floats of 10_11_11_FLOAT [V console, gx2t_surfaces
// and gx2t_output fmt_float_*]: rounded towards zero (0.6 -> 0x38CC), denormals
// kept, a finite value too big for the format gives the biggest finite value,
// infinity stays infinity, every NaN gives exponent 31 with only the highest
// mantissa bit set (and the sign set: 0xFE00 for FLOAT_16). Unsigned formats
// write 0 for every negative value.
static uint32_t float_to_small(uint32_t bits, uint32_t mant_bits, bool has_sign) {
	uint32_t sign = has_sign ? (bits >> 31) << (mant_bits + 5) : 0;
	uint32_t exp8 = (bits >> 23) & 0xFF;
	uint32_t mant = bits & 0x7FFFFF;
	uint32_t inf = 31 << mant_bits;
	if (exp8 == 0xFF && mant) return (has_sign ? 1 << (mant_bits + 5) : 0) | inf | (1 << (mant_bits - 1));
	if (!has_sign && (bits >> 31)) return 0;
	if (exp8 == 0xFF) return sign | inf;
	int32_t exp = (int32_t)exp8 - 127 + 15;
	if (exp >= 31) return sign | (inf - 1);
	if (exp <= 0) {
		if (exp < -(int32_t)mant_bits) return sign;
		return sign | ((mant | 0x800000) >> (23 - mant_bits + 1 - exp));
	}
	return sign | (exp << mant_bits) | (mant >> (23 - mant_bits));
}

static float srgb_to_linear(float c) {
	if (c <= 0.04045f) return c / 12.92f;
	return std::pow((c + 0.055f) / 1.055f, 2.4f);
}

static float linear_to_srgb(float c) {
	if (c <= 0.0031308f) return c * 12.92f;
	return 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

// Endian swap of the fetched bytes: 0 = none, 1 = 8in16, 2 = 8in32, 3 = 8in64
static void swap_bytes(uint8_t *data, uint32_t size, uint32_t endian) {
	uint32_t unit = endian == 1 ? 2 : endian == 2 ? 4 : endian == 3 ? 8 : 1;
	for (uint32_t i = 0; i + unit <= size; i += unit) {
		std::reverse(data + i, data + i + unit);
	}
}


struct FormatInfo {
	uint32_t format;
	uint8_t bits[4]; // per component, x first from the lowest bit
	// The format names list the components from the highest bit: x is the last
	// number. COLOR_1_5_5_5 (GX2 R5_G5_B5_A1) holds r in bits 4-0 and a in bit
	// 15 on the console [V gx2t_surfaces]; Mesa maps R10G10B10A2 to
	// 2_10_10_10 and Z24S8 to 8_24 the same way [R] mesa r600.
	bool is_float;
};

static const FormatInfo FORMATS[] = {
	{GPUTextureUnit::FMT_8, {8}, false},
	{GPUTextureUnit::FMT_4_4, {4, 4}, false},
	{GPUTextureUnit::FMT_3_3_2, {2, 3, 3}, false},
	{GPUTextureUnit::FMT_16, {16}, false},
	{GPUTextureUnit::FMT_16_FLOAT, {16}, true},
	{GPUTextureUnit::FMT_8_8, {8, 8}, false},
	{GPUTextureUnit::FMT_5_6_5, {5, 6, 5}, false},
	{GPUTextureUnit::FMT_6_5_5, {5, 5, 6}, false},
	{GPUTextureUnit::FMT_1_5_5_5, {5, 5, 5, 1}, false},
	{GPUTextureUnit::FMT_4_4_4_4, {4, 4, 4, 4}, false},
	{GPUTextureUnit::FMT_5_5_5_1, {1, 5, 5, 5}, false},
	{GPUTextureUnit::FMT_32, {32}, false},
	{GPUTextureUnit::FMT_32_FLOAT, {32}, true},
	{GPUTextureUnit::FMT_16_16, {16, 16}, false},
	{GPUTextureUnit::FMT_16_16_FLOAT, {16, 16}, true},
	{GPUTextureUnit::FMT_8_24, {24, 8}, false},
	{GPUTextureUnit::FMT_24_8, {8, 24}, false},
	{GPUTextureUnit::FMT_10_11_11, {11, 11, 10}, false},
	{GPUTextureUnit::FMT_11_11_10, {10, 11, 11}, false},
	// x and y 11 bit, z 10 bit floats from the lowest bit [V gx2t_vertex]
	{GPUTextureUnit::FMT_10_11_11_FLOAT, {11, 11, 10}, true},
	{GPUTextureUnit::FMT_11_11_10_FLOAT, {10, 11, 11}, true},
	{GPUTextureUnit::FMT_2_10_10_10, {10, 10, 10, 2}, false},
	{GPUTextureUnit::FMT_8_8_8_8, {8, 8, 8, 8}, false},
	{GPUTextureUnit::FMT_10_10_10_2, {2, 10, 10, 10}, false},
	{GPUTextureUnit::FMT_32_32, {32, 32}, false},
	{GPUTextureUnit::FMT_32_32_FLOAT, {32, 32}, true},
	{GPUTextureUnit::FMT_16_16_16_16, {16, 16, 16, 16}, false},
	{GPUTextureUnit::FMT_16_16_16_16_FLOAT, {16, 16, 16, 16}, true},
	{GPUTextureUnit::FMT_32_32_32_32, {32, 32, 32, 32}, false},
	{GPUTextureUnit::FMT_32_32_32_32_FLOAT, {32, 32, 32, 32}, true},
	{GPUTextureUnit::FMT_8_8_8, {8, 8, 8}, false},
	{GPUTextureUnit::FMT_16_16_16, {16, 16, 16}, false},
	{GPUTextureUnit::FMT_16_16_16_FLOAT, {16, 16, 16}, true},
	{GPUTextureUnit::FMT_32_32_32, {32, 32, 32}, false},
	{GPUTextureUnit::FMT_32_32_32_FLOAT, {32, 32, 32}, true}
};

static const FormatInfo *find_format(uint32_t format) {
	for (const FormatInfo &info : FORMATS) {
		if (info.format == format) return &info;
	}
	return nullptr;
}


GPUTextureUnit::GPUTextureUnit(PhysicalMemory *physmem, const GPUTiling *tiling) {
	this->physmem = physmem;
	this->tiling = tiling;
}

void GPUTextureUnit::reset() {
	warned.clear();
}

void GPUTextureUnit::warn_once(uint32_t key, const char *message) {
	std::lock_guard<std::mutex> lock(warn_mutex);
	if (std::find(warned.begin(), warned.end(), key) == warned.end()) {
		warned.push_back(key);
		Logger::warning("GPU texture unit: %s (logged once)", message);
	}
}

bool GPUTextureUnit::is_compressed(uint32_t format) {
	return format >= FMT_BC1 && format <= FMT_BC5;
}

uint32_t GPUTextureUnit::format_bits(uint32_t format) {
	if (format == FMT_BC1 || format == FMT_BC4) return 64;
	if (format == FMT_X24_8_32_FLOAT) return 64;
	if (is_compressed(format)) return 128;
	const FormatInfo *info = find_format(format);
	if (!info) return 0;
	uint32_t bits = 0;
	for (int i = 0; i < 4; i++) bits += info->bits[i];
	return bits;
}

uint32_t GPUTextureUnit::fetch_components(uint32_t format) {
	switch (format) {
		case GPUTextureUnit::FMT_BC1:
		case GPUTextureUnit::FMT_BC2:
		case GPUTextureUnit::FMT_BC3: return 4;
		case GPUTextureUnit::FMT_BC4: return 1;
		case GPUTextureUnit::FMT_BC5: return 2;
		case GPUTextureUnit::FMT_X24_8_32_FLOAT: return 1;
	}
	const FormatInfo *info = find_format(format);
	if (!info) return 0;
	uint32_t count = 0;
	while (count < 4 && info->bits[count]) count++;
	return count;
}

bool GPUTextureUnit::format_components(uint32_t format, uint32_t *bits, bool *is_float) {
	const FormatInfo *info = find_format(format);
	if (!info) return false;
	for (int i = 0; i < 4; i++) bits[i] = info->bits[i];
	*is_float = info->is_float;
	return true;
}

bool GPUTextureUnit::decode(const Element &element, const uint8_t *data, uint32_t *result) {
	if (element.format == FMT_X24_8_32_FLOAT) {
		// 64 bit depth/stencil element: a 32 bit float in the first word, an
		// 8 bit value in the low bits of the second. The texture unit returns
		// one component: the 8 bit value with NUM_FORMAT INT (GX2
		// UINT_G8_X24), else the float (FLOAT_X8_X24) [V console gx2t_texture]
		uint32_t word0 = data[0] | (data[1] << 8) | (data[2] << 16) | ((uint32_t)data[3] << 24);
		result[0] = element.num_format == NUM_INT ? data[4] : word0;
		result[1] = result[2] = 0;
		result[3] = element.num_format == NUM_INT ? 1 : FLOAT_ONE;
		return true;
	}

	const FormatInfo *info = find_format(element.format);
	if (!info) return false;

	// Components that are not in the format read as 0, alpha as 1 [R]
	result[0] = result[1] = result[2] = 0;
	result[3] = element.num_format == NUM_INT ? 1 : FLOAT_ONE;

	uint32_t pos = 0;
	for (int c = 0; c < 4; c++) {
		uint32_t bits = info->bits[c];
		if (!bits) break;

		uint64_t raw = 0;
		uint32_t first = pos / 8, last = (pos + bits - 1) / 8;
		for (uint32_t b = first; b <= last; b++) {
			raw |= (uint64_t)data[b] << ((b - first) * 8);
		}
		raw >>= pos & 7;
		uint32_t value = bits == 32 ? (uint32_t)raw : (uint32_t)(raw & ((1ull << bits) - 1));
		pos += bits;

		if (info->is_float) {
			if (bits == 16) result[c] = small_float_bits(value, 10, true);
			else if (bits == 11 || bits == 10) result[c] = small_float_bits(value, bits - 5, false);
			else result[c] = value;
			continue;
		}

		bool sign = element.format_signed[c];
		int32_t svalue = (int32_t)value;
		if (sign && bits < 32 && (value >> (bits - 1))) {
			svalue = (int32_t)(value | ~((1u << bits) - 1));
		}

		if (element.num_format == NUM_INT) {
			result[c] = sign ? (uint32_t)svalue : value;
		}
		else if (element.num_format == NUM_SCALED) {
			result[c] = as_bits(sign ? (float)svalue : (float)value);
		}
		else {
			float f;
			if (sign) f = std::max((float)svalue / (float)((1ull << (bits - 1)) - 1), -1.0f);
			else f = (float)((double)value / (double)((1ull << bits) - 1));
			if (element.srgb && c < 3) f = srgb_to_linear(f);
			result[c] = as_bits(f);
		}
	}
	return true;
}

bool GPUTextureUnit::encode(const Element &element, const uint32_t *values, uint8_t *data, bool blended) {
	const FormatInfo *info = find_format(element.format);
	if (!info) return false;
	if (info->is_float && info->bits[0] == 10) return false; // 11_11_10_FLOAT: not measured

	uint32_t total = format_bits(element.format);
	memset(data, 0, total / 8);

	uint32_t pos = 0;
	for (int c = 0; c < 4; c++) {
		uint32_t bits = info->bits[c];
		if (!bits) break;

		uint64_t mask = bits == 32 ? 0xFFFFFFFFull : (1ull << bits) - 1;
		bool sign = element.format_signed[c];
		uint32_t value;
		if (info->is_float) {
			if (bits == 32) value = values[c];
			else if (bits == 16) value = float_to_small(values[c], 10, true);
			else value = float_to_small(values[c], bits - 5, false);
		}
		else if (element.num_format == NUM_INT) {
			// Saturated to the range of the component, signed or not [V
			// console, gx2t_output fmt_uint_*, fmt_sint_*]
			if (sign) {
				int32_t low = bits == 32 ? INT32_MIN : -(1 << (bits - 1));
				int32_t high = bits == 32 ? INT32_MAX : (1 << (bits - 1)) - 1;
				value = (uint32_t)std::max(low, std::min((int32_t)values[c], high));
			}
			else {
				value = (uint32_t)std::min<uint64_t>(values[c], mask);
			}
		}
		else if (element.num_format == NUM_SCALED) {
			float f = as_float(values[c]);
			value = sign ? (uint32_t)(int32_t)f : (uint32_t)std::max(f, 0.0f);
		}
		else {
			// NaN gives 0, the value is clamped and rounded half away from
			// zero. Components of up to 10 bits first lose the fraction bits
			// below 2^-12 (towards zero), wider ones are scaled in 32 bit
			// float [V console, gx2t_output fmt_unorm_*, fmt_snorm_*: every
			// value of 4 to 16 bit components]. A blended value loses the
			// bits below 2^-16 instead [V console, gx2t_output blend_*: 224
			// of 92480 RGBA8 values differ by one; TODO: exact model]
			float f = as_float(values[c]);
			if (std::isnan(f)) f = 0;
			float scale = sign ? (float)((1ull << (bits - 1)) - 1) : (float)mask;
			f = sign ? std::max(-1.0f, std::min(f, 1.0f)) : std::max(0.0f, std::min(f, 1.0f));
			float x;
			if (element.srgb && c < 3) {
				// TODO: 35 of about 600 values in gx2t_output are one code
				// higher on the console than the exact curve gives
				x = linear_to_srgb(f) * scale;
			}
			else if (bits <= 10) {
				float unit = blended ? 65536.0f : 4096.0f;
				x = std::trunc(f * unit) / unit * scale;
			}
			else {
				x = f * scale;
			}
			double rounded = std::floor(std::fabs((double)x) + 0.5);
			value = (uint32_t)(int32_t)(x < 0 ? -rounded : rounded);
		}

		uint64_t field = ((uint64_t)value & mask) << (pos & 7);
		uint32_t first = pos / 8, last = (pos + bits - 1) / 8;
		for (uint32_t b = first; b <= last; b++) {
			data[b] |= (uint8_t)(field >> ((b - first) * 8));
		}
		pos += bits;
	}
	return true;
}

bool GPUTextureUnit::vertex_element(const uint32_t *regs, const VertexFetch &fetch, VertexElement *e) {
	const uint32_t *res = &regs[(RESOURCE_BASE + fetch.buffer * 0x1C) / 4];
	if ((res[6] >> 30) != RESOURCE_BUFFER) return false;

	e->base = res[0];
	e->size = res[1] + 1;
	e->stride = (res[2] >> 8) & 0x7FF;

	Element &element = e->element;
	if (fetch.use_const_fields) {
		element.format = (res[2] >> 20) & 0x3F;
		element.num_format = (res[2] >> 26) & 3;
		bool sign = (res[2] >> 28) & 1;
		for (int i = 0; i < 4; i++) element.format_signed[i] = sign;
		e->endian = res[2] >> 30;
	}
	else {
		element.format = fetch.format;
		element.num_format = fetch.num_format;
		for (int i = 0; i < 4; i++) element.format_signed[i] = fetch.format_signed;
		e->endian = fetch.endian;
	}
	element.srgb = false;

	bool is_float;
	e->bytes = format_bits(element.format) / 8;
	if (!e->bytes || !format_components(element.format, e->bits, &is_float)) return false;

	// Measured on the console with gx2t_vertex [V]:
	// - Components narrower than 8 bits (4_4, the 2 bit field of
	//   10_10_10_2) are unsigned also with FORMAT_COMP signed.
	// - 32 bit integer components are not converted: NORM and SCALED give
	//   the raw bits as INT does (SEL_1 still follows NUM_FORMAT).
	for (int c = 0; c < 4; c++) {
		if (e->bits[c] && e->bits[c] < 8) element.format_signed[c] = false;
	}
	e->raw32 = !is_float && e->bits[0] == 32 && element.num_format != NUM_INT;
	if (e->raw32) element.num_format = NUM_INT;
	e->align = e->bytes >= 4 ? 4 : e->bytes >= 2 ? 2 : 1;
	return true;
}

// The element address is aligned down to the element size, at most 4
// bytes (an 8_8 element at offset 7 reads bytes 6 and 7, a 32 bit
// element at 7 bytes 4-7), and the endian swap works on aligned memory
// words, not inside the element (8_8 with 8IN32 at offset 2 reads bytes
// 1 and 0) [V gx2t_vertex]. Elements of 8 bytes and more at unaligned
// offsets are not measured.
bool GPUTextureUnit::vertex_offset(const VertexElement &e, uint32_t index, uint32_t offset, uint32_t *result) {
	*result = (index * e.stride + offset) & ~(e.align - 1);
	return *result + e.bytes <= e.size;
}

void GPUTextureUnit::read_vertex(PhysicalMemory *physmem, const VertexElement &e, uint32_t offset, uint8_t *data) {
	uint32_t unit = e.endian == 1 ? 2 : e.endian == 2 ? 4 : e.endian == 3 ? 8 : 1;
	uint32_t address = e.base + offset;
	uint32_t first = address & ~(unit - 1);
	uint32_t length = ((address + e.bytes + unit - 1) & ~(unit - 1)) - first;
	uint8_t words[32];
	physmem->read(first, words, length);
	swap_bytes(words, length, e.endian);
	memcpy(data, words + (address - first), e.bytes);
}

bool GPUTextureUnit::decode_vertex(const VertexElement &e, const uint8_t *data, uint32_t *result) {
	if (!decode(e.element, data, result)) return false;
	if (e.raw32) {
		// Components that are not in the format keep the NORM default
		for (int c = 0; c < 4; c++) {
			if (!e.bits[c]) result[c] = c == 3 ? FLOAT_ONE : 0;
		}
	}
	return true;
}

bool GPUTextureUnit::fetch_vertex(const uint32_t *regs, const VertexFetch &fetch, uint32_t *result) {
	VertexElement e;
	if (!vertex_element(regs, fetch, &e)) {
		const uint32_t *res = &regs[(RESOURCE_BASE + fetch.buffer * 0x1C) / 4];
		if ((res[6] >> 30) == RESOURCE_BUFFER) {
			uint32_t format = fetch.use_const_fields ? (res[2] >> 20) & 0x3F : fetch.format;
			warn_once(0x02000000 | format, StringUtils::format("vertex format 0x%X not implemented", format).c_str());
			return false;
		}
		std::string buffers;
		for (uint32_t i = 0; i < 0x200; i++) {
			if ((regs[(RESOURCE_BASE + i * 0x1C) / 4 + 6] >> 30) == RESOURCE_BUFFER) {
				buffers += StringUtils::format(" %i", i);
			}
		}
		warn_once(0x01000000 | fetch.buffer, StringUtils::format(
			"vertex fetch from resource %i, which is not a buffer (word6 0x%08X), buffers:%s",
			fetch.buffer, res[6], buffers
		).c_str());
		return false;
	}

	uint32_t offset;
	if (!vertex_offset(e, fetch.index, fetch.offset, &offset)) {
		// Out of bounds fetches return 0 [R]
		result[0] = result[1] = result[2] = result[3] = 0;
		return true;
	}
	uint8_t data[16];
	read_vertex(physmem, e, offset, data);
	return decode_vertex(e, data, result);
}

bool GPUTextureUnit::read_texture(const uint32_t *regs, uint32_t index, Texture *texture) {
	const uint32_t *res = &regs[(RESOURCE_BASE + index * 0x1C) / 4];
	if ((res[6] >> 30) != RESOURCE_TEXTURE) {
		warn_once(0x03000000 | index, StringUtils::format(
			"texture fetch from resource %i, which is not a texture (word6 0x%08X)", index, res[6]
		).c_str());
		return false;
	}
	bool valid = parse_resource(res, texture);
	if (!valid) {
		warn_once(0x06000000 | texture->element.format, StringUtils::format(
			"texture format 0x%X not implemented", texture->element.format
		).c_str());
		return false;
	}
	return true;
}

bool GPUTextureUnit::parse_resource(const uint32_t *res, Texture *texture) {
	texture->dim = res[0] & 7;
	texture->tile_mode = (res[0] >> 3) & 0xF;
	texture->tile_thick = (res[0] >> 7) & 1;
	texture->pitch = (((res[0] >> 8) & 0x7FF) + 1) * 8;
	texture->width = (res[0] >> 19) + 1;
	texture->height = (res[1] & 0x1FFF) + 1;
	texture->depth = ((res[1] >> 13) & 0x1FFF) + 1;
	texture->base = res[2] << 8;
	texture->mip_base = res[3] << 8;
	texture->slice_height = 0;
	texture->endian = (res[4] >> 12) & 3;
	for (int c = 0; c < 4; c++) {
		texture->element.format_signed[c] = ((res[4] >> (c * 2)) & 3) == 1;
		texture->swizzle[c] = (res[4] >> (16 + c * 3)) & 7;
	}
	texture->element.format = res[1] >> 26;
	texture->element.num_format = (res[4] >> 8) & 3;
	texture->element.srgb = (res[4] >> 11) & 1;
	// The 2 bit component of 10_10_10_2 and 2_10_10_10 is unsigned in the
	// signed formats: SNORM gives 1/3 for the code 1 and 1 for the code 3,
	// SINT 2 and 3 [V gx2t_texture fmt_snorm/sint_r10_g10_b10_a2].
	uint32_t comp_bits[4];
	bool comp_float;
	if (format_components(texture->element.format, comp_bits, &comp_float)) {
		for (int c = 0; c < 4; c++) {
			if (comp_bits[c] == 2) texture->element.format_signed[c] = false;
		}
	}
	texture->base_level = res[4] >> 28;
	texture->last_level = res[5] & 0xF;
	texture->base_array = (res[5] >> 4) & 0x1FFF;
	// DIM 6 (2D_MSAA) and 7 (2D_ARRAY_MSAA): LAST_LEVEL is log2 of the
	// samples, the texture has one level [R] R6xx register reference, r600
	// gallium driver; GX2 sets it for GX2_SURFACE_DIM_TEXTURE_2D_MSAA (word5 1
	// for 2 samples) [V console, gx2t_msaa tex_*]. TEX_LD reads the sample of coordinate w.
	texture->samples = 1;
	if (texture->dim == DIM_2D_MSAA || texture->dim == DIM_2D_ARRAY_MSAA) {
		texture->samples = 1 << std::min(texture->last_level, 3u);
		texture->last_level = texture->base_level;
	}
	return (res[6] >> 30) == RESOURCE_TEXTURE && format_bits(texture->element.format) != 0;
}

bool GPUTextureUnit::filters_codes(const Element &element) {
	uint32_t bits[4];
	bool is_float = true;
	return element.num_format == NUM_NORM && !element.srgb && format_components(element.format, bits, &is_float) && !is_float;
}

// The levels of the view of a texture and their place in the data of
// read_texels, total: its size in dwords
std::vector<GPUTextureUnit::Texture> GPUTextureUnit::texel_levels(const Texture &texture, std::vector<TexelLevel> *levels,
	uint64_t *total)
{
	bool array = texture.dim == DIM_1D_ARRAY || texture.dim == DIM_2D_ARRAY || texture.dim == DIM_2D_ARRAY_MSAA;
	uint32_t count = texture.last_level >= texture.base_level ? texture.last_level - texture.base_level + 1 : 1;
	uint32_t stride = filters_codes(texture.element) ? 8 : 4;
	std::vector<Texture> current(count);
	*total = 0;
	for (uint32_t i = 0; i < count; i++) {
		select_level(texture, texture.base_level + i, &current[i]);
		TexelLevel level;
		level.width = current[i].width;
		level.height = current[i].height;
		level.slices = texture.dim == DIM_3D ? current[i].depth : array ? texture.depth :
			texture.dim == DIM_CUBEMAP ? std::max(texture.depth, 6u) : 1; // [V] the faces of a cube
		level.offset = (uint32_t)*total;
		levels->push_back(level);
		*total += (uint64_t)level.slices * level.height * level.width * texture.samples * stride;
	}
	return current;
}

bool GPUTextureUnit::texel_addresses(const uint32_t *regs, uint32_t resource, std::vector<uint32_t> *addresses,
	std::vector<TexelLevel> *levels)
{
	Texture texture;
	if (!read_texture(regs, resource, &texture) || is_compressed(texture.element.format)) return false;
	uint64_t total;
	std::vector<Texture> current = texel_levels(texture, levels, &total);
	addresses->clear();
	addresses->reserve(total / (filters_codes(texture.element) ? 8 : 4));
	uint32_t first = texture.dim == DIM_3D ? 0 : texture.base_array;
	for (size_t i = 0; i < current.size(); i++) {
		GPUTiling::Surface surface = texel_surface(current[i]);
		const TexelLevel &level = (*levels)[i];
		for (uint32_t s = 0; s < level.slices; s++) {
			for (uint32_t y = 0; y < level.height; y++) {
				for (uint32_t x = 0; x < level.width; x++) {
					for (uint32_t sample = 0; sample < texture.samples; sample++) {
						addresses->push_back(tiling->address(surface, x, y, first + s, sample));
					}
				}
			}
		}
	}
	return true;
}

bool GPUTextureUnit::read_texels(const uint32_t *regs, uint32_t resource, std::vector<uint32_t> *data,
	std::vector<TexelLevel> *levels, uint32_t *range)
{
	Texture texture;
	if (!read_texture(regs, resource, &texture)) return false;
	if (range) {
		range[0] = 0xFFFFFFFF;
		range[1] = 0;
	}
	bool codes = filters_codes(texture.element);
	uint32_t stride = codes ? 8 : 4;
	uint64_t total;
	std::vector<Texture> current = texel_levels(texture, levels, &total);
	uint32_t count = current.size();
	data->assign(total, 0);

	// Rows of all levels and slices, decoded by several threads: they only
	// read memory
	struct Row {
		uint32_t level, slice, y;
	};
	std::vector<Row> all_rows;
	for (uint32_t i = 0; i < count; i++) {
		for (uint32_t s = 0; s < (*levels)[i].slices; s++) {
			for (uint32_t y = 0; y < (*levels)[i].height; y++) all_rows.push_back(Row{i, s, y});
		}
	}
	uint32_t first = texture.dim == DIM_3D ? 0 : texture.base_array;
	auto decode_rows = [&](size_t begin, size_t end, uint32_t *row_range) {
		for (size_t r = begin; r < end; r++) {
			const Row &row = all_rows[r];
			const TexelLevel &level = (*levels)[row.level];
			Texture integer = current[row.level];
			integer.element.num_format = NUM_INT;
			uint32_t *out = &(*data)[level.offset + (size_t)(row.slice * level.height + row.y) * level.width * texture.samples * stride];
			for (uint32_t x = 0; x < level.width; x++) {
				for (uint32_t sample = 0; sample < texture.samples; sample++) {
					read_texel_raw(current[row.level], x, row.y, first + row.slice, out, sample, row_range);
					if (codes) read_texel_raw(integer, x, row.y, first + row.slice, out + 4, sample);
					out += stride;
				}
			}
		}
	};
	uint32_t thread_count = std::min<uint64_t>(std::max(1u, std::thread::hardware_concurrency()), total / 65536 + 1);
	std::vector<uint32_t> ranges(thread_count * 2);
	for (uint32_t t = 0; t < thread_count; t++) {
		ranges[t * 2] = 0xFFFFFFFF;
		ranges[t * 2 + 1] = 0;
	}
	std::vector<std::thread> threads;
	for (uint32_t t = 1; t < thread_count; t++) {
		threads.emplace_back(decode_rows, all_rows.size() * t / thread_count, all_rows.size() * (t + 1) / thread_count, &ranges[t * 2]);
	}
	decode_rows(0, all_rows.size() / thread_count, &ranges[0]);
	for (std::thread &thread : threads) thread.join();
	if (range) {
		for (uint32_t t = 0; t < thread_count; t++) {
			range[0] = std::min(range[0], ranges[t * 2]);
			range[1] = std::max(range[1], ranges[t * 2 + 1]);
		}
	}
	return true;
}

// Block compressed surfaces are addressed in blocks [V: AddrLib elements,
// pitch in texels / 4]
GPUTiling::Surface GPUTextureUnit::texel_surface(const Texture &texture) {
	bool compressed = is_compressed(texture.element.format);
	GPUTiling::Surface surface;
	surface.base = texture.base;
	surface.pitch = compressed ? std::max(texture.pitch / 4, 1u) : texture.pitch;
	surface.height = texture.slice_height ? texture.slice_height : compressed ? (texture.height + 3) / 4 : texture.height;
	surface.bpp = format_bits(texture.element.format);
	surface.tile_mode = texture.tile_mode;
	surface.tile_type = texture.tile_thick ? GPUTiling::TILE_NON_DISPLAYABLE : GPUTiling::TILE_DISPLAYABLE;
	surface.samples = texture.samples;
	return surface;
}

// The texture unit returns sRGB decoded values with the precision of a
// bfloat16 (the upper 16 bits of the float, rounded to nearest): this fits
// every texel of gx2t_texture fmt_*_srgb, the exact float does not [V].
bool GPUTextureUnit::decode_texel(const Element &element, const uint8_t *data, uint32_t *result) {
	if (!decode(element, data, result)) return false;
	if (element.srgb) {
		for (int c = 0; c < 3; c++) result[c] = (result[c] + 0x8000) & 0xFFFF0000;
	}
	return true;
}

void GPUTextureUnit::read_texel_raw(const Texture &texture, uint32_t x, uint32_t y, uint32_t slice, uint32_t *result, uint32_t sample,
	uint32_t *range)
{
	uint32_t bpp = format_bits(texture.element.format);
	bool compressed = is_compressed(texture.element.format);

	GPUTiling::Surface surface = texel_surface(texture);
	uint32_t addr = compressed ? tiling->address(surface, x / 4, y / 4, slice) : tiling->address(surface, x, y, slice, sample);

	if (range) {
		range[0] = std::min(range[0], addr);
		range[1] = std::max(range[1], addr + bpp / 8);
	}
	uint8_t data[16];
	physmem->read(addr, data, bpp / 8);
	swap_bytes(data, bpp / 8, texture.endian);
	if (compressed) {
		decode_block(texture.element.format, data, x & 3, y & 3, result, texture.element.format_signed[0]);
		if (texture.element.srgb) {
			for (int c = 0; c < 3; c++) result[c] = (as_bits(srgb_to_linear(as_float(result[c]))) + 0x8000) & 0xFFFF0000;
		}
	}
	else if (!decode_texel(texture.element, data, result)) {
		result[0] = result[1] = result[2] = result[3] = 0;
	}
}

// BC1-BC5 (DXT1-5, ATI1/2) [R: the public S3TC / RGTC specifications].
// Only unsigned normalized blocks. The arithmetic of the interpolated values
// is the console's, it fits every texel of gx2t_texture fmt_bc* [V]:
// - BC1-BC3 color: the endpoints are expanded to 8 bits (bit replication),
//   the 1/3 and 2/3 values weigh them 21/32 and 11/32, the 1/2 value 16/32,
//   the result is truncated to 8 bits.
// - BC3 alpha: the weights of BC4, truncated to 8 bits.
// - BC4/BC5: the weights of a0 in 1/32 by code (8 value mode 27, 23, 18, 14,
//   9, 5; 6 value mode 26, 19, 13, 6), the result is rounded up to 1/8 of a
//   code.
static void bc1_color(const uint8_t *block, uint32_t index, bool bc1, float *rgba) {
	uint32_t c0 = block[0] | (block[1] << 8), c1 = block[2] | (block[3] << 8);
	uint32_t bits = block[4] | (block[5] << 8) | (block[6] << 16) | ((uint32_t)block[7] << 24);
	uint32_t code = (bits >> (index * 2)) & 3;
	uint32_t p[4][3];
	uint32_t cs[2] = {c0, c1};
	for (int i = 0; i < 2; i++) {
		uint32_t r = (cs[i] >> 11) & 31, g = (cs[i] >> 5) & 63, b = cs[i] & 31;
		p[i][0] = (r << 3) | (r >> 2);
		p[i][1] = (g << 2) | (g >> 4);
		p[i][2] = (b << 3) | (b >> 2);
	}
	rgba[3] = 1;
	if (c0 > c1 || !bc1) {
		for (int c = 0; c < 3; c++) {
			p[2][c] = (21 * p[0][c] + 11 * p[1][c]) / 32;
			p[3][c] = (11 * p[0][c] + 21 * p[1][c]) / 32;
		}
	}
	else {
		for (int c = 0; c < 3; c++) {
			p[2][c] = (p[0][c] + p[1][c]) / 2;
			p[3][c] = 0;
		}
		if (code == 3) rgba[3] = 0;
	}
	for (int c = 0; c < 3; c++) rgba[c] = p[code][c] / 255.0f;
}

// Value of a BC3 alpha / BC4 / BC5 block in 1/8 of a code. Signed blocks
// (SNORM BC4/BC5): the endpoints are signed bytes, -128 counts as -127, the
// mode compares the signed values, the codes 6 and 7 of the 6 value mode are
// -1 and 1 [V console gx2t_texture fmt_snorm_bc4/bc5, bc_snorm_*].
static int32_t bc4_value(const uint8_t *block, uint32_t index, bool truncate, bool snorm) {
	static const int32_t weight8[8] = {32, 0, 27, 23, 18, 14, 9, 5};
	static const int32_t weight6[6] = {32, 0, 26, 19, 13, 6};
	int32_t a0 = block[0], a1 = block[1], max = 255;
	if (snorm) {
		a0 = std::max((int32_t)(int8_t)block[0], -127);
		a1 = std::max((int32_t)(int8_t)block[1], -127);
		max = 127;
	}
	uint64_t bits = 0;
	for (int i = 0; i < 6; i++) bits |= (uint64_t)block[2 + i] << (i * 8);
	uint32_t code = (bits >> (index * 3)) & 7;
	int32_t w;
	if (a0 > a1) w = weight8[code];
	else if (code == 6) return snorm ? -max * 8 : 0;
	else if (code == 7) return max * 8;
	else w = weight6[code];
	int32_t sum = w * a0 + (32 - w) * a1;
	if (truncate) return sum / 32 * 8;
	return (sum + 3) >> 2; // rounded up (arithmetic shift)
}

void GPUTextureUnit::decode_block(uint32_t format, const uint8_t *data, uint32_t x, uint32_t y, uint32_t *result,
	bool snorm)
{
	float max = snorm ? 8 * 127.0f : 8 * 255.0f;
	uint32_t index = y * 4 + x;
	float rgba[4] = {0, 0, 0, 1};
	switch (format) {
		case FMT_BC1:
			bc1_color(data, index, true, rgba);
			break;
		case FMT_BC2:
			bc1_color(data + 8, index, false, rgba);
			rgba[3] = ((data[index / 2] >> ((index & 1) * 4)) & 15) / 15.0f;
			break;
		case FMT_BC3:
			bc1_color(data + 8, index, false, rgba);
			rgba[3] = bc4_value(data, index, true, false) / (8 * 255.0f);
			break;
		case FMT_BC4:
			rgba[0] = bc4_value(data, index, false, snorm) / max;
			break;
		case FMT_BC5:
			rgba[0] = bc4_value(data, index, false, snorm) / max;
			rgba[1] = bc4_value(data + 8, index, false, snorm) / max;
			break;
	}
	for (int c = 0; c < 4; c++) result[c] = as_bits(rgba[c]);
}

void GPUTextureUnit::read_texel(const Texture &texture, int32_t x, int32_t y, uint32_t slice, float *result) {
	uint32_t raw[4];
	read_texel_raw(texture, x, y, slice, raw);
	for (int c = 0; c < 4; c++) {
		result[c] = texture.element.num_format == NUM_INT ? (float)raw[c] : as_float(raw[c]);
	}
}

// The texel coordinate of one axis before the filter: the half border modes
// keep it between the outer edges of the texture (the mirror once mode between
// the edges of the texture and its mirror image), so that bilinear filtering
// takes at most half of the border color. With point filtering the half border
// modes clamp to the last texel. The mirror once modes mirror the texel index
// at 0 (texel -1 is texel 0). This fits every pixel of clamp_*_point/bilin and
// border_* of the console run [V gx2t_texture].
static float prepare_coord(float coord, int32_t size, uint32_t mode, bool bilinear) {
	if (bilinear && mode == CLAMP_HALF_BORDER) {
		coord = std::min(std::max(coord, 0.0f), (float)size);
	}
	if (bilinear && mode == CLAMP_MIRROR_ONCE_HALF_BORDER) {
		coord = std::min(std::max(coord, -(float)size), (float)size);
	}
	return coord;
}

// Texel index of one axis, -1 for the border color
// Depth compare of SAMPLE_C*: the reference (w of the coordinate) against the
// texel, 1 if it passes. DEPTH_COMPARE_FUNCTION (word0 28-26) [RE gx2.rpl
// GX2InitSamplerDepthCompare]: never, less, equal, lequal, greater, not equal,
// gequal, always; "less" passes for a reference below the texel [V console
// gx2t_texture shadow_*].
static float depth_compare(uint32_t func, float ref, float texel) {
	bool pass;
	switch (func) {
		case 1: pass = ref < texel; break;
		case 2: pass = ref == texel; break;
		case 3: pass = ref <= texel; break;
		case 4: pass = ref > texel; break;
		case 5: pass = ref != texel; break;
		case 6: pass = ref >= texel; break;
		case 7: pass = true; break;
		default: pass = false; break;
	}
	return pass ? 1.0f : 0.0f;
}

// The reference of a depth compare in the precision of the texture: for a
// normalized texture the nearest code. R24_X8 texels equal to the reference
// compare equal on the console [V gx2t_texture shadow_r24_less].
static float depth_reference(const GPUTextureUnit::Element &element, float ref) {
	uint32_t bits[4];
	bool is_float = true;
	if (element.num_format != GPUTextureUnit::NUM_NORM || element.format_signed[0] ||
		!GPUTextureUnit::format_components(element.format, bits, &is_float) || is_float || !bits[0]) {
		return ref;
	}
	double max = (double)((1ull << bits[0]) - 1);
	return (float)(std::floor(std::min(std::max((double)ref, 0.0), 1.0) * max + 0.5) / max);
}

static int32_t apply_clamp(int32_t coord, int32_t size, uint32_t mode, bool bilinear) {
	if (mode == CLAMP_WRAP) {
		coord %= size;
		if (coord < 0) coord += size;
		return coord;
	}
	if (mode == CLAMP_MIRROR) {
		int32_t period = size * 2;
		coord %= period;
		if (coord < 0) coord += period;
		return coord < size ? coord : period - 1 - coord;
	}
	if (mode == CLAMP_MIRROR_ONCE_LAST_TEXEL || mode == CLAMP_MIRROR_ONCE_HALF_BORDER || mode == CLAMP_MIRROR_ONCE_BORDER) {
		if (coord < 0) coord = -1 - coord;
	}
	bool border = mode == CLAMP_BORDER || mode == CLAMP_MIRROR_ONCE_BORDER ||
		(bilinear && (mode == CLAMP_HALF_BORDER || mode == CLAMP_MIRROR_ONCE_HALF_BORDER));
	if (border) return coord < 0 || coord >= size ? -1 : coord;
	return std::max(0, std::min(coord, size - 1));
}

// The border color of a sampler as floats
static void border_color(const uint32_t *regs, uint32_t sampler, uint32_t type, float *color) {
	if (type == BORDER_TRANSPARENT_BLACK || type == BORDER_BLACK) {
		color[0] = color[1] = color[2] = 0;
		color[3] = type == BORDER_BLACK ? 1.0f : 0.0f;
		return;
	}
	if (type == BORDER_WHITE) {
		color[0] = color[1] = color[2] = color[3] = 1;
		return;
	}
	// Samplers 0-17: pixel shader, 18-35: vertex shader, 36-53: geometry shader
	uint32_t stage = sampler / 18;
	const uint32_t *reg = &regs[(BORDER_COLOR_BASE + stage * 0x200 + (sampler % 18) * 16) / 4];
	for (int c = 0; c < 4; c++) color[c] = as_float(reg[c]);
}

// The border color goes through the precision of the format: an RGBA8
// texture with the color (0.25, 0.5, 0.75, 0.125) gives 64, 128, 191 and
// 32 / 255 [V gx2t_texture border_variable], so unsigned normalized
// components get the nearest code.
void GPUTextureUnit::sampler_border(const uint32_t *regs, uint32_t sampler, const Element &element, uint32_t *values,
	uint32_t *codes)
{
	uint32_t word0 = regs[(SAMPLER_BASE + sampler * 12) / 4];
	float border[4];
	border_color(regs, sampler, (word0 >> 22) & 3, border);
	uint32_t comp_bits[4];
	bool comp_float = true;
	bool known = format_components(element.format, comp_bits, &comp_float) && !comp_float;
	for (int c = 0; c < 4; c++) {
		codes[c] = 0;
		if (known && comp_bits[c] && !element.format_signed[c]) {
			double max = (double)((1ull << comp_bits[c]) - 1);
			codes[c] = (uint32_t)std::floor(std::min(std::max((double)border[c], 0.0), 1.0) * max + 0.5);
			if (element.num_format == NUM_NORM) border[c] = (float)(codes[c] / max);
		}
		values[c] = as_bits(border[c]);
	}
}

// The surface of one mip level (see GPUTiling::level)
void GPUTextureUnit::select_level(const Texture &texture, uint32_t level, Texture *result) {
	*result = texture;
	if (level == 0) return;
	bool compressed = is_compressed(texture.element.format);
	// The resource of a cube map has depth 1 (gx2t_texture); its levels hold
	// the 6 faces [V]
	uint32_t depth = texture.dim == DIM_CUBEMAP ? std::max(texture.depth, 6u) : texture.depth;
	GPUTiling::Level info = tiling->level(
		texture.tile_mode, format_bits(texture.element.format), compressed, texture.width, texture.height,
		depth, texture.dim == DIM_3D, texture.dim == DIM_CUBEMAP, level
	);
	result->base = texture.mip_base + info.offset;
	result->tile_mode = info.tile_mode;
	result->pitch = compressed ? info.pitch * 4 : info.pitch;
	result->width = info.width;
	result->height = info.texel_height;
	result->depth = info.depth;
	result->slice_height = info.height;
}

// log2 of the longest derivative or gradient in texels, as the texture unit
// computes it for the LOD: linear between the exact values at the mantissas
// 1 + k/8, rounded to 6 fractional bits [V console gx2t_texture qlod_quad:
// all 256 pixels, lengths 1.125-2.875; 4 or 16 segments, or truncation
// instead of rounding, give other LODs]
static float lod_log2(float length) {
	int exponent;
	double mantissa = std::frexp((double)length, &exponent) * 2; // 1-2
	exponent--;
	int k = std::min((int)std::floor((mantissa - 1) * 8), 7);
	double a = 1 + k / 8.0;
	double t = (mantissa - a) * 8;
	double value = exponent + std::log2(a) * (1 - t) + std::log2(a + 1 / 8.0) * t;
	return (float)(std::floor(value * 64 + 0.5) / 64);
}

// Linear filter between two mip levels or two slices of a 3D texture:
// normalized components are blended as codes and rounded to float once;
// blending the floats gives the next float in some pixels [V gx2t_texture
// mip_lod_*_lin, mip_lod_1_5_tri]. A filtered value is a multiple of 1/8 code
// (see sample_level), so the code is exact again after * max.
static void blend(const GPUTextureUnit::Element &element, const uint32_t *a, const uint32_t *b, double fraction,
	uint32_t *result)
{
	uint32_t comp_bits[4];
	bool comp_float = true;
	bool known = GPUTextureUnit::format_components(element.format, comp_bits, &comp_float) && !comp_float &&
		element.num_format == GPUTextureUnit::NUM_NORM && !element.srgb;
	for (int c = 0; c < 4; c++) {
		if (element.num_format == GPUTextureUnit::NUM_INT) {
			result[c] = fraction < 0.5 ? a[c] : b[c];
			continue;
		}
		double va = as_float(a[c]), vb = as_float(b[c]), scale = 1;
		if (known && comp_bits[c] && !element.format_signed[c]) {
			scale = (double)((1ull << comp_bits[c]) - 1);
			va = std::floor(va * scale * 8 + 0.5) / 8;
			vb = std::floor(vb * scale * 8 + 0.5) / 8;
		}
		result[c] = as_bits((float)((va * (1.0 - fraction) + vb * fraction) / scale));
	}
}

// Filters one mip level: u, v are texel coordinates of the level
void GPUTextureUnit::sample_level(const uint32_t *regs, const TextureFetch &fetch, const Texture &texture, float u,
	float v, uint32_t slice, bool bilinear, uint32_t *raw)
{
	const uint32_t *sampler = &regs[(SAMPLER_BASE + fetch.sampler * 12) / 4];
	uint32_t clamp_x = sampler[0] & 7;
	uint32_t clamp_y = (sampler[0] >> 3) & 7;
	bool compare = fetch.inst >= TEX_SAMPLE_C && fetch.inst <= TEX_SAMPLE_C_G_LZ;
	uint32_t compare_func = (sampler[0] >> 26) & 7;
	float color[4];

	int32_t w = texture.width, h = texture.height;
	u = prepare_coord(u, w, clamp_x, bilinear);
	v = prepare_coord(v, h, clamp_y, bilinear);

	float border[4];
	uint32_t border_bits[4], border_code[4];
	sampler_border(regs, fetch.sampler, texture.element, border_bits, border_code);
	for (int c = 0; c < 4; c++) border[c] = as_float(border_bits[c]);
	uint32_t comp_bits[4];
	bool comp_float = true;
	bool known = format_components(texture.element.format, comp_bits, &comp_float) && !comp_float;

	if (!bilinear) { // point
		int32_t x = apply_clamp((int32_t)std::floor(u), w, clamp_x, false);
		int32_t y = apply_clamp((int32_t)std::floor(v), h, clamp_y, false);
		// The texel bits unchanged: integer texels above 2^24 must not go
		// through a float (GX2CopySurface of a UINT_R32_G32_B32_A32
		// surface keeps every bit on the console [V gx2t_vertex])
		if (x < 0 || y < 0) {
			for (int c = 0; c < 4; c++) raw[c] = as_bits(border[c]);
		}
		else read_texel_raw(texture, x, y, slice, raw);
		if (compare) {
			uint32_t value = as_bits(depth_compare(compare_func, depth_reference(texture.element, fetch.coord[3]), as_float(raw[0])));
			raw[0] = raw[1] = raw[2] = raw[3] = value;
		}
	}
	else { // bilinear
		// The texel coordinate goes to fixed point with 8 fractional bits.
		// Interpolated pixel shader coordinates behave as if they were a
		// little below the exact value before the truncation [V]: a 2x
		// scaled scan buffer copy (GX2, coordinates 0.25 and 0.75 texel)
		// matches the console in every pixel this way (gx2t_surfaces), the
		// exact coordinates give x.5 results that the console has 0.5
		// lower. Exact coordinates are not lowered, whether a vertex shader
		// (gx2t_vertex vtf bilinear_between: x.0 weighs both texels
		// 128/256) or the ALU of a pixel shader computed them (gx2t_texture
		// fmt_*_bilin: 1/4 and 3/4 exactly). So the difference comes from
		// the interpolator; its arithmetic is not known, the lowering is
		// applied to coordinates that come unchanged from an interpolated
		// input. Steps of 1/65536 absorb the float error of the coordinate.
		float bias = fetch.interpolated ? 1.0f : 0.0f;
		float fu = std::floor((std::nearbyint((u - 0.5f) * 65536.0f) - bias) / 256.0f) / 256.0f;
		float fv = std::floor((std::nearbyint((v - 0.5f) * 65536.0f) - bias) / 256.0f) / 256.0f;
		int32_t x0 = (int32_t)std::floor(fu), y0 = (int32_t)std::floor(fv);
		float ax = fu - x0, ay = fv - y0;
		// The weighted sum is exact before it is rounded to float once.
		// For normalized integer texels the texture unit filters the codes:
		// a RGBA8 texel pair 17 and 33 at weight 1/2 gives 25 / 255
		// rounded (0x3DC8C8C9); filtering the converted floats gives the
		// next float [V gx2t_vertex vtf bilinear_between].
		double wx = ax, wy = ay;
		double weight[4] = {(1 - wx) * (1 - wy), wx * (1 - wy), (1 - wx) * wy, wx * wy};
		// Block compressed texels are filtered as 8 bit codes (BC2 alpha:
		// 4 bit), with the fractions of BC4/BC5 (1/8 code, see
		// decode_block) [V gx2t_texture fmt_*_bc*_bilin]
		bool block = is_compressed(texture.element.format);
		if (block) {
			for (int c = 0; c < 4; c++) comp_bits[c] = texture.element.format == FMT_BC2 && c == 3 ? 4 : 8;
		}
		bool codes = texture.element.num_format == NUM_NORM && !texture.element.srgb && (known || block) && !compare;
		if (codes) {
			Texture integer = texture;
			integer.element.num_format = NUM_INT;
			int32_t xs[4] = {x0, x0 + 1, x0, x0 + 1}, ys[4] = {y0, y0, y0 + 1, y0 + 1};
			double code[4][4];
			for (int k = 0; k < 4; k++) {
				int32_t x = apply_clamp(xs[k], w, clamp_x, true), y = apply_clamp(ys[k], h, clamp_y, true);
				uint32_t value[4];
				if (x < 0 || y < 0) {
					for (int c = 0; c < 4; c++) code[k][c] = border_code[c];
				}
				else if (block) {
					read_texel_raw(texture, x, y, slice, value);
					for (int c = 0; c < 4; c++) {
						double max = texture.element.format_signed[c] ? 127 : (double)((1u << comp_bits[c]) - 1);
						code[k][c] = std::floor(as_float(value[c]) * max * 8 + 0.5) / 8;
					}
				}
				else {
					read_texel_raw(integer, x, y, slice, value);
					for (int c = 0; c < 4; c++) {
						code[k][c] = integer.element.format_signed[c] ? (double)(int32_t)value[c] : (double)value[c];
					}
				}
			}
			for (int c = 0; c < 4; c++) {
				uint32_t bits = comp_bits[c];
				if (!bits) {
					color[c] = c == 3 ? 1.0f : 0.0f;
					continue;
				}
				bool sign = integer.element.format_signed[c];
				double scale = sign ? (double)((1ull << (bits - 1)) - 1) : (double)((1ull << bits) - 1);
				double sum = 0;
				for (int k = 0; k < 4; k++) {
					// The most negative code of a signed component is -1 like
					// the one above it
					double value = sign ? std::max(code[k][c], -scale) : code[k][c];
					sum += weight[k] * value;
				}
				// The result is rounded up to a fixed step of the code: 1/8
				// for 5-8 bit components, 1/4 for 10 and 16 bit ones, signed
				// or not. Narrower components are expanded first: 4 bits to 8
				// (x17), 1 and 2 bits to the widest component of the format
				// (a1 of 5_5_5_1 to 5 bits, a2 of 10_10_10_2 to 10). This fits
				// every pixel of fmt_*_bilin of the console run (unorm r8,
				// r8g8, rgba8, r5g6b5, 5551, 1555, rgba4, r4g4, 1010102,
				// 2101010, r16, r16g16; snorm r8, r8g8, rgba8, r16, r16g16,
				// 1010102) [V gx2t_texture]. 24 bit components do not fit
				// it, they stay exact.
				uint32_t width = bits;
				if (bits == 4) width = 8;
				else if (bits <= 2) width = std::max(std::max(comp_bits[0], comp_bits[1]), std::max(comp_bits[2], comp_bits[3]));
				double wide = sign ? (double)((1ull << (width - 1)) - 1) : (double)((1ull << width) - 1);
				double step = width >= 5 && width <= 8 ? 8 : width >= 10 && width <= 16 ? 4 : 0;
				if (step) {
					// Block compressed texels round to the nearest step (BC1-3
					// fit, BC4/5 nearly: 2 of 64 pixels differ) [V]
					if (block) sum = std::floor(sum * wide / scale * step + 0.5) / step + 0.0;
					else sum = std::ceil(sum * wide / scale * step - 1e-6) / step + 0.0; // + 0: not -0
					scale = wide;
				}
				color[c] = (float)std::max(sum / scale, -1.0);
			}
		}
		else {
			float t[4][4];
			int32_t xs[4] = {x0, x0 + 1, x0, x0 + 1}, ys[4] = {y0, y0, y0 + 1, y0 + 1};
			for (int k = 0; k < 4; k++) {
				int32_t x = apply_clamp(xs[k], w, clamp_x, true), y = apply_clamp(ys[k], h, clamp_y, true);
				if (x < 0 || y < 0) {
					for (int c = 0; c < 4; c++) t[k][c] = border[c];
				}
				else read_texel(texture, x, y, slice, t[k]);
				if (compare) {
					// The filter weighs the results of the compares [V console
					// gx2t_texture shadow_less_bilin]
					t[k][0] = t[k][1] = t[k][2] = t[k][3] = depth_compare(compare_func, depth_reference(texture.element, fetch.coord[3]), t[k][0]);
				}
			}
			for (int c = 0; c < 4; c++) {
				double sum = 0;
				for (int k = 0; k < 4; k++) sum += weight[k] * t[k][c];
				color[c] = (float)sum;
			}
		}
		for (int c = 0; c < 4; c++) {
			raw[c] = texture.element.num_format == NUM_INT ? (uint32_t)color[c] : as_bits(color[c]);
		}
	}
}

bool GPUTextureUnit::fetch_texture(const uint32_t *regs, const TextureFetch &fetch, uint32_t *result) {
	Texture texture;
	if (fetch.inst != TEX_LD && fetch.inst != TEX_GET_RESINFO && fetch.inst != TEX_FETCH4 && fetch.inst != TEX_GET_LOD &&
		(fetch.inst < TEX_SAMPLE || fetch.inst > TEX_SAMPLE_C_G_LZ))
	{
		return false;
	}
	if (!read_texture(regs, fetch.resource, &texture)) {
		result[0] = result[1] = result[2] = result[3] = 0;
		return true;
	}

	if (fetch.inst == TEX_GET_RESINFO) {
		// x: mip level of the view. Width, height (and the depth of a 3D
		// texture) of that level, at least 1, the slices of an array; all 0
		// for a level outside the view. w: the levels of the view [V console
		// gx2t_texture size_2d, size_view, arr_size, t3d_size, cube_size].
		uint32_t levels = texture.last_level >= texture.base_level ? texture.last_level - texture.base_level + 1 : 1;
		uint32_t lod = fetch.coord_bits[0];
		if (lod >= levels) {
			result[0] = result[1] = result[2] = 0;
		}
		else {
			uint32_t level = texture.base_level + lod;
			result[0] = std::max(texture.width >> level, 1u);
			result[1] = std::max(texture.height >> level, 1u);
			result[2] = texture.dim == DIM_3D ? std::max(texture.depth >> level, 1u) : texture.depth;
		}
		result[3] = levels;
		return true;
	}

	bool array = texture.dim == DIM_1D_ARRAY || texture.dim == DIM_2D_ARRAY || texture.dim == DIM_2D_ARRAY_MSAA;
	uint32_t raw[4];
	float color[4];

	if (fetch.inst == TEX_LD) {
		// Integer texel coordinates, mip level of the view in w
		uint32_t x = fetch.coord_bits[0] + fetch.offset[0];
		uint32_t y = texture.dim == DIM_1D ? 0 : fetch.coord_bits[1] + fetch.offset[1];
		uint32_t slice = array || texture.dim == DIM_3D ? fetch.coord_bits[texture.dim == DIM_1D_ARRAY ? 1 : 2] : 0;
		uint32_t lod = fetch.coord_bits[3];
		uint32_t sample = 0;
		if (texture.samples > 1) {
			sample = lod & (texture.samples - 1);
			lod = 0;
		}
		Texture current;
		select_level(texture, texture.base_level + lod, &current);
		if (texture.base_level + lod > texture.last_level || x >= current.width || y >= current.height) {
			raw[0] = raw[1] = raw[2] = raw[3] = 0;
		}
		else {
			read_texel_raw(current, x, y, slice + texture.base_array, raw, sample);
		}
	}
	else {
		const uint32_t *sampler = &regs[(SAMPLER_BASE + fetch.sampler * 12) / 4];
		uint32_t mag_filter = (sampler[0] >> 9) & 7;
		uint32_t min_filter = (sampler[0] >> 12) & 7;

		// The layer of an array is rounded and clamped to the slices [V
		// console gx2t_texture arr_layer]
		uint32_t slice = 0;
		if (array) {
			float s = fetch.coord[texture.dim == DIM_1D_ARRAY ? 1 : 2];
			slice = (uint32_t)std::min(std::max(0.0f, std::floor(s + 0.5f)), (float)(texture.depth - 1));
		}
		// Cube maps: the face in z, S and T in 1-2 (see OP2_CUBE) [R AMD
		// R600/R700 ISA, Cemu]. Filtering does not cross the edges of the
		// face [V].
		float coord[2] = {fetch.coord[0], fetch.coord[1]};
		if (texture.dim == DIM_CUBEMAP) {
			slice = (uint32_t)std::min(std::max(0.0f, std::floor(fetch.coord[2] + 0.5f)), 5.0f);
			coord[0] -= 1;
			coord[1] -= 1;
		}
		slice += texture.base_array;

		// FETCH4: the first component (after DST_SEL) of the four texels
		// that bilinear filtering of level 0 would read. Order of the
		// texels [R Cemu, FETCH4 = textureGather with the components 2, 0,
		// 1, 3]: x (u1, v0), y (u0, v1), z (u1, v1), w (u0, v0) [V: not
		// checked on the console].
		if (fetch.inst == TEX_FETCH4) {
			Texture current;
			select_level(texture, texture.base_level, &current);
			float lu = (fetch.normalized[0] ? coord[0] * current.width : coord[0]) + fetch.offset[0] - 0.5f;
			float lv = (fetch.normalized[1] ? coord[1] * current.height : coord[1]) + fetch.offset[1] - 0.5f;
			float u0 = std::floor(lu), v0 = std::floor(lv);
			static const int du[4] = {1, 0, 1, 0}, dv[4] = {0, 1, 1, 0};
			uint32_t count = fetch_components(texture.element.format);
			uint32_t sel = texture.swizzle[0];
			for (int k = 0; k < 4; k++) {
				uint32_t texel[4];
				sample_level(regs, fetch, current, u0 + du[k] + 0.5f, v0 + dv[k] + 0.5f, slice, false, texel);
				for (uint32_t c = count; c < 4 && count; c++) texel[c] = texel[c % count];
				if (sel < 4) result[k] = texel[sel];
				else if (sel == 5) result[k] = texture.element.num_format == NUM_INT ? 1 : FLOAT_ONE;
				else result[k] = 0;
			}
			return true;
		}

		// LOD: SAMPLE_L takes it from w, the *_LZ instructions use 0, the
		// SAMPLE_G* instructions compute it from the gradients (log2 of the
		// longer one in texels; mip_grad_aniso takes the x gradient of 8
		// texels: level 3) [V console gx2t_texture mip_grad_*]. SAMPLE,
		// SAMPLE_LB, SAMPLE_C, SAMPLE_C_LB and GET_LOD take the derivatives
		// of the quad the same way, *_LB adds w (log2: lod_log2) [V console
		// gx2t_texture mip_deriv_*, qlod_*, mip_bias_*]. Without a quad
		// (vertex shader) the LOD is 0 [V].
		// 0x1F (SAMPLE_C_G_LZ [R R700 ISA]) is what the shader compiler emits
		// for textureGather; the console returns the depth compare of one
		// texel there (0 for a sampler without a compare function) [V console
		// gx2t_texture gather_*, shadow_gather_less].
		float lod = 0;
		bool gradients = (fetch.inst >= TEX_SAMPLE_G && fetch.inst < TEX_SAMPLE_G_LZ) ||
			(fetch.inst >= TEX_SAMPLE_C_G && fetch.inst < TEX_SAMPLE_C_G_LZ);
		bool derivatives = fetch.quad && (fetch.inst == TEX_SAMPLE || fetch.inst == TEX_SAMPLE_LB ||
			fetch.inst == TEX_SAMPLE_C || fetch.inst == TEX_SAMPLE_C_LB || fetch.inst == TEX_GET_LOD);
		if (fetch.inst == TEX_SAMPLE_L) lod = fetch.coord[3];
		else if (gradients || derivatives) {
			const float (*g)[4] = gradients ? fetch.gradients : fetch.derivatives;
			float length[2];
			for (int i = 0; i < 2; i++) {
				float gx = g[i][0] * (fetch.normalized[0] ? texture.width : 1);
				float gy = g[i][1] * (fetch.normalized[1] ? texture.height : 1);
				length[i] = std::sqrt(gx * gx + gy * gy);
			}
			float longest = std::max(length[0], length[1]);
			lod = longest > 0 ? lod_log2(longest) : -1000.0f;
			if (fetch.inst == TEX_SAMPLE_LB || fetch.inst == TEX_SAMPLE_C_LB) lod += fetch.coord[3];
		}
		float computed_lod = lod;
		// SQ_TEX_SAMPLER_WORD1: MIN_LOD (9-0), MAX_LOD (19-10), unsigned,
		// LOD_BIAS (31-20), signed, 6 fractional bits [RE gx2.rpl
		// GX2InitSamplerLOD]
		float min_lod = (sampler[1] & 0x3FF) / 64.0f;
		float max_lod = ((sampler[1] >> 10) & 0x3FF) / 64.0f;
		float lod_bias = ((int32_t)sampler[1] >> 20) / 64.0f;
		// MAX_LOD first: GX2InitSamplerLOD(1.5, 16, 0) stores MAX_LOD 0
		// (16 * 64 does not fit), the console still takes level 2 for LOD 0
		// [V gx2t_texture mip_minlod_1_5]
		lod = std::max(std::min(lod + lod_bias, max_lod), min_lod);

		// The magnification filter for LOD <= 0, else the minification
		// filter. MIP_FILTER (word0 18-17) [RE gx2.rpl GX2InitSamplerZMFilter]:
		// 0 = level 0 (of the view), 1 = point, the nearest level (x.5 rounds
		// up), 2 = linear between two levels [V console
		// gx2t_texture mip_lod_*, mip_minlod_1_5, mip_maxlod_2_5].
		uint32_t filter = lod <= 0 ? mag_filter : min_filter;
		uint32_t mip_filter = (sampler[0] >> 17) & 3;
		uint32_t levels = texture.last_level >= texture.base_level ? texture.last_level - texture.base_level + 1 : 1;
		lod = std::min(std::max(lod, 0.0f), (float)(levels - 1));
		uint32_t level = 0;
		float fraction = 0;
		if (mip_filter == 1) level = (uint32_t)std::floor(lod + 0.5f);
		else if (mip_filter == 2) {
			level = (uint32_t)std::floor(lod);
			fraction = lod - level;
		}
		// GET_LOD: x the computed LOD, y the LOD the mip filter uses (the
		// level for the point filter); textureQueryLod swaps them [V console
		// gx2t_texture qlod_*: point mip filter only]
		if (fetch.inst == TEX_GET_LOD) {
			float values[4] = {computed_lod, mip_filter == 1 ? (float)level : mip_filter == 2 ? lod : 0, 0, 0};
			for (int c = 0; c < 4; c++) memcpy(&result[c], &values[c], 4);
			return true;
		}
		if (filter > 1) {
			warn_once(0x08000000 | filter, StringUtils::format("texture filter %i not implemented, using bilinear", filter).c_str());
		}

		uint32_t count = fraction > 0 && level + 1 < levels ? 2 : 1;
		uint32_t values[2][4];
		for (uint32_t i = 0; i < count; i++) {
			Texture current;
			select_level(texture, texture.base_level + level + i, &current);
			float lu = fetch.normalized[0] ? coord[0] * current.width : coord[0];
			float lv = texture.dim == DIM_1D || texture.dim == DIM_1D_ARRAY ? 0 :
				fetch.normalized[1] ? coord[1] * current.height : coord[1];
			if (texture.dim != DIM_3D) {
				sample_level(regs, fetch, current, lu + fetch.offset[0], lv + fetch.offset[1], slice, filter != 0, values[i]);
				continue;
			}
			// 3D: Z_FILTER (word0 16-15) [RE gx2.rpl GX2InitSamplerZMFilter]:
			// 2 = linear between two slices, else the nearest slice; CLAMP_Z
			// (word0 8-6)
			int32_t depth = current.depth;
			float z = (fetch.normalized[2] ? fetch.coord[2] * depth : fetch.coord[2]) + fetch.offset[2];
			uint32_t clamp_z = (sampler[0] >> 6) & 7;
			if (((sampler[0] >> 15) & 3) == 2) {
				float zf = z - 0.5f;
				int32_t z0 = (int32_t)std::floor(zf);
				uint32_t slices[2][4];
				for (int k = 0; k < 2; k++) {
					int32_t zi = apply_clamp(z0 + k, depth, clamp_z, false);
					sample_level(regs, fetch, current, lu + fetch.offset[0], lv + fetch.offset[1], std::max(zi, 0), filter != 0, slices[k]);
				}
				blend(texture.element, slices[0], slices[1], zf - z0, values[i]);
			}
			else {
				int32_t zi = std::max(apply_clamp((int32_t)std::floor(z), depth, clamp_z, false), 0);
				sample_level(regs, fetch, current, lu + fetch.offset[0], lv + fetch.offset[1], zi, filter != 0, values[i]);
			}
		}
		if (count == 2) blend(texture.element, values[0], values[1], fraction, raw);
		else for (int c = 0; c < 4; c++) raw[c] = values[0][c];
	}

	// Components that are not in the format repeat the ones that are, x first:
	// R8 gives (r, r, r, r), R8_G8 (r, g, r, g), R5_G6_B5 (r, g, b, r), BC4
	// (r, r, r, r), BC5 (r, g, r, g), with DST_SEL x, y, z, w [V console
	// gx2t_texture fmt_*]. The vertex fetch gives 0 and 1 instead [V gx2t_vertex].
	uint32_t count = fetch_components(texture.element.format);
	for (uint32_t c = count; c < 4 && count; c++) raw[c] = raw[c % count];

	// DST_SEL of the resource: 0-3 = x-w, 4 = 0, 5 = 1
	for (int c = 0; c < 4; c++) {
		uint32_t sel = texture.swizzle[c];
		if (sel < 4) result[c] = raw[sel];
		else if (sel == 5) result[c] = texture.element.num_format == NUM_INT ? 1 : FLOAT_ONE;
		else result[c] = 0;
	}
	return true;
}
