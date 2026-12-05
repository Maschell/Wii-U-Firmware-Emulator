#include "hardware/gputexture.h"
#include "hardware/gputiling.h"

#include "common/logger.h"
#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>

#include <cmath>
#include <cstring>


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

// TEX_INST
static const uint32_t TEX_LD = 0x03;
static const uint32_t TEX_GET_RESINFO = 0x04;
static const uint32_t TEX_SAMPLE = 0x10;
static const uint32_t TEX_SAMPLE_L = 0x11;
static const uint32_t TEX_SAMPLE_LB = 0x12;
static const uint32_t TEX_SAMPLE_LZ = 0x13;

// CLAMP_X/Y/Z of SQ_TEX_SAMPLER_WORD0
static const uint32_t CLAMP_WRAP = 0;
static const uint32_t CLAMP_MIRROR = 1;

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

// IEEE half precision, rounding towards zero: the color block writes 0.6 into a
// FLOAT_16 target as 0x38CC, not 0x38CD [V console, GX2 test gx2t_surfaces]
static uint32_t float_to_half(float f) {
	uint32_t bits = as_bits(f);
	uint32_t sign = (bits >> 16) & 0x8000;
	int32_t exp = (int32_t)((bits >> 23) & 0xFF) - 127 + 15;
	uint32_t mant = bits & 0x7FFFFF;
	if (((bits >> 23) & 0xFF) == 0xFF) return sign | 0x7C00 | (mant ? 0x200 : 0);
	if (exp >= 31) return sign | 0x7C00;
	if (exp <= 0) {
		if (exp < -10) return sign;
		mant |= 0x800000;
		uint32_t shift = 14 - exp;
		return sign | (mant >> shift);
	}
	return sign | (exp << 10) | (mant >> 13);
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
	if (is_compressed(format)) return 128;
	const FormatInfo *info = find_format(format);
	if (!info) return 0;
	uint32_t bits = 0;
	for (int i = 0; i < 4; i++) bits += info->bits[i];
	return bits;
}

bool GPUTextureUnit::format_components(uint32_t format, uint32_t *bits, bool *is_float) {
	const FormatInfo *info = find_format(format);
	if (!info) return false;
	for (int i = 0; i < 4; i++) bits[i] = info->bits[i];
	*is_float = info->is_float;
	return true;
}

bool GPUTextureUnit::decode(const Element &element, const uint8_t *data, uint32_t *result) {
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

bool GPUTextureUnit::encode(const Element &element, const uint32_t *values, uint8_t *data) {
	const FormatInfo *info = find_format(element.format);
	if (!info) return false;
	if (info->is_float && info->bits[0] != 16 && info->bits[0] != 32) return false; // 10_11_11 floats: not measured

	uint32_t total = format_bits(element.format);
	memset(data, 0, total / 8);

	uint32_t pos = 0;
	for (int c = 0; c < 4; c++) {
		uint32_t bits = info->bits[c];
		if (!bits) break;

		uint64_t mask = bits == 32 ? 0xFFFFFFFFull : (1ull << bits) - 1;
		uint32_t value;
		if (info->is_float) {
			value = bits == 16 ? float_to_half(as_float(values[c])) : values[c];
		}
		else if (element.num_format == NUM_INT) {
			value = values[c];
		}
		else if (element.num_format == NUM_SCALED) {
			float f = as_float(values[c]);
			value = element.format_signed[c] ? (uint32_t)(int32_t)f : (uint32_t)std::max(f, 0.0f);
		}
		else {
			float f = as_float(values[c]);
			if (std::isnan(f)) f = 0;
			if (element.format_signed[c]) {
				float scale = (float)((1ull << (bits - 1)) - 1);
				f = std::max(-1.0f, std::min(f, 1.0f));
				value = (uint32_t)(int32_t)std::nearbyint(f * scale);
			}
			else {
				f = std::max(0.0f, std::min(f, 1.0f));
				if (element.srgb && c < 3) f = linear_to_srgb(f);
				value = (uint32_t)std::nearbyint(f * (float)mask);
			}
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

bool GPUTextureUnit::fetch_vertex(const uint32_t *regs, const VertexFetch &fetch, uint32_t *result) {
	const uint32_t *res = &regs[(RESOURCE_BASE + fetch.buffer * 0x1C) / 4];
	if ((res[6] >> 30) != RESOURCE_BUFFER) {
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

	uint32_t base = res[0];
	uint32_t size = res[1] + 1;
	uint32_t stride = (res[2] >> 8) & 0x7FF;

	Element element;
	uint32_t endian;
	if (fetch.use_const_fields) {
		element.format = (res[2] >> 20) & 0x3F;
		element.num_format = (res[2] >> 26) & 3;
		bool sign = (res[2] >> 28) & 1;
		for (int i = 0; i < 4; i++) element.format_signed[i] = sign;
		endian = res[2] >> 30;
	}
	else {
		element.format = fetch.format;
		element.num_format = fetch.num_format;
		for (int i = 0; i < 4; i++) element.format_signed[i] = fetch.format_signed;
		endian = fetch.endian;
	}
	element.srgb = false;

	uint32_t bytes = format_bits(element.format) / 8;
	uint32_t comp_bits[4];
	bool is_float;
	if (!bytes || !format_components(element.format, comp_bits, &is_float)) {
		warn_once(0x02000000 | element.format, StringUtils::format("vertex format 0x%X not implemented", element.format).c_str());
		return false;
	}

	// Measured on the console with gx2t_vertex [V]:
	// - Components narrower than 8 bits (4_4, the 2 bit field of
	//   10_10_10_2) are unsigned also with FORMAT_COMP signed.
	// - 32 bit integer components are not converted: NORM and SCALED give
	//   the raw bits as INT does (SEL_1 still follows NUM_FORMAT).
	for (int c = 0; c < 4; c++) {
		if (comp_bits[c] && comp_bits[c] < 8) element.format_signed[c] = false;
	}
	bool raw32 = !is_float && comp_bits[0] == 32 && element.num_format != NUM_INT;
	if (raw32) element.num_format = NUM_INT;

	// The element address is aligned down to the element size, at most 4
	// bytes (an 8_8 element at offset 7 reads bytes 6 and 7, a 32 bit
	// element at 7 bytes 4-7), and the endian swap works on aligned memory
	// words, not inside the element (8_8 with 8IN32 at offset 2 reads bytes
	// 1 and 0) [V gx2t_vertex]. Elements of 8 bytes and more at unaligned
	// offsets are not measured.
	uint32_t align = bytes >= 4 ? 4 : bytes >= 2 ? 2 : 1;
	uint32_t offset = (fetch.index * stride + fetch.offset) & ~(align - 1);
	if (offset + bytes > size) {
		// Out of bounds fetches return 0 [R]
		result[0] = result[1] = result[2] = result[3] = 0;
		return true;
	}

	uint32_t unit = endian == 1 ? 2 : endian == 2 ? 4 : endian == 3 ? 8 : 1;
	uint32_t address = base + offset;
	uint32_t first = address & ~(unit - 1);
	uint32_t length = ((address + bytes + unit - 1) & ~(unit - 1)) - first;
	uint8_t words[32];
	physmem->read(first, words, length);
	swap_bytes(words, length, endian);
	uint8_t data[16];
	memcpy(data, words + (address - first), bytes);
	if (!decode(element, data, result)) return false;
	if (raw32) {
		// Components that are not in the format keep the NORM default
		for (int c = 0; c < 4; c++) {
			if (!comp_bits[c]) result[c] = c == 3 ? FLOAT_ONE : 0;
		}
	}
	return true;
}

bool GPUTextureUnit::read_texture(const uint32_t *regs, uint32_t index, Texture *texture) {
	const uint32_t *res = &regs[(RESOURCE_BASE + index * 0x1C) / 4];
	if ((res[6] >> 30) != RESOURCE_TEXTURE) {
		warn_once(0x03000000 | index, StringUtils::format(
			"texture fetch from resource %i, which is not a texture (word6 0x%08X)", index, res[6]
		).c_str());
		return false;
	}

	texture->dim = res[0] & 7;
	texture->tile_mode = (res[0] >> 3) & 0xF;
	texture->tile_thick = (res[0] >> 7) & 1;
	texture->pitch = (((res[0] >> 8) & 0x7FF) + 1) * 8;
	texture->width = (res[0] >> 19) + 1;
	texture->height = (res[1] & 0x1FFF) + 1;
	texture->depth = ((res[1] >> 13) & 0x1FFF) + 1;
	texture->base = res[2] << 8;
	texture->mip_base = res[3] << 8;
	texture->endian = (res[4] >> 12) & 3;
	for (int c = 0; c < 4; c++) {
		texture->element.format_signed[c] = ((res[4] >> (c * 2)) & 3) == 1;
		texture->swizzle[c] = (res[4] >> (16 + c * 3)) & 7;
	}
	texture->element.format = res[1] >> 26;
	texture->element.num_format = (res[4] >> 8) & 3;
	texture->element.srgb = (res[4] >> 11) & 1;
	texture->base_level = res[4] >> 28;
	texture->last_level = res[5] & 0xF;
	texture->base_array = (res[5] >> 4) & 0x1FFF;

	if (texture->dim == DIM_CUBEMAP || texture->dim == DIM_3D) {
		warn_once(0x04000000 | texture->dim, StringUtils::format("texture dimension %i not implemented", texture->dim).c_str());
	}
	if (texture->base_level) {
		warn_once(0x05000000, "texture base level other than 0 not implemented");
	}
	if (!format_bits(texture->element.format)) {
		warn_once(0x06000000 | texture->element.format, StringUtils::format(
			"texture format 0x%X not implemented", texture->element.format
		).c_str());
		return false;
	}
	return true;
}

void GPUTextureUnit::read_texel_raw(const Texture &texture, uint32_t x, uint32_t y, uint32_t slice, uint32_t *result) {
	uint32_t bpp = format_bits(texture.element.format);
	bool compressed = is_compressed(texture.element.format);

	// Block compressed surfaces are addressed in blocks [V: AddrLib
	// elements, pitch in texels / 4]
	GPUTiling::Surface surface;
	surface.base = texture.base;
	surface.pitch = compressed ? std::max(texture.pitch / 4, 1u) : texture.pitch;
	surface.height = compressed ? (texture.height + 3) / 4 : texture.height;
	surface.bpp = bpp;
	surface.tile_mode = texture.tile_mode;
	surface.tile_type = texture.tile_thick ? GPUTiling::TILE_NON_DISPLAYABLE : GPUTiling::TILE_DISPLAYABLE;
	uint32_t addr = compressed ? tiling->address(surface, x / 4, y / 4, slice) : tiling->address(surface, x, y, slice);

	uint8_t data[16];
	physmem->read(addr, data, bpp / 8);
	swap_bytes(data, bpp / 8, texture.endian);
	if (compressed) {
		decode_block(texture.element.format, data, x & 3, y & 3, result);
		return;
	}
	if (!decode(texture.element, data, result)) {
		result[0] = result[1] = result[2] = result[3] = 0;
	}
}

// BC1-BC5 (DXT1-5, ATI1/2) [R: the public S3TC / RGTC specifications].
// Only unsigned normalized blocks.
static void bc1_color(const uint8_t *block, uint32_t index, bool bc1, float *rgba) {
	uint32_t c0 = block[0] | (block[1] << 8), c1 = block[2] | (block[3] << 8);
	uint32_t bits = block[4] | (block[5] << 8) | (block[6] << 16) | ((uint32_t)block[7] << 24);
	uint32_t code = (bits >> (index * 2)) & 3;
	float p[4][3];
	uint32_t cs[2] = {c0, c1};
	for (int i = 0; i < 2; i++) {
		p[i][0] = ((cs[i] >> 11) & 31) / 31.0f;
		p[i][1] = ((cs[i] >> 5) & 63) / 63.0f;
		p[i][2] = (cs[i] & 31) / 31.0f;
	}
	rgba[3] = 1;
	if (c0 > c1 || !bc1) {
		for (int c = 0; c < 3; c++) {
			p[2][c] = (2 * p[0][c] + p[1][c]) / 3;
			p[3][c] = (p[0][c] + 2 * p[1][c]) / 3;
		}
	}
	else {
		for (int c = 0; c < 3; c++) {
			p[2][c] = (p[0][c] + p[1][c]) / 2;
			p[3][c] = 0;
		}
		if (code == 3) rgba[3] = 0;
	}
	for (int c = 0; c < 3; c++) rgba[c] = p[code][c];
}

static float bc4_value(const uint8_t *block, uint32_t index) {
	uint32_t a0 = block[0], a1 = block[1];
	uint64_t bits = 0;
	for (int i = 0; i < 6; i++) bits |= (uint64_t)block[2 + i] << (i * 8);
	uint32_t code = (bits >> (index * 3)) & 7;
	if (code == 0) return a0 / 255.0f;
	if (code == 1) return a1 / 255.0f;
	if (a0 > a1) return ((8 - code) * a0 + (code - 1) * a1) / (7 * 255.0f);
	if (code == 6) return 0;
	if (code == 7) return 1;
	return ((6 - code) * a0 + (code - 1) * a1) / (5 * 255.0f);
}

void GPUTextureUnit::decode_block(uint32_t format, const uint8_t *data, uint32_t x, uint32_t y, uint32_t *result) {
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
			rgba[3] = bc4_value(data, index);
			break;
		case FMT_BC4:
			rgba[0] = bc4_value(data, index);
			break;
		case FMT_BC5:
			rgba[0] = bc4_value(data, index);
			rgba[1] = bc4_value(data + 8, index);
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

static int32_t apply_clamp(int32_t coord, int32_t size, uint32_t mode) {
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
	// Clamp to the last texel. The border modes are treated the same way [V].
	return std::max(0, std::min(coord, size - 1));
}

bool GPUTextureUnit::fetch_texture(const uint32_t *regs, const TextureFetch &fetch, uint32_t *result) {
	Texture texture;
	if (fetch.inst != TEX_LD && fetch.inst != TEX_GET_RESINFO && (fetch.inst < TEX_SAMPLE || fetch.inst > TEX_SAMPLE_LZ)) {
		return false;
	}
	if (!read_texture(regs, fetch.resource, &texture)) {
		result[0] = result[1] = result[2] = result[3] = 0;
		return true;
	}

	if (fetch.inst == TEX_GET_RESINFO) {
		result[0] = texture.width;
		result[1] = texture.height;
		result[2] = texture.depth;
		result[3] = texture.last_level + 1;
		return true;
	}

	bool array = texture.dim == DIM_1D_ARRAY || texture.dim == DIM_2D_ARRAY;
	uint32_t raw[4];
	float color[4];

	if (fetch.inst == TEX_LD) {
		// Integer texel coordinates, mip level in w
		uint32_t x = fetch.coord_bits[0] + fetch.offset[0];
		uint32_t y = texture.dim == DIM_1D ? 0 : fetch.coord_bits[1] + fetch.offset[1];
		uint32_t slice = array ? fetch.coord_bits[texture.dim == DIM_1D_ARRAY ? 1 : 2] : 0;
		if (x >= texture.width || y >= texture.height) {
			raw[0] = raw[1] = raw[2] = raw[3] = 0;
		}
		else {
			read_texel_raw(texture, x, y, slice + texture.base_array, raw);
		}
	}
	else {
		const uint32_t *sampler = &regs[(SAMPLER_BASE + fetch.sampler * 12) / 4];
		uint32_t clamp_x = sampler[0] & 7;
		uint32_t clamp_y = (sampler[0] >> 3) & 7;
		uint32_t mag_filter = (sampler[0] >> 9) & 7;
		uint32_t min_filter = (sampler[0] >> 12) & 7;

		float u = fetch.coord[0], v = texture.dim == DIM_1D || texture.dim == DIM_1D_ARRAY ? 0 : fetch.coord[1];
		if (fetch.normalized[0]) u *= texture.width;
		if (fetch.normalized[1]) v *= texture.height;
		u += fetch.offset[0];
		v += fetch.offset[1];
		uint32_t slice = 0;
		if (array) {
			float s = fetch.coord[texture.dim == DIM_1D_ARRAY ? 1 : 2];
			slice = (uint32_t)std::max(0.0f, std::floor(s + 0.5f));
		}
		slice += texture.base_array;

		// No mip selection: level 0 with the magnification filter [V]
		uint32_t filter = mag_filter;
		if (min_filter != mag_filter) {
			warn_once(0x07000000, "different min and mag filters, using the mag filter");
		}

		int32_t w = texture.width, h = texture.height;
		if (filter == 0) { // point
			int32_t x = apply_clamp((int32_t)std::floor(u), w, clamp_x);
			int32_t y = apply_clamp((int32_t)std::floor(v), h, clamp_y);
			// The texel bits unchanged: integer texels above 2^24 must not go
			// through a float (GX2CopySurface of a UINT_R32_G32_B32_A32
			// surface keeps every bit on the console [V gx2t_vertex])
			read_texel_raw(texture, x, y, slice, raw);
		}
		else { // bilinear
			// The texel coordinate goes to fixed point with 8 fractional bits.
			// Coordinates of a pixel shader behave as if they were a little
			// below the exact value before the truncation [V]: a 2x scaled scan
			// buffer copy (GX2, coordinates 0.25 and 0.75 texel) matches the
			// console in every pixel this way (gx2t_surfaces), the exact
			// coordinates give x.5 results that the console has 0.5 lower.
			// Exact coordinates computed in a vertex shader are not lowered:
			// x.0 texel coordinates weigh both texels 128/256 (gx2t_vertex
			// vtf bilinear_between). Whether the interpolator or the texture
			// unit makes the difference is open (levels 4 and 5). Steps of
			// 1/65536 absorb the float error of the coordinate.
			float bias = fetch.pixel_shader ? 1.0f : 0.0f;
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
			uint32_t comp_bits[4];
			bool comp_float = true;
			bool codes = texture.element.num_format == NUM_NORM && !texture.element.srgb &&
				!is_compressed(texture.element.format) &&
				format_components(texture.element.format, comp_bits, &comp_float) && !comp_float;
			if (codes) {
				Texture integer = texture;
				integer.element.num_format = NUM_INT;
				int32_t xs[4] = {x0, x0 + 1, x0, x0 + 1}, ys[4] = {y0, y0, y0 + 1, y0 + 1};
				uint32_t code[4][4];
				for (int k = 0; k < 4; k++) {
					read_texel_raw(integer, apply_clamp(xs[k], w, clamp_x), apply_clamp(ys[k], h, clamp_y), slice, code[k]);
				}
				for (int c = 0; c < 4; c++) {
					uint32_t bits = comp_bits[c];
					if (!bits) {
						color[c] = c == 3 ? 1.0f : 0.0f;
						continue;
					}
					bool sign = integer.element.format_signed[c];
					double sum = 0;
					for (int k = 0; k < 4; k++) {
						sum += weight[k] * (sign ? (double)(int32_t)code[k][c] : (double)code[k][c]);
					}
					double scale = sign ? (double)((1ull << (bits - 1)) - 1) : (double)((1ull << bits) - 1);
					color[c] = (float)std::max(sum / scale, -1.0);
				}
			}
			else {
				float t[4][4];
				read_texel(texture, apply_clamp(x0, w, clamp_x), apply_clamp(y0, h, clamp_y), slice, t[0]);
				read_texel(texture, apply_clamp(x0 + 1, w, clamp_x), apply_clamp(y0, h, clamp_y), slice, t[1]);
				read_texel(texture, apply_clamp(x0, w, clamp_x), apply_clamp(y0 + 1, h, clamp_y), slice, t[2]);
				read_texel(texture, apply_clamp(x0 + 1, w, clamp_x), apply_clamp(y0 + 1, h, clamp_y), slice, t[3]);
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

	// DST_SEL of the resource: 0-3 = x-w, 4 = 0, 5 = 1
	for (int c = 0; c < 4; c++) {
		uint32_t sel = texture.swizzle[c];
		if (sel < 4) result[c] = raw[sel];
		else if (sel == 5) result[c] = texture.element.num_format == NUM_INT ? 1 : FLOAT_ONE;
		else result[c] = 0;
	}
	return true;
}
