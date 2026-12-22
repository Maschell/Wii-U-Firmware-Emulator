#include "hardware/gpuspirv.h"
#include "hardware/gpubackend.h"
#include "hardware/gpuregs.h"
#include "hardware/gputexture.h"

#include "common/spirv.h"
#include "common/stringutils.h"

#include <memory>

#include <cmath>
#include <cstring>


// The pixel stage of the Vulkan renderer: coverage, interpolation, the guest
// pixel shader and the color and depth blocks, like GPURenderer
// (gpurender.cpp) and the element formats of GPUTextureUnit
// (gputexture.cpp), which are the reference for every function here.

typedef SPIRVModule S;

static const uint32_t FLOAT_ONE = 0x3F800000;
static const uint32_t SCOPE_DEVICE = 1;
static const uint32_t CAPABILITY_FLOAT64 = 10;
static const uint32_t CAPABILITY_SIGNED_ZERO_INF_NAN_PRESERVE = 4466;
static const uint32_t CAPABILITY_PIXEL_INTERLOCK = 5378;
static const uint32_t CAPABILITY_GROUP_NON_UNIFORM = 61;
static const uint32_t CAPABILITY_GROUP_NON_UNIFORM_QUAD = 68;
static const uint32_t VIEWPORT_SIZE = 16384; // host viewport of the raster vertex shader

// COMP_SWAP: which shader output goes to the memory components x-w [R]
static const int COMP_SWAP[4][4] = {
	{0, 1, 2, 3}, // STD: RGBA
	{2, 1, 0, 3}, // ALT: BGRA
	{3, 2, 1, 0}, // STD_REV: ABGR
	{3, 0, 1, 2}  // ALT_REV: ARGB
};


static bool target_signed(const GPUShaderTranslator::TargetConfig &target) {
	return target.number_type == NUMBER_SNORM || target.number_type == NUMBER_SSCALED || target.number_type == NUMBER_SINT;
}

static uint32_t target_num_format(const GPUShaderTranslator::TargetConfig &target) {
	if (target.number_type == NUMBER_UINT || target.number_type == NUMBER_SINT) return GPUTextureUnit::NUM_INT;
	if (target.number_type == NUMBER_USCALED || target.number_type == NUMBER_SSCALED) return GPUTextureUnit::NUM_SCALED;
	return GPUTextureUnit::NUM_NORM;
}

uint32_t GPUShaderTranslator::record_size(uint32_t inputs) {
	return TR_VERTICES + 4 * (TR_VERTEX_HEADER + 4 * inputs);
}


// Helpers

uint32_t GPUShaderTranslator::cd(double value) {
	return m->const_double(value);
}

uint32_t GPUShaderTranslator::select_type(uint32_t type, uint32_t cond, uint32_t a, uint32_t b) {
	return m->op(S::OpSelect, type, {cond, a, b});
}

uint32_t GPUShaderTranslator::data_int64(uint32_t index) {
	uint32_t lo = m->op(S::OpUConvert, t_uint64, {data(index)});
	uint32_t hi = m->op(S::OpUConvert, t_uint64, {data(m->op(S::OpIAdd, t_uint, {index, c(1)}))});
	uint32_t value = m->op(S::OpBitwiseOr, t_uint64, {lo, m->op(S::OpShiftLeftLogical, t_uint64, {hi, c(32)})});
	return m->op(S::OpBitcast, t_int64, {value});
}

uint32_t GPUShaderTranslator::land(uint32_t a, uint32_t b) {
	return m->op(S::OpLogicalAnd, t_bool, {a, b});
}

uint32_t GPUShaderTranslator::lor(uint32_t a, uint32_t b) {
	return m->op(S::OpLogicalOr, t_bool, {a, b});
}

uint32_t GPUShaderTranslator::lnot(uint32_t a) {
	return m->op(S::OpLogicalNot, t_bool, {a});
}

uint32_t GPUShaderTranslator::ieq(uint32_t a, uint32_t b) {
	return m->op(S::OpIEqual, t_bool, {a, b});
}

uint32_t GPUShaderTranslator::bit(uint32_t value, uint32_t index) {
	uint32_t shifted = m->op(S::OpShiftRightLogical, t_uint, {value, index});
	return m->op(S::OpINotEqual, t_bool, {m->op(S::OpBitwiseAnd, t_uint, {shifted, c(1)}), c(0)});
}

uint32_t GPUShaderTranslator::fadd(uint32_t a, uint32_t b) {
	return m->op(S::OpFAdd, t_float, {a, b});
}

uint32_t GPUShaderTranslator::fsub(uint32_t a, uint32_t b) {
	return m->op(S::OpFSub, t_float, {a, b});
}

uint32_t GPUShaderTranslator::fmul(uint32_t a, uint32_t b) {
	return m->op(S::OpFMul, t_float, {a, b});
}

uint32_t GPUShaderTranslator::to_double(uint32_t f) {
	return m->op(S::OpFConvert, t_double, {f});
}

uint32_t GPUShaderTranslator::to_float(uint32_t d) {
	return m->op(S::OpFConvert, t_float, {d});
}

// Vulkan allows divisions to be off by a few ULP. The quotient of the host
// GPU is corrected with its exact remainder, which gives the rounded
// quotient.
uint32_t GPUShaderTranslator::div_double(uint32_t a, uint32_t b) {
	if (host_fma) return div_double(a, b, m->op(S::OpFDiv, t_double, {cd(1), b}));

	// The product q * b as the sum of two doubles (Dekker, with Veltkamp
	// splitting), which needs correctly rounded multiplications and additions
	// only
	auto add = [&](uint32_t x, uint32_t y) { return m->op(S::OpFAdd, t_double, {x, y}); };
	auto sub = [&](uint32_t x, uint32_t y) { return m->op(S::OpFSub, t_double, {x, y}); };
	auto mul = [&](uint32_t x, uint32_t y) { return m->op(S::OpFMul, t_double, {x, y}); };
	auto split = [&](uint32_t x, uint32_t *hi, uint32_t *lo) {
		uint32_t t = mul(cd(134217729.0), x); // 2^27 + 1
		*hi = sub(t, sub(t, x));
		*lo = sub(x, *hi);
	};
	uint32_t q = m->op(S::OpFDiv, t_double, {a, b});
	uint32_t p = mul(q, b);
	uint32_t qh, ql, bh, bl;
	split(q, &qh, &ql);
	split(b, &bh, &bl);
	uint32_t e = add(add(add(sub(mul(qh, bh), p), mul(qh, bl)), mul(ql, bh)), mul(ql, bl));
	uint32_t r = sub(sub(a, p), e);
	uint32_t corrected = add(q, m->op(S::OpFDiv, t_double, {r, b}));
	// Zero, infinite and NaN quotients need no correction
	uint32_t special = lor(lor(m->op(S::OpIsNan, t_bool, {q}), m->op(S::OpIsInf, t_bool, {q})),
		m->op(S::OpFOrdEqual, t_bool, {q, cd(0)}));
	return select_type(t_double, special, q, corrected);
}

// Two corrections with the exact remainder a - q * b: the first one gives a
// quotient that is off by one ULP at most, the second one the rounded
// quotient. b is a float or an integer, so 1 / b does not overflow.
uint32_t GPUShaderTranslator::div_double(uint32_t a, uint32_t b, uint32_t reciprocal) {
	if (!host_fma) return div_double(a, b);
	uint32_t negative = m->op(S::OpFNegate, t_double, {b});
	uint32_t first = m->op(S::OpFMul, t_double, {a, reciprocal});
	uint32_t q = first;
	for (int i = 0; i < 2; i++) {
		uint32_t r = m->ext(S::GLSL_Fma, t_double, {q, negative, a});
		q = m->ext(S::GLSL_Fma, t_double, {r, reciprocal, q});
	}
	// Zero, infinite and NaN quotients need no correction
	uint32_t special = lor(lor(m->op(S::OpIsNan, t_bool, {first}), m->op(S::OpIsInf, t_bool, {first})),
		m->op(S::OpFOrdEqual, t_bool, {first, cd(0)}));
	return select_type(t_double, special, first, q);
}

// The quotient of two floats is at least 2^-49 (relative) away from the
// middle between two floats, or it is a float. The error of the double
// division of the host GPU is below that, so it gives the rounded float.
uint32_t GPUShaderTranslator::div_float(uint32_t a, uint32_t b) {
	return to_float(m->op(S::OpFDiv, t_double, {to_double(a), to_double(b)}));
}

// a (double) and b have up to 24 significant bits
uint32_t GPUShaderTranslator::div_const(uint32_t a, double b) {
	return to_float(m->op(S::OpFMul, t_double, {a, cd(1.0 / b)}));
}

// a / b for integers from -b to b, b = 4 or 8 * (2^n - 1), n <= 12: one
// correction gives the rounded quotient (checked for all of them)
uint32_t GPUShaderTranslator::div_small(uint32_t a, float b) {
	if (!host_fma) return div_const(to_double(a), b);
	uint32_t q = fmul(a, cf(1.0f / b));
	uint32_t r = m->ext(S::GLSL_Fma, t_float, {q, cf(-b), a});
	return m->ext(S::GLSL_Fma, t_float, {r, cf(1.0f / b), q});
}

// std::min(a, b) = b < a ? b : a
uint32_t GPUShaderTranslator::float_min(uint32_t a, uint32_t b) {
	return select_type(t_float, m->op(S::OpFOrdLessThan, t_bool, {b, a}), b, a);
}

// std::max(a, b) = a < b ? b : a
uint32_t GPUShaderTranslator::float_max(uint32_t a, uint32_t b) {
	return select_type(t_float, m->op(S::OpFOrdLessThan, t_bool, {a, b}), b, a);
}

// (int32_t)f compiled for x86: NaN and values out of range give 0x80000000
uint32_t GPUShaderTranslator::float_to_int(uint32_t f) {
	uint32_t valid = land(m->op(S::OpFOrdGreaterThanEqual, t_bool, {f, cf(-2147483648.0f)}),
		m->op(S::OpFOrdLessThan, t_bool, {f, cf(2147483648.0f)}));
	uint32_t value = m->op(S::OpConvertFToS, t_int, {select_type(t_float, valid, f, cf(0))});
	return select(valid, as_uint(value), c(0x80000000));
}

// (uint32_t)f compiled for x86-64: a conversion to int64 (NaN and values out
// of range give 0x8000000000000000), then the low 32 bits
uint32_t GPUShaderTranslator::float_to_uint(uint32_t f) {
	float limit = 9223372036854775808.0f;
	uint32_t valid = land(m->op(S::OpFOrdGreaterThanEqual, t_bool, {f, cf(-limit)}),
		m->op(S::OpFOrdLessThan, t_bool, {f, cf(limit)}));
	uint32_t value = m->op(S::OpConvertFToS, t_int64, {select_type(t_float, valid, f, cf(0))});
	uint32_t low = as_uint(m->op(S::OpSConvert, t_int, {value}));
	return select(valid, low, c(0));
}

// compare() of gpurender.cpp
uint32_t GPUShaderTranslator::float_compare(uint32_t func, uint32_t value, uint32_t reference) {
	switch (func) {
		case 0: return m->const_bool(false);
		case 1: return m->op(S::OpFOrdLessThan, t_bool, {value, reference});
		case 2: return m->op(S::OpFOrdEqual, t_bool, {value, reference});
		case 3: return m->op(S::OpFOrdLessThanEqual, t_bool, {value, reference});
		case 4: return m->op(S::OpFOrdGreaterThan, t_bool, {value, reference});
		case 5: return m->op(S::OpFUnordNotEqual, t_bool, {value, reference});
		case 6: return m->op(S::OpFOrdGreaterThanEqual, t_bool, {value, reference});
	}
	return m->const_bool(true);
}


// Surface memory: the bytes of the address range of a surface in a storage
// buffer of dwords (little endian, as the host reads memory). Elements of 4,
// 8 or 16 bytes own their dwords; smaller ones (16 bit colors, 24 bit depth,
// stencil) share them with the elements of other pixels, which other
// invocations write at the same time: they are changed with atomic XORs of
// the bits that change.

GPUShaderTranslator::Bytes GPUShaderTranslator::load_bytes(uint32_t buffer, uint32_t offset, uint32_t count) {
	Bytes bytes;
	if (count % 4 == 0) {
		uint32_t first = m->op(S::OpShiftRightLogical, t_uint, {offset, c(2)});
		for (uint32_t i = 0; i < count / 4; i++) {
			uint32_t index = m->op(S::OpIAdd, t_uint, {first, c(i)});
			uint32_t word = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {buffer, c(0), index}));
			for (uint32_t k = 0; k < 4; k++) {
				uint32_t shifted = m->op(S::OpShiftRightLogical, t_uint, {word, c(k * 8)});
				bytes.push_back(m->op(S::OpBitwiseAnd, t_uint, {shifted, c(0xFF)}));
			}
		}
		return bytes;
	}
	for (uint32_t i = 0; i < count; i++) {
		uint32_t addr = m->op(S::OpIAdd, t_uint, {offset, c(i)});
		uint32_t index = m->op(S::OpShiftRightLogical, t_uint, {addr, c(2)});
		uint32_t shift = m->op(S::OpShiftLeftLogical, t_uint, {m->op(S::OpBitwiseAnd, t_uint, {addr, c(3)}), c(3)});
		uint32_t word = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {buffer, c(0), index}));
		uint32_t shifted = m->op(S::OpShiftRightLogical, t_uint, {word, shift});
		bytes.push_back(m->op(S::OpBitwiseAnd, t_uint, {shifted, c(0xFF)}));
	}
	return bytes;
}

void GPUShaderTranslator::store_bytes(uint32_t buffer, uint32_t offset, const Bytes &old_bytes, const Bytes &new_bytes) {
	uint32_t count = new_bytes.size();
	if (count % 4 == 0) {
		uint32_t first = m->op(S::OpShiftRightLogical, t_uint, {offset, c(2)});
		for (uint32_t i = 0; i < count / 4; i++) {
			uint32_t word = new_bytes[i * 4];
			for (uint32_t k = 1; k < 4; k++) {
				uint32_t shifted = m->op(S::OpShiftLeftLogical, t_uint, {new_bytes[i * 4 + k], c(k * 8)});
				word = m->op(S::OpBitwiseOr, t_uint, {word, shifted});
			}
			uint32_t index = m->op(S::OpIAdd, t_uint, {first, c(i)});
			store(m->op(S::OpAccessChain, p_uint_buffer, {buffer, c(0), index}), word);
		}
		return;
	}
	for (uint32_t i = 0; i < count; i++) {
		uint32_t addr = m->op(S::OpIAdd, t_uint, {offset, c(i)});
		uint32_t index = m->op(S::OpShiftRightLogical, t_uint, {addr, c(2)});
		uint32_t shift = m->op(S::OpShiftLeftLogical, t_uint, {m->op(S::OpBitwiseAnd, t_uint, {addr, c(3)}), c(3)});
		uint32_t delta = m->op(S::OpBitwiseXor, t_uint, {old_bytes[i], new_bytes[i]});
		uint32_t pointer = m->op(S::OpAccessChain, p_uint_buffer, {buffer, c(0), index});
		m->op(S::OpAtomicXor, t_uint, {pointer, c(SCOPE_DEVICE), c(0), m->op(S::OpShiftLeftLogical, t_uint, {delta, shift})});
	}
}

// Endian swap: 0 = none, 1 = 8in16, 2 = 8in32, 3 = 8in64
GPUShaderTranslator::Bytes GPUShaderTranslator::swap_bytes(const Bytes &bytes, uint32_t endian) {
	uint32_t unit = endian == 1 ? 2 : endian == 2 ? 4 : endian == 3 ? 8 : 1;
	Bytes result = bytes;
	for (uint32_t i = 0; i + unit <= bytes.size(); i += unit) {
		for (uint32_t k = 0; k < unit; k++) result[i + k] = bytes[i + unit - 1 - k];
	}
	return result;
}

// Bits pos to pos + bits - 1 of the bytes (little endian), bits <= 32
uint32_t GPUShaderTranslator::field(const Bytes &bytes, uint32_t pos, uint32_t bits) {
	uint32_t first = pos / 8, last = (pos + bits - 1) / 8, shift = pos & 7;
	if ((last - first + 1) * 8 <= 32) {
		uint32_t raw = c(0);
		for (uint32_t b = first; b <= last; b++) {
			uint32_t shifted = m->op(S::OpShiftLeftLogical, t_uint, {bytes[b], c((b - first) * 8)});
			raw = m->op(S::OpBitwiseOr, t_uint, {raw, shifted});
		}
		if (shift) raw = m->op(S::OpShiftRightLogical, t_uint, {raw, c(shift)});
		if (bits < 32) raw = m->op(S::OpBitwiseAnd, t_uint, {raw, c((1u << bits) - 1)});
		return raw;
	}
	uint32_t raw = m->const_uint64(0);
	for (uint32_t b = first; b <= last; b++) {
		uint32_t byte = m->op(S::OpUConvert, t_uint64, {bytes[b]});
		raw = m->op(S::OpBitwiseOr, t_uint64, {raw, m->op(S::OpShiftLeftLogical, t_uint64, {byte, c((b - first) * 8)})});
	}
	raw = m->op(S::OpShiftRightLogical, t_uint64, {raw, c(shift)});
	uint32_t value = m->op(S::OpUConvert, t_uint, {raw});
	if (bits < 32) value = m->op(S::OpBitwiseAnd, t_uint, {value, c((1u << bits) - 1)});
	return value;
}

// ORs value (already masked to bits) into the bytes
void GPUShaderTranslator::set_field(Bytes &bytes, uint32_t pos, uint32_t bits, uint32_t value) {
	uint32_t first = pos / 8, last = (pos + bits - 1) / 8, shift = pos & 7;
	bool wide = shift + bits > 32;
	uint32_t field = wide ? m->op(S::OpUConvert, t_uint64, {value}) : value;
	uint32_t type = wide ? t_uint64 : t_uint;
	if (shift) field = m->op(S::OpShiftLeftLogical, type, {field, c(shift)});
	for (uint32_t b = first; b <= last; b++) {
		uint32_t part = m->op(S::OpShiftRightLogical, type, {field, c((b - first) * 8)});
		if (wide) part = m->op(S::OpUConvert, t_uint, {part});
		part = m->op(S::OpBitwiseAnd, t_uint, {part, c(0xFF)});
		bytes[b] = m->op(S::OpBitwiseOr, t_uint, {bytes[b], part});
	}
}

// Index of the element and sample in the offset table of a surface
uint32_t GPUShaderTranslator::surface_index(uint32_t info, const Pixel &pixel, uint32_t sample) {
	uint32_t pitch = data(c(info)), samples = data(c(info + 2));
	uint32_t element = m->op(S::OpIAdd, t_uint, {m->op(S::OpIMul, t_uint, {pixel.y, pitch}), pixel.x});
	return m->op(S::OpIAdd, t_uint, {m->op(S::OpIMul, t_uint, {element, samples}), sample});
}

uint32_t GPUShaderTranslator::inside(uint32_t info, const Pixel &pixel) {
	return land(m->op(S::OpULessThan, t_bool, {pixel.x, data(c(info))}),
		m->op(S::OpULessThan, t_bool, {pixel.y, data(c(info + 1))}));
}


// Element formats

// GPUTextureUnit small_float_bits
uint32_t GPUShaderTranslator::small_float_bits(uint32_t value, uint32_t mant_bits, bool has_sign) {
	uint32_t sign = has_sign ? m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {value, c(mant_bits + 5)}), c(1)}) : c(0);
	uint32_t exp = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {value, c(mant_bits)}), c(0x1F)});
	uint32_t mant = m->op(S::OpBitwiseAnd, t_uint, {value, c((1u << mant_bits) - 1)});
	// Denormal: mant * 2^(-14 - mant_bits), exact
	uint32_t denormal = as_uint(fmul(m->op(S::OpConvertUToF, t_float, {mant}), cf(std::ldexp(1.0f, -14 - (int)mant_bits))));
	uint32_t normal = m->op(S::OpBitwiseOr, t_uint, {
		m->op(S::OpShiftLeftLogical, t_uint, {m->op(S::OpIAdd, t_uint, {exp, c(112)}), c(23)}),
		m->op(S::OpShiftLeftLogical, t_uint, {mant, c(23 - mant_bits)})
	});
	uint32_t magnitude = select(ieq(exp, c(0)), denormal, select(ieq(exp, c(31)), c(0x7F800000), normal));
	uint32_t result = m->op(S::OpBitwiseOr, t_uint, {magnitude, m->op(S::OpShiftLeftLogical, t_uint, {sign, c(31)})});
	uint32_t nan = land(ieq(exp, c(31)), m->op(S::OpINotEqual, t_bool, {mant, c(0)}));
	return select(nan, c(0xFFC00000), result);
}

// GPUTextureUnit float_to_small
uint32_t GPUShaderTranslator::float_to_small(uint32_t bits, uint32_t mant_bits, bool has_sign) {
	uint32_t sign = has_sign ? m->op(S::OpShiftLeftLogical, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {bits, c(31)}), c(mant_bits + 5)}) : c(0);
	uint32_t exp8 = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {bits, c(23)}), c(0xFF)});
	uint32_t mant = m->op(S::OpBitwiseAnd, t_uint, {bits, c(0x7FFFFF)});
	uint32_t inf = 31u << mant_bits;
	uint32_t exp = m->op(S::OpISub, t_int, {m->op(S::OpBitcast, t_int, {exp8}), m->const_int(112)});
	auto or3 = [&](uint32_t a, uint32_t b, uint32_t d) {
		return m->op(S::OpBitwiseOr, t_uint, {m->op(S::OpBitwiseOr, t_uint, {a, b}), d});
	};

	// exp <= 0: denormal, shifted by 23 - mant_bits + 1 - exp (<= 24 + mant_bits)
	uint32_t shift = m->op(S::OpISub, t_int, {m->const_int(24 - (int)mant_bits), exp});
	shift = m->ext(S::GLSL_UMin, t_uint, {as_uint(shift), c(31)});
	uint32_t denormal = m->op(S::OpBitwiseOr, t_uint, {sign,
		m->op(S::OpShiftRightLogical, t_uint, {m->op(S::OpBitwiseOr, t_uint, {mant, c(0x800000)}), shift})});
	denormal = select(m->op(S::OpSLessThan, t_bool, {exp, m->const_int(-(int)mant_bits)}), sign, denormal);
	uint32_t normal = or3(sign, m->op(S::OpShiftLeftLogical, t_uint, {as_uint(exp), c(mant_bits)}),
		m->op(S::OpShiftRightLogical, t_uint, {mant, c(23 - mant_bits)}));
	uint32_t result = select(m->op(S::OpSLessThanEqual, t_bool, {exp, m->const_int(0)}), denormal, normal);
	result = select(m->op(S::OpSGreaterThanEqual, t_bool, {exp, m->const_int(31)}), m->op(S::OpBitwiseOr, t_uint, {sign, c(inf - 1)}), result);
	result = select(ieq(exp8, c(0xFF)), m->op(S::OpBitwiseOr, t_uint, {sign, c(inf)}), result);
	if (!has_sign) result = select(m->op(S::OpINotEqual, t_bool, {m->op(S::OpShiftRightLogical, t_uint, {bits, c(31)}), c(0)}), c(0), result);
	uint32_t nan = (has_sign ? 1u << (mant_bits + 5) : 0) | inf | (1u << (mant_bits - 1));
	uint32_t is_nan = land(ieq(exp8, c(0xFF)), m->op(S::OpINotEqual, t_bool, {mant, c(0)}));
	return select(is_nan, c(nan), result);
}

// GPUTextureUnit::decode of the element of a color target; bytes after the
// endian swap
bool GPUShaderTranslator::decode_element(const TargetConfig &target, const Bytes &bytes, uint32_t *values) {
	bool integer = target_num_format(target) == GPUTextureUnit::NUM_INT;
	if (target.format == GPUTextureUnit::FMT_X24_8_32_FLOAT) {
		uint32_t word0 = field(bytes, 0, 32);
		values[0] = integer ? bytes[4] : word0;
		values[1] = values[2] = c(0);
		values[3] = c(integer ? 1 : FLOAT_ONE);
		return true;
	}

	uint32_t bits[4];
	bool is_float;
	if (!GPUTextureUnit::format_components(target.format, bits, &is_float)) return false;
	values[0] = values[1] = values[2] = c(0);
	values[3] = c(integer ? 1 : FLOAT_ONE);

	uint32_t num_format = target_num_format(target);
	bool sign = target_signed(target);
	uint32_t pos = 0;
	for (int k = 0; k < 4; k++) {
		uint32_t n = bits[k];
		if (!n) break;
		uint32_t value = field(bytes, pos, n);
		pos += n;

		if (is_float) {
			if (n == 16) values[k] = small_float_bits(value, 10, true);
			else if (n == 11 || n == 10) values[k] = small_float_bits(value, n - 5, false);
			else values[k] = value;
			continue;
		}

		uint32_t svalue = value;
		if (sign && n < 32) {
			svalue = as_uint(m->op(S::OpBitFieldSExtract, t_int, {m->op(S::OpBitcast, t_int, {value}), c(0), c(n)}));
		}
		if (num_format == GPUTextureUnit::NUM_INT) {
			values[k] = sign ? svalue : value;
		}
		else if (num_format == GPUTextureUnit::NUM_SCALED) {
			uint32_t f = sign ? m->op(S::OpConvertSToF, t_float, {m->op(S::OpBitcast, t_int, {svalue})}) :
				m->op(S::OpConvertUToF, t_float, {value});
			values[k] = as_uint(f);
		}
		else {
			uint32_t f;
			if (sign) {
				uint32_t s = m->op(S::OpConvertSToF, t_float, {m->op(S::OpBitcast, t_int, {svalue})});
				f = float_max(n <= 24 ? div_const(to_double(s), (double)((1ull << (n - 1)) - 1)) :
					div_float(s, cf((float)((1ull << (n - 1)) - 1))), cf(-1.0f));
			}
			else {
				uint32_t d = m->op(S::OpConvertUToF, t_double, {value});
				double max = (double)((1ull << n) - 1);
				f = n <= 24 ? div_const(d, max) : to_float(div_double(d, cd(max)));
			}
			if (target.srgb && k < 3) {
				if (n == 8) f = data_float(m->op(S::OpIAdd, t_uint, {c(DD_SRGB_DECODE), value}));
				else warn(0x12000000 | n, StringUtils::format("sRGB with %i bit components not implemented", n).c_str());
			}
			values[k] = as_uint(f);
		}
	}
	return true;
}

// GPUTextureUnit::encode of the element of a color target; bytes before the
// endian swap
bool GPUShaderTranslator::encode_element(const TargetConfig &target, const uint32_t *values, bool blended, Bytes &bytes) {
	uint32_t bits[4];
	bool is_float;
	if (!GPUTextureUnit::format_components(target.format, bits, &is_float)) return false;
	if (is_float && bits[0] == 10) return false; // 11_11_10_FLOAT: not measured

	uint32_t total = GPUTextureUnit::format_bits(target.format) / 8;
	bytes.assign(total, c(0));
	uint32_t num_format = target_num_format(target);
	bool sign = target_signed(target);

	uint32_t pos = 0;
	for (int k = 0; k < 4; k++) {
		uint32_t n = bits[k];
		if (!n) break;
		uint32_t mask = n == 32 ? 0xFFFFFFFF : (1u << n) - 1;
		uint32_t value;
		if (is_float) {
			if (n == 32) value = values[k];
			else if (n == 16) value = float_to_small(values[k], 10, true);
			else value = float_to_small(values[k], n - 5, false);
		}
		else if (num_format == GPUTextureUnit::NUM_INT) {
			if (n == 32) value = values[k];
			else if (sign) {
				int32_t low = -(1 << (n - 1)), high = (1 << (n - 1)) - 1;
				uint32_t s = m->op(S::OpBitcast, t_int, {values[k]});
				s = m->ext(S::GLSL_SMax, t_int, {m->const_int(low), m->ext(S::GLSL_SMin, t_int, {s, m->const_int(high)})});
				value = as_uint(s);
			}
			else value = m->ext(S::GLSL_UMin, t_uint, {values[k], c(mask)});
		}
		else if (num_format == GPUTextureUnit::NUM_SCALED) {
			uint32_t f = as_float(values[k]);
			value = sign ? float_to_int(f) : float_to_uint(float_max(f, cf(0)));
		}
		else {
			uint32_t f = as_float(values[k]);
			f = select_type(t_float, m->op(S::OpIsNan, t_bool, {f}), cf(0), f);
			float scale = sign ? (float)((1ull << (n - 1)) - 1) : (float)mask;
			f = float_max(cf(sign ? -1.0f : 0.0f), float_min(f, cf(1.0f)));
			if (target.srgb && k < 3 && n == 8) {
				// The code of the exact curve: the number of codes whose
				// smallest linear value is not above f
				uint32_t code = c(0);
				for (uint32_t step = 128; step; step >>= 1) {
					uint32_t next = m->op(S::OpIAdd, t_uint, {code, c(step)});
					uint32_t threshold = data_float(m->op(S::OpIAdd, t_uint, {c(DD_SRGB_ENCODE), next}));
					code = select(m->op(S::OpFOrdGreaterThanEqual, t_bool, {f, threshold}), next, code);
				}
				value = code;
			}
			else {
				if (target.srgb && k < 3) {
					warn(0x12000000 | n, StringUtils::format("sRGB with %i bit components not implemented", n).c_str());
				}
				uint32_t x;
				if (n <= 10) {
					float unit = blended ? 65536.0f : 4096.0f;
					uint32_t t = m->ext(S::GLSL_Trunc, t_float, {fmul(f, cf(unit))});
					x = fmul(fmul(t, cf(1.0f / unit)), cf(scale));
				}
				else {
					x = fmul(f, cf(scale));
				}
				if (n <= 16) {
					// |x| is below 2^16, so its fraction is exact
					uint32_t magnitude = m->ext(S::GLSL_FAbs, t_float, {x});
					uint32_t whole = m->ext(S::GLSL_Floor, t_float, {magnitude});
					uint32_t up = m->op(S::OpFOrdGreaterThanEqual, t_bool, {fsub(magnitude, whole), cf(0.5f)});
					value = m->op(S::OpConvertFToU, t_uint, {whole});
					value = m->op(S::OpIAdd, t_uint, {value, select(up, c(1), c(0))});
					if (sign) {
						uint32_t negative = m->op(S::OpFOrdLessThan, t_bool, {x, cf(0)});
						value = select(negative, m->op(S::OpISub, t_uint, {c(0), value}), value);
					}
				}
				else {
					uint32_t xd = to_double(x);
					uint32_t rounded = m->ext(S::GLSL_Floor, t_double, {m->op(S::OpFAdd, t_double, {m->ext(S::GLSL_FAbs, t_double, {xd}), cd(0.5)})});
					uint32_t negative = m->op(S::OpFOrdLessThan, t_bool, {x, cf(0)});
					uint32_t r = select_type(t_double, negative, m->op(S::OpFNegate, t_double, {rounded}), rounded);
					// (uint32_t)(int32_t)r for x86: out of range gives 0x80000000
					uint32_t valid = land(m->op(S::OpFOrdGreaterThanEqual, t_bool, {r, cd(-2147483648.0)}),
						m->op(S::OpFOrdLessThan, t_bool, {r, cd(2147483648.0)}));
					uint32_t converted = m->op(S::OpConvertFToS, t_int, {select_type(t_double, valid, r, cd(0))});
					value = select(valid, as_uint(converted), c(0x80000000));
				}
			}
		}

		if (n < 32) value = m->op(S::OpBitwiseAnd, t_uint, {value, c(mask)});
		set_field(bytes, pos, n, value);
		pos += n;
	}
	return true;
}


// Depth buffer, like GPUDepthLayout

uint32_t GPUShaderTranslator::depth_decode(uint32_t format, const Bytes &bytes) {
	uint32_t raw = field(bytes, 0, bytes.size() * 8);
	switch (format) {
		case DEPTH_16:
			return div_const(m->op(S::OpConvertUToF, t_double, {raw}), 65535.0);
		case DEPTH_X8_24:
		case DEPTH_8_24:
			return div_const(m->op(S::OpConvertUToF, t_double, {raw}), 16777215.0);
		case DEPTH_X8_24_FLOAT:
		case DEPTH_8_24_FLOAT: {
			uint32_t exponent = m->op(S::OpShiftRightLogical, t_uint, {raw, c(20)});
			uint32_t mantissa = m->op(S::OpBitwiseAnd, t_uint, {raw, c(0xFFFFF)});
			uint32_t denormal = fmul(m->op(S::OpConvertUToF, t_float, {mantissa}), cf(std::ldexp(1.0f, -34)));
			uint32_t full = m->op(S::OpConvertUToF, t_float, {m->op(S::OpBitwiseOr, t_uint, {mantissa, c(0x100000)})});
			uint32_t power = m->op(S::OpISub, t_int, {m->op(S::OpBitcast, t_int, {exponent}), m->const_int(35)});
			uint32_t normal = m->ext(S::GLSL_Ldexp, t_float, {full, power});
			return select_type(t_float, ieq(exponent, c(0)), denormal, normal);
		}
	}
	return as_float(raw);
}

GPUShaderTranslator::Bytes GPUShaderTranslator::depth_encode(uint32_t format, uint32_t z) {
	uint32_t count = GPUDepthLayout::depth_bytes(format);
	uint32_t raw;
	// max(0.0, min((double)z, 1.0)): NaN gives 0
	uint32_t clamped = select_type(t_float, m->op(S::OpFOrdLessThan, t_bool, {cf(1.0f), z}), cf(1.0f), z);
	clamped = select_type(t_float, m->op(S::OpFOrdLessThan, t_bool, {cf(0.0f), clamped}), clamped, cf(0.0f));
	uint32_t unorm = to_double(clamped);
	auto round = [&](double scale) {
		uint32_t scaled = m->op(S::OpFAdd, t_double, {m->op(S::OpFMul, t_double, {unorm, cd(scale)}), cd(0.5)});
		return m->op(S::OpConvertFToU, t_uint, {m->ext(S::GLSL_Floor, t_double, {scaled})});
	};
	switch (format) {
		case DEPTH_16:
			raw = round(65535.0);
			break;
		case DEPTH_X8_24:
		case DEPTH_8_24:
			raw = round(16777215.0);
			break;
		case DEPTH_X8_24_FLOAT:
		case DEPTH_8_24_FLOAT: {
			// frexp exponent + 14 from the float bits; the mantissa
			// (0.5 - 1) * 2^21 + 0.5 rounded down is (mant24 + 4) >> 3
			uint32_t zbits = as_uint(clamped);
			uint32_t exponent = m->op(S::OpISub, t_int, {m->op(S::OpBitcast, t_int, {m->op(S::OpShiftRightLogical, t_uint, {zbits, c(23)})}), m->const_int(112)});
			uint32_t small = round(17179869184.0); // 2^34
			uint32_t mant24 = m->op(S::OpBitwiseOr, t_uint, {m->op(S::OpBitwiseAnd, t_uint, {zbits, c(0x7FFFFF)}), c(0x800000)});
			uint32_t mantissa = m->op(S::OpISub, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {m->op(S::OpIAdd, t_uint, {mant24, c(4)}), c(3)}), c(0x100000)});
			uint32_t carry = ieq(mantissa, c(0x100000));
			mantissa = select(carry, c(0), mantissa);
			uint32_t exp = select(carry, m->op(S::OpIAdd, t_uint, {as_uint(exponent), c(1)}), as_uint(exponent));
			uint32_t normal = m->op(S::OpBitwiseOr, t_uint, {mantissa, m->op(S::OpShiftLeftLogical, t_uint, {exp, c(20)})});
			raw = select(m->op(S::OpSLessThanEqual, t_bool, {exponent, m->const_int(0)}), small, normal);
			raw = select(ieq(zbits, c(0)), c(0), raw);
			break;
		}
		default:
			raw = as_uint(z);
			break;
	}
	Bytes bytes;
	for (uint32_t i = 0; i < count; i++) {
		uint32_t shifted = m->op(S::OpShiftRightLogical, t_uint, {raw, c(i * 8)});
		bytes.push_back(m->op(S::OpBitwiseAnd, t_uint, {shifted, c(0xFF)}));
	}
	return bytes;
}

// Stencil operations of DB_DEPTH_CONTROL, like stencil_op of gpurender.cpp
uint32_t GPUShaderTranslator::stencil_op(uint32_t op, uint32_t value, uint32_t ref) {
	switch (op) {
		case 1: return c(0);
		case 2: return ref;
		case 3: return select(ieq(value, c(0xFF)), value, m->op(S::OpIAdd, t_uint, {value, c(1)}));
		case 4: return select(ieq(value, c(0)), value, m->op(S::OpISub, t_uint, {value, c(1)}));
		case 5: return m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpNot, t_uint, {value}), c(0xFF)});
		case 6: return m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpIAdd, t_uint, {value, c(1)}), c(0xFF)});
		case 7: return m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpISub, t_uint, {value, c(1)}), c(0xFF)});
	}
	return value;
}

// GPURenderer::depth_test; returns the bool result
uint32_t GPUShaderTranslator::depth_test(const Pixel &pixel, uint32_t sample, uint32_t z) {
	const Config &cfg = *config;
	if (!cfg.depth_enabled) return m->const_bool(true);

	uint32_t result = m->local(p_bool_function);
	store(result, m->const_bool(true));
	begin_if(inside(DD_DEPTH_INFO, pixel));

	uint32_t index = m->op(S::OpIMul, t_uint, {surface_index(DD_DEPTH_INFO, pixel, sample), c(2)});
	uint32_t depth_offset = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {v_depth_offsets, c(0), index}));
	uint32_t stencil_offset = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {v_depth_offsets, c(0),
		m->op(S::OpIAdd, t_uint, {index, c(1)})}));
	uint32_t depth_bytes = GPUDepthLayout::depth_bytes(cfg.depth_format);
	Bytes old_depth = load_bytes(v_depth_data, depth_offset, depth_bytes);
	uint32_t stored = depth_decode(cfg.depth_format, old_depth);

	// Stencil test first, then the depth test; the stencil operation depends
	// on both results
	uint32_t has_stencil = m->op(S::OpINotEqual, t_bool, {stencil_offset, c(NO_STENCIL)});
	if (cfg.stencil_clear) {
		begin_if(has_stencil);
		Bytes old_stencil = load_bytes(v_depth_data, stencil_offset, 1);
		Bytes clear = {m->op(S::OpBitwiseAnd, t_uint, {data(c(DD_STENCIL_CLEAR)), c(0xFF)})};
		store_bytes(v_depth_data, stencil_offset, old_stencil, clear);
		end_if();
	}
	bool stencil = cfg.stencil && !cfg.stencil_clear;

	// The face: back faces use the _BF fields with BACKFACE_ENABLE
	uint32_t use_back = cfg.backface ? lnot(pixel.front) : m->const_bool(false);
	uint32_t ref = select(use_back, data(c(DD_STENCIL + 3)), data(c(DD_STENCIL)));
	uint32_t mask = select(use_back, data(c(DD_STENCIL + 4)), data(c(DD_STENCIL + 1)));
	uint32_t write_mask = select(use_back, data(c(DD_STENCIL + 5)), data(c(DD_STENCIL + 2)));

	// op: 0 = keep (no stencil), 1 = fail, 2 = zfail, 3 = zpass
	uint32_t passed = m->const_bool(true);
	uint32_t op = c(0);
	uint32_t old_stencil = c(0);
	if (stencil) {
		Bytes bytes = load_bytes(v_depth_data, select(has_stencil, stencil_offset, c(0)), 1);
		old_stencil = select(has_stencil, bytes[0], c(0));
		uint32_t a = m->op(S::OpConvertUToF, t_float, {m->op(S::OpBitwiseAnd, t_uint, {ref, mask})});
		uint32_t b = m->op(S::OpConvertUToF, t_float, {m->op(S::OpBitwiseAnd, t_uint, {old_stencil, mask})});
		uint32_t fail_front = lnot(float_compare(cfg.stencil_func[0], a, b));
		uint32_t fail_back = lnot(float_compare(cfg.stencil_func[1], a, b));
		uint32_t fail = land(has_stencil, m->op(S::OpSelect, t_bool, {use_back, fail_back, fail_front}));
		op = select(fail, c(1), op);
		passed = lnot(fail);
	}

	if (cfg.depth_clamp) {
		uint32_t zmin = data_float(c(DD_ZMIN)), zmax = data_float(c(DD_ZMAX));
		z = float_max(zmin, float_min(z, zmax));
	}
	if (cfg.depth_clear) z = data_float(c(DD_DEPTH_CLEAR));
	// The incoming z is compared in the precision of the depth format
	Bytes encoded = depth_encode(cfg.depth_format, z);
	if (!cfg.depth_clear && cfg.depth_test) {
		uint32_t quantized = depth_decode(cfg.depth_format, encoded);
		uint32_t zfail = land(passed, lnot(float_compare(cfg.depth_func, quantized, stored)));
		op = select(zfail, c(2), op);
		passed = land(passed, lnot(zfail));
	}
	op = select(passed, c(3), op);

	if (stencil) {
		begin_if(has_stencil);
		auto face_value = [&](int face) {
			uint32_t fail = stencil_op(cfg.stencil_fail[face], old_stencil, ref);
			uint32_t zfail = stencil_op(cfg.stencil_zfail[face], old_stencil, ref);
			uint32_t zpass = stencil_op(cfg.stencil_zpass[face], old_stencil, ref);
			return select(ieq(op, c(1)), fail, select(ieq(op, c(2)), zfail, select(ieq(op, c(3)), zpass, old_stencil)));
		};
		uint32_t value = cfg.backface ? select(use_back, face_value(1), face_value(0)) : face_value(0);
		value = m->op(S::OpBitwiseOr, t_uint, {
			m->op(S::OpBitwiseAnd, t_uint, {value, write_mask}),
			m->op(S::OpBitwiseAnd, t_uint, {old_stencil, m->op(S::OpNot, t_uint, {write_mask})})
		});
		value = m->op(S::OpBitwiseAnd, t_uint, {value, c(0xFF)});
		store_bytes(v_depth_data, stencil_offset, Bytes{old_stencil}, Bytes{value});
		end_if();
	}

	store(result, passed);
	if ((cfg.depth_test && cfg.depth_write) || cfg.depth_clear) {
		begin_if(passed);
		store_bytes(v_depth_data, depth_offset, old_depth, encoded);
		end_if();
	}
	end_if();
	return load(t_bool, result);
}

// One sample of a target in shader order (RGBA), GPURenderer::read_target
void GPUShaderTranslator::read_target(uint32_t index, const Pixel &pixel, uint32_t sample, uint32_t *rgba) {
	const TargetConfig &target = config->targets[index];
	uint32_t info = DD_TARGETS + index * 4;
	uint32_t offset = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {v_color_offsets[index], c(0),
		surface_index(info, pixel, sample)}));
	Bytes bytes = swap_bytes(load_bytes(v_color[index], offset, target.bpp / 8), target.endian);
	uint32_t mem[4];
	if (!decode_element(target, bytes, mem)) {
		for (int k = 0; k < 4; k++) mem[k] = c(0);
	}
	for (int k = 0; k < 4; k++) rgba[COMP_SWAP[target.comp_swap][k]] = mem[k];
}

// GPURenderer::write_target and the blend functions of gpurender.cpp
void GPUShaderTranslator::write_target(uint32_t index, const Pixel &pixel, uint32_t sample, const uint32_t *color) {
	const TargetConfig &target = config->targets[index];
	uint32_t info = DD_TARGETS + index * 4;
	begin_if(inside(info, pixel));

	uint32_t offset = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {v_color_offsets[index], c(0),
		surface_index(info, pixel, sample)}));
	uint32_t bytes = target.bpp / 8;
	const int *swap = COMP_SWAP[target.comp_swap];
	if (target.comp_swap && bytes < 4) {
		warn(0x09000000 | target.format, "component swap of a small color format [V]");
	}

	bool integer = target_num_format(target) == GPUTextureUnit::NUM_INT;
	bool blend = target.blend && !integer;
	bool read = blend || target.mask != 0xF || target.rop3 != 0xCC;
	Bytes old_data(bytes, c(0)), memory = load_bytes(v_color[index], offset, bytes);
	uint32_t old[4] = {c(0), c(0), c(0), c(0)};
	if (read) {
		old_data = swap_bytes(memory, target.endian);
		if (!decode_element(target, old_data, old)) {
			for (int k = 0; k < 4; k++) old[k] = c(0);
		}
	}

	uint32_t out_rgba[4];
	if (blend) {
		uint32_t dst_rgba[4];
		for (int k = 0; k < 4; k++) dst_rgba[swap[k]] = old[k];
		// The blend constant is clamped to the range of a normalized target
		uint32_t component_bits[4];
		bool is_float = true;
		GPUTextureUnit::format_components(target.format, component_bits, &is_float);
		bool clamp = !is_float && target_num_format(target) == GPUTextureUnit::NUM_NORM;
		bool sign = target_signed(target);
		uint32_t s[4], d[4], k[4];
		for (int i = 0; i < 4; i++) {
			s[i] = as_float(color[i]);
			d[i] = as_float(dst_rgba[i]);
			k[i] = data_float(c(DD_BLEND_CONSTANT + i));
			if (clamp) k[i] = float_max(cf(sign ? -1.0f : 0.0f), float_min(k[i], cf(1.0f)));
		}
		uint32_t b = target.blend_control;
		uint32_t color_src = b & 0x1F, color_func = (b >> 5) & 7, color_dst = (b >> 8) & 0x1F;
		uint32_t alpha_src = color_src, alpha_func = color_func, alpha_dst = color_dst;
		if ((b >> 29) & 1) {
			alpha_src = (b >> 16) & 0x1F;
			alpha_func = (b >> 21) & 7;
			alpha_dst = (b >> 24) & 0x1F;
		}
		auto one_minus = [&](uint32_t x) { return fsub(cf(1.0f), x); };
		auto factor = [&](uint32_t f, int i) -> uint32_t {
			switch (f) {
				case 0: return cf(0.0f);
				case 1: return cf(1.0f);
				case 2: return s[i];
				case 3: return one_minus(s[i]);
				case 4: return s[3];
				case 5: return one_minus(s[3]);
				case 6: return d[3];
				case 7: return one_minus(d[3]);
				case 8: return d[i];
				case 9: return one_minus(d[i]);
				case 10: return i == 3 ? cf(1.0f) : float_min(s[3], one_minus(d[3]));
				case 11: return s[3];
				case 12: return one_minus(s[3]);
				case 13: return k[i];
				case 14: return one_minus(k[i]);
				case 19: return k[3];
				case 20: return one_minus(k[3]);
			}
			return cf(1.0f);
		};
		for (int i = 0; i < 4; i++) {
			uint32_t fs = i == 3 ? alpha_src : color_src;
			uint32_t fd = i == 3 ? alpha_dst : color_dst;
			uint32_t fn = i == 3 ? alpha_func : color_func;
			if ((fs >= 15 && fs <= 18) || (fd >= 15 && fd <= 18)) {
				warn(0x0C000000, "dual source blending not implemented");
			}
			uint32_t a = s[i], bb = d[i];
			if (fn <= 1 || fn == 4) {
				uint32_t src_factor = factor(fs, i);
				uint32_t dst_factor = fd == 11 || fd == 12 ? cf(0.0f) : factor(fd, i);
				if (fs == 11 || fs == 12) dst_factor = one_minus(src_factor);
				a = fmul(a, src_factor);
				bb = fmul(bb, dst_factor);
			}
			uint32_t result;
			switch (fn) {
				case 1: result = fsub(a, bb); break;
				case 2: result = float_min(a, bb); break;
				case 3: result = float_max(a, bb); break;
				case 4: result = fsub(bb, a); break;
				default: result = fadd(a, bb); break;
			}
			out_rgba[i] = as_uint(result);
		}
	}
	else {
		for (int i = 0; i < 4; i++) out_rgba[i] = color[i];
	}

	uint32_t out[4];
	for (int i = 0; i < 4; i++) out[i] = out_rgba[swap[i]];

	Bytes data_bytes;
	if (encode_element(target, out, blend, data_bytes)) {
		if (read) {
			// ROP3 on the bits of the element, after blending: bit i of the
			// code is the result for source bit (i >> 1) & 1 and destination
			// bit i & 1
			if (target.rop3 != 0xCC) {
				for (uint32_t i = 0; i < bytes; i++) {
					uint32_t src = data_bytes[i], dst = old_data[i];
					uint32_t not_src = m->op(S::OpBitwiseXor, t_uint, {src, c(0xFF)});
					uint32_t not_dst = m->op(S::OpBitwiseXor, t_uint, {dst, c(0xFF)});
					uint32_t result = c(0);
					for (int k = 0; k < 4; k++) {
						if ((target.rop3 >> k) & 1) {
							uint32_t term = m->op(S::OpBitwiseAnd, t_uint, {k & 2 ? src : not_src, k & 1 ? dst : not_dst});
							result = m->op(S::OpBitwiseOr, t_uint, {result, term});
						}
					}
					data_bytes[i] = result;
				}
			}
			// Components without their write mask bit keep their bits
			uint32_t component_bits[4];
			bool is_float;
			if (target.mask != 0xF && GPUTextureUnit::format_components(target.format, component_bits, &is_float)) {
				std::vector<uint8_t> keep(bytes, 0);
				uint32_t pos = 0;
				for (int k = 0; k < 4 && component_bits[k]; k++) {
					if (!((target.mask >> swap[k]) & 1)) {
						for (uint32_t b = pos; b < pos + component_bits[k]; b++) keep[b / 8] |= 1 << (b & 7);
					}
					pos += component_bits[k];
				}
				for (uint32_t i = 0; i < bytes; i++) {
					if (!keep[i]) continue;
					data_bytes[i] = m->op(S::OpBitwiseOr, t_uint, {
						m->op(S::OpBitwiseAnd, t_uint, {data_bytes[i], c(~keep[i] & 0xFF)}),
						m->op(S::OpBitwiseAnd, t_uint, {old_data[i], c(keep[i])})
					});
				}
			}
		}
		store_bytes(v_color[index], offset, memory, swap_bytes(data_bytes, target.endian));
	}
	end_if();
}

// GPURenderer::copy_depth: the depth element (and stencil) of sample 0 into
// color target 0
void GPUShaderTranslator::copy_depth(const Pixel &pixel) {
	const Config &cfg = *config;
	const TargetConfig &target = cfg.targets[0];
	if (!target.enabled) return;
	begin_if(land(inside(DD_DEPTH_INFO, pixel), inside(DD_TARGETS, pixel)));

	uint32_t index = m->op(S::OpIMul, t_uint, {surface_index(DD_DEPTH_INFO, pixel, c(0)), c(2)});
	uint32_t depth_offset = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {v_depth_offsets, c(0), index}));
	uint32_t stencil_offset = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {v_depth_offsets, c(0),
		m->op(S::OpIAdd, t_uint, {index, c(1)})}));
	uint32_t depth_bytes = GPUDepthLayout::depth_bytes(cfg.depth_format);
	Bytes data_bytes(8, c(0));
	Bytes depth = load_bytes(v_depth_data, depth_offset, depth_bytes);
	for (uint32_t i = 0; i < depth_bytes; i++) data_bytes[i] = depth[i];
	uint32_t has_stencil = m->op(S::OpINotEqual, t_bool, {stencil_offset, c(NO_STENCIL)});
	Bytes stencil = load_bytes(v_depth_data, select(has_stencil, stencil_offset, c(0)), 1);
	uint32_t stencil_value = select(has_stencil, stencil[0], c(0));
	if (cfg.depth_format == DEPTH_X24_8_32_FLOAT) data_bytes[4] = stencil_value;
	else if (depth_bytes == 3) data_bytes[3] = stencil_value;

	uint32_t bytes = std::min<uint32_t>(target.bpp / 8, 8);
	data_bytes.resize(bytes);
	uint32_t offset = load(t_uint, m->op(S::OpAccessChain, p_uint_buffer, {v_color_offsets[0], c(0),
		surface_index(DD_TARGETS, pixel, c(0))}));
	Bytes memory = load_bytes(v_color[0], offset, bytes);
	store_bytes(v_color[0], offset, memory, swap_bytes(data_bytes, target.endian));
	end_if();
}

// GPURenderer::resolve_pixel: the samples of target 0 averaged into target 1
void GPUShaderTranslator::resolve_pixel(const Pixel &pixel) {
	if (!config->targets[0].enabled || !config->targets[1].enabled) return;
	begin_if(inside(DD_TARGETS, pixel));
	uint32_t samples = data(c(DD_TARGETS + 2));
	uint32_t p_float_function = m->type_pointer(S::STORAGE_FUNCTION, t_float);
	uint32_t sum[4];
	for (int k = 0; k < 4; k++) {
		sum[k] = m->local(p_float_function);
		store(sum[k], cf(0.0f));
	}
	for (uint32_t s = 0; s < 8; s++) {
		begin_if(m->op(S::OpULessThan, t_bool, {c(s), samples}));
		uint32_t v[4];
		read_target(0, pixel, c(s), v);
		for (int k = 0; k < 4; k++) store(sum[k], fadd(load(t_float, sum[k]), as_float(v[k])));
		end_if();
	}
	uint32_t count = m->op(S::OpConvertUToF, t_float, {samples});
	uint32_t color[4];
	for (int k = 0; k < 4; k++) color[k] = as_uint(div_float(load(t_float, sum[k]), count));
	write_target(1, pixel, c(0), color);
	end_if();
}

// GPURenderer::alpha_to_mask
uint32_t GPUShaderTranslator::alpha_to_mask(const Pixel &pixel, uint32_t alpha) {
	uint32_t quad = m->op(S::OpIAdd, t_uint, {m->op(S::OpBitwiseAnd, t_uint, {pixel.x, c(1)}),
		m->op(S::OpShiftLeftLogical, t_uint, {m->op(S::OpBitwiseAnd, t_uint, {pixel.y, c(1)}), c(1)})});
	uint32_t shift = m->op(S::OpShiftLeftLogical, t_uint, {quad, c(1)});
	uint32_t offset = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {data(c(DD_A2M_OFFSETS)), shift}), c(3)});
	uint32_t samples = config->samples;
	uint32_t count = fmul(alpha, cf((float)samples));
	count = fadd(count, fmul(m->op(S::OpConvertUToF, t_float, {offset}), cf(0.25f)));
	count = fadd(count, cf(config->alpha_to_mask_round ? 0.125f : 0.0f));
	uint32_t covered = m->ext(S::GLSL_UMin, t_uint, {float_to_uint(count), c(samples)});
	uint32_t mask = m->op(S::OpISub, t_uint, {m->op(S::OpShiftLeftLogical, t_uint, {c(1), covered}), c(1)});
	return select(m->op(S::OpFOrdGreaterThanEqual, t_bool, {count, cf(1.0f)}), mask, c(0));
}


// Storage buffers of the surfaces
void GPUShaderTranslator::declare_surfaces() {
	uint32_t t_words = m->type_runtime_array(t_uint);
	m->decorate(t_words, S::DECORATION_ARRAY_STRIDE, {4});
	uint32_t t_readonly = m->type_struct({t_words}); // the draw data block, NonWritable
	t_readonly_block = t_readonly;
	for (uint32_t i = 0; i < 16; i++) v_texels[i] = 0;
	uint32_t t_writable = m->type_struct_new({t_words});
	m->decorate(t_writable, S::DECORATION_BLOCK);
	m->member_decorate(t_writable, 0, S::DECORATION_OFFSET, {0});

	auto buffer = [&](bool writable, uint32_t binding) {
		uint32_t type = writable ? t_writable : t_readonly;
		uint32_t v = m->variable(m->type_pointer(S::STORAGE_BUFFER, type), S::STORAGE_BUFFER);
		m->decorate(v, S::DECORATION_DESCRIPTOR_SET, {0});
		m->decorate(v, S::DECORATION_BINDING, {binding});
		if (writable) m->decorate(v, S::DECORATION_COHERENT);
		return v;
	};
	for (uint32_t i = 0; i < 8; i++) {
		v_color[i] = v_color_offsets[i] = 0;
		if (!config->targets[i].enabled) continue;
		v_color[i] = buffer(true, BINDING_COLOR + i);
		v_color_offsets[i] = buffer(false, BINDING_COLOR_OFFSETS + i);
	}
	v_depth_data = v_depth_offsets = 0;
	if (config->depth_enabled) {
		v_depth_data = buffer(true, BINDING_DEPTH);
		v_depth_offsets = buffer(false, BINDING_DEPTH_OFFSETS);
	}
	v_counters = config->zpass ? buffer(true, BINDING_COUNTERS) : 0;
}


void GPUShaderTranslator::translate_pixel_shader(std::vector<uint32_t> *spirv) {
	const Config &cfg = *config;
	std::unique_ptr<SPIRVModule> module(new SPIRVModule());
	m = module.get();
	m->extension("SPV_EXT_fragment_shader_interlock");
	m->extension("SPV_KHR_float_controls");
	begin_module(true);
	m->capability(CAPABILITY_PIXEL_INTERLOCK);
	m->capability(CAPABILITY_SIGNED_ZERO_INF_NAN_PRESERVE);
	declare_surfaces();

	bool depth_copy = cfg.depth_enabled && cfg.depth_copy;
	bool resolve = cfg.special_op == GPURenderState::SPECIAL_RESOLVE_BOX;
	bool expand = cfg.special_op == GPURenderState::SPECIAL_EXPAND_SAMPLES;
	bool shade = !depth_copy && !resolve && !expand;
	// A pixel shader with derivatives runs in the pixels that are not
	// covered as well (helper pixels of the quad), like GPURenderer
	bool quads = shade && uses_derivatives(reg(SQ_PGM_START_PS) << 8);
	if (quads) {
		m->capability(CAPABILITY_GROUP_NON_UNIFORM);
		m->capability(CAPABILITY_GROUP_NON_UNIFORM_QUAD);
		quad_derivatives = true;
	}
	uint32_t guest = shade ? translate_program(reg(SQ_PGM_START_PS) << 8, TYPE_PIXEL) : 0;

	uint32_t p_in_vec4 = m->type_pointer(S::STORAGE_INPUT, t_vec4);
	uint32_t v_frag_coord = m->variable(p_in_vec4, S::STORAGE_INPUT);
	m->decorate(v_frag_coord, S::DECORATION_BUILTIN, {S::BUILTIN_FRAG_COORD});
	uint32_t v_triangle = m->variable(m->type_pointer(S::STORAGE_INPUT, t_uint), S::STORAGE_INPUT);
	m->decorate(v_triangle, S::DECORATION_LOCATION, {0});
	m->decorate(v_triangle, S::DECORATION_FLAT);
	std::vector<uint32_t> interface = {v_frag_coord, v_triangle};

	uint32_t main = m->begin_function(t_void, t_fn_void);
	init_state();
	uint32_t v_alive = m->local(p_bool_function);
	uint32_t v_coverage = m->local(p_uint_function);

	// The triangle record and the pixel
	uint32_t record = m->op(S::OpIAdd, t_uint, {data(c(DD_TRIANGLES)),
		m->op(S::OpIMul, t_uint, {load(t_uint, v_triangle), data(c(DD_RECORD_SIZE))})});
	auto rec = [&](uint32_t offset) { return m->op(S::OpIAdd, t_uint, {record, c(offset)}); };
	auto to_int64 = [&](uint32_t value) { return m->op(S::OpSConvert, t_int64, {m->op(S::OpBitcast, t_int, {value})}); };
	uint32_t frag = load(t_vec4, v_frag_coord);
	Pixel pixel;
	pixel.x = m->op(S::OpConvertFToU, t_uint, {m->op(S::OpCompositeExtract, t_float, {frag, 0})});
	pixel.y = m->op(S::OpConvertFToU, t_uint, {m->op(S::OpCompositeExtract, t_float, {frag, 1})});
	uint32_t flags = data(rec(TR_FLAGS));
	pixel.front = bit(flags, c(3));
	uint32_t affine = bit(flags, c(4));

	// Edge functions on the subpixel grid, like GPURenderer::rasterize_triangle
	uint32_t scale = to_int64(data(rec(TR_SCALE)));
	uint32_t center = to_int64(data(rec(TR_CENTER)));
	uint32_t px = m->op(S::OpIAdd, t_int64, {m->op(S::OpIMul, t_int64, {to_int64(pixel.x), scale}), center});
	uint32_t py = m->op(S::OpIAdd, t_int64, {m->op(S::OpIMul, t_int64, {to_int64(pixel.y), scale}), center});
	uint32_t ea[3], eb[3], w[3];
	uint32_t inclusive[3];
	for (int i = 0; i < 3; i++) {
		ea[i] = data_int64(rec(TR_EDGES + i * 6));
		eb[i] = data_int64(rec(TR_EDGES + i * 6 + 2));
		uint32_t ec = data_int64(rec(TR_EDGES + i * 6 + 4));
		w[i] = m->op(S::OpIAdd, t_int64, {m->op(S::OpIAdd, t_int64, {
			m->op(S::OpIMul, t_int64, {ea[i], px}), m->op(S::OpIMul, t_int64, {eb[i], py})}), ec});
		inclusive[i] = bit(flags, c(i));
	}
	uint32_t samples = std::max<uint32_t>(cfg.samples, 1);
	uint32_t sample_w[8][3];
	uint32_t coverage = c(0);
	for (uint32_t s = 0; s < samples; s++) {
		uint32_t sdx = 0, sdy = 0;
		if (samples > 1) {
			sdx = to_int64(data(c(DD_SAMPLE_D + s * 2)));
			sdy = to_int64(data(c(DD_SAMPLE_D + s * 2 + 1)));
		}
		uint32_t in = m->const_bool(true);
		for (int i = 0; i < 3; i++) {
			uint32_t ws = w[i];
			if (samples > 1) {
				ws = m->op(S::OpIAdd, t_int64, {m->op(S::OpIAdd, t_int64, {ws,
					m->op(S::OpIMul, t_int64, {ea[i], sdx})}), m->op(S::OpIMul, t_int64, {eb[i], sdy})});
			}
			sample_w[s][i] = ws;
			uint32_t zero = m->const_int64(0);
			uint32_t edge = lor(m->op(S::OpSGreaterThan, t_bool, {ws, zero}),
				land(m->op(S::OpIEqual, t_bool, {ws, zero}), inclusive[i]));
			in = land(in, edge);
		}
		coverage = m->op(S::OpBitwiseOr, t_uint, {coverage, select(in, c(1 << s), c(0))});
	}
	uint32_t quad = m->op(S::OpIAdd, t_uint, {m->op(S::OpBitwiseAnd, t_uint, {pixel.x, c(1)}),
		m->op(S::OpShiftLeftLogical, t_uint, {m->op(S::OpBitwiseAnd, t_uint, {pixel.y, c(1)}), c(1)})});
	coverage = m->op(S::OpBitwiseAnd, t_uint, {coverage, data(m->op(S::OpIAdd, t_uint, {c(DD_AA_MASK), quad}))});
	store(v_coverage, coverage);
	store(v_alive, m->op(S::OpINotEqual, t_bool, {coverage, c(0)}));

	// Vertex values
	uint32_t inputs = cfg.ps_input_count;
	uint32_t vertex_size = TR_VERTEX_HEADER + 4 * inputs;
	auto vertex = [&](int k, uint32_t offset) { return rec(TR_VERTICES + k * vertex_size + offset); };
	uint32_t vz[3], inv_w[3];
	for (int k = 0; k < 3; k++) {
		vz[k] = data_float(vertex(k, 0));
		inv_w[k] = data_float(vertex(k, 1));
	}
	uint32_t area = m->op(S::OpConvertSToF, t_double, {data_int64(rec(TR_AREA))});
	uint32_t inv_area = m->op(S::OpFDiv, t_double, {cd(1), area});
	uint32_t z_offset = data_float(rec(TR_Z_OFFSET));
	uint32_t weight_linear[3], wd[3], bary_linear[3];
	for (int i = 0; i < 3; i++) {
		wd[i] = m->op(S::OpConvertSToF, t_double, {w[i]});
		weight_linear[i] = div_double(wd[i], area, inv_area);
		bary_linear[i] = to_float(weight_linear[i]);
	}
	// Plane equation form: a constant z (a clear value) stays exact
	uint32_t z = fadd(fadd(vz[0], fmul(bary_linear[1], fsub(vz[1], vz[0]))), fmul(bary_linear[2], fsub(vz[2], vz[0])));
	z = fadd(z, z_offset);
	uint32_t sample_z[8];
	sample_z[0] = z;
	for (uint32_t s = 0; s < samples && samples > 1; s++) {
		uint32_t b1 = to_float(div_double(m->op(S::OpConvertSToF, t_double, {sample_w[s][1]}), area, inv_area));
		uint32_t b2 = to_float(div_double(m->op(S::OpConvertSToF, t_double, {sample_w[s][2]}), area, inv_area));
		sample_z[s] = fadd(fadd(fadd(vz[0], fmul(b1, fsub(vz[1], vz[0]))), fmul(b2, fsub(vz[2], vz[0]))), z_offset);
	}

	if (shade) {
		if (!quads) begin_if(load(t_bool, v_alive));

		// Perspective weights of the position w (float) and of the
		// parameters (double), like GPURenderer::rasterize_triangle
		uint32_t bary[3];
		uint32_t sum = cf(0.0f);
		for (int i = 0; i < 3; i++) {
			bary[i] = fmul(bary_linear[i], inv_w[i]);
			sum = fadd(sum, bary[i]);
		}
		uint32_t sum_valid = m->op(S::OpFUnordNotEqual, t_bool, {sum, cf(0.0f)});
		for (int i = 0; i < 3; i++) bary[i] = select_type(t_float, sum_valid, div_float(bary[i], sum), bary_linear[i]);

		uint32_t weight[3];
		uint32_t total = cd(0.0);
		for (int i = 0; i < 3; i++) {
			uint32_t perspective = m->op(S::OpFMul, t_double, {wd[i], to_double(inv_w[i])});
			weight[i] = select_type(t_double, affine, weight_linear[i], perspective);
			total = m->op(S::OpFAdd, t_double, {total, weight[i]});
		}
		uint32_t total_valid = m->op(S::OpFUnordNotEqual, t_bool, {total, cd(0.0)});
		uint32_t inv_total = m->op(S::OpFDiv, t_double, {cd(1), total});
		for (int i = 0; i < 3; i++) {
			uint32_t normalized = select_type(t_double, total_valid, div_double(weight[i], total, inv_total), weight_linear[i]);
			weight[i] = select_type(t_double, affine, weight[i], normalized);
		}

		// Interpolated inputs (GPURenderer::shade_pixel): flat from the
		// provoking vertex, else rounded down to 12 fractional bits
		uint32_t defaults = data(rec(TR_DEFAULT));
		for (uint32_t i = 0; i < inputs; i++) {
			uint32_t cntl = cfg.ps_input_cntl[i];
			uint32_t value[4];
			if ((cntl >> 10) & 1) {
				for (int k = 0; k < 4; k++) value[k] = data(vertex(3, TR_VERTEX_HEADER + i * 4 + k));
			}
			else {
				const uint32_t *b = (cntl >> 12) & 1 ? weight_linear : weight;
				for (int k = 0; k < 4; k++) {
					uint32_t v = cd(0.0);
					for (int n = 0; n < 3; n++) {
						uint32_t param = to_double(data_float(vertex(n, TR_VERTEX_HEADER + i * 4 + k)));
						v = m->op(S::OpFAdd, t_double, {v, m->op(S::OpFMul, t_double, {b[n], param})});
					}
					v = m->ext(S::GLSL_Floor, t_double, {m->op(S::OpFMul, t_double, {v, cd(4096.0)})});
					value[k] = as_uint(to_float(m->op(S::OpFMul, t_double, {v, cd(1.0 / 4096.0)})));
				}
			}
			uint32_t def = (cntl >> 8) & 3;
			uint32_t xyz = c(def >= 2 ? FLOAT_ONE : 0);
			uint32_t def_value[4] = {xyz, xyz, xyz, c(def & 1 ? FLOAT_ONE : 0)};
			uint32_t is_default = bit(defaults, c(i));
			for (int k = 0; k < 4; k++) value[k] = select(is_default, def_value[k], value[k]);
			store(gpr_pointer(c(i), -1), m->op(S::OpCompositeConstruct, t_uvec4, {value[0], value[1], value[2], value[3]}));
		}
		if (cfg.ps_position) {
			uint32_t center_offset = data_float(c(DD_PIXEL_CENTER));
			uint32_t x = fadd(m->op(S::OpConvertUToF, t_float, {pixel.x}), center_offset);
			uint32_t y = fadd(m->op(S::OpConvertUToF, t_float, {pixel.y}), center_offset);
			uint32_t wpos = fadd(fadd(fmul(bary[0], inv_w[0]), fmul(bary[1], inv_w[1])), fmul(bary[2], inv_w[2]));
			store(gpr_pointer(c(cfg.ps_position_gpr), -1), m->op(S::OpCompositeConstruct, t_uvec4, {
				as_uint(x), as_uint(y), as_uint(z), as_uint(wpos)}));
		}
		if (cfg.ps_face) {
			// [V] front facing: 1.0 (or all bits set) / back facing: 0
			uint32_t value = select(pixel.front, c(cfg.ps_face_all_bits ? 0xFFFFFFFF : FLOAT_ONE), c(0));
			store(gpr_pointer(c(cfg.ps_face_gpr), cfg.ps_face_chan), value);
		}

		m->op(S::OpFunctionCall, t_void, {guest});

		uint32_t alive = lnot(load(t_bool, v_killed));
		if (quads) alive = land(load(t_bool, v_alive), alive);
		uint32_t pixel_mask = load(t_uint, v_pixel_mask);
		uint32_t exported0 = m->op(S::OpINotEqual, t_bool, {m->op(S::OpBitwiseAnd, t_uint, {pixel_mask, c(1)}), c(0)});
		uint32_t pixel0 = load(t_uvec4, m->op(S::OpAccessChain, p_uvec4_private, {v_pixel, c(0)}));
		uint32_t alpha = as_float(m->op(S::OpCompositeExtract, t_uint, {pixel0, 3}));
		if (cfg.alpha_test) {
			uint32_t pass = float_compare(cfg.alpha_func, alpha, data_float(c(DD_ALPHA_REF)));
			alive = land(alive, lor(lnot(exported0), pass));
		}
		if (cfg.alpha_to_mask) {
			uint32_t masked = m->op(S::OpBitwiseAnd, t_uint, {load(t_uint, v_coverage), alpha_to_mask(pixel, alpha)});
			uint32_t updated = select(exported0, masked, load(t_uint, v_coverage));
			store(v_coverage, updated);
			alive = land(alive, m->op(S::OpINotEqual, t_bool, {updated, c(0)}));
		}
		store(v_alive, alive);
		if (!quads) end_if();
	}

	// The color and depth blocks, in primitive order per pixel
	m->op_void(S::OpBeginInvocationInterlockEXT, {});
	begin_if(load(t_bool, v_alive));
	if (depth_copy) {
		copy_depth(pixel);
	}
	else if (resolve) {
		resolve_pixel(pixel);
	}
	else if (shade) {
		uint32_t covered = load(t_uint, v_coverage);
		uint32_t pixel_mask = load(t_uint, v_pixel_mask);
		// gl_FragDepth replaces the rasterized z before the depth test
		uint32_t shader_z = cfg.shader_z ? load(t_bool, v_depth_written) : m->const_bool(false);
		uint32_t exported_z = as_float(load(t_uint, v_depth));
		uint32_t colors[8][4];
		for (uint32_t i = 0; i < 8; i++) {
			if (!cfg.targets[i].enabled) continue;
			uint32_t value = load(t_uvec4, m->op(S::OpAccessChain, p_uvec4_private, {v_pixel, c(i)}));
			for (int k = 0; k < 4; k++) colors[i][k] = m->op(S::OpCompositeExtract, t_uint, {value, (uint32_t)k});
		}
		for (uint32_t s = 0; s < samples; s++) {
			begin_if(bit(covered, c(s)));
			uint32_t zs = cfg.shader_z ? select_type(t_float, shader_z, exported_z, sample_z[s]) : sample_z[s];
			begin_if(depth_test(pixel, c(s), zs));
			if (cfg.zpass) {
				// GPURenderer::shade_pixel: one count per sample that passes,
				// in the counter of the render backend ((x ^ y) >> 3) & 1
				uint32_t xy = m->op(S::OpBitwiseXor, t_uint, {pixel.x, pixel.y});
				uint32_t rb = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {xy, c(3)}), c(1)});
				uint32_t counter = m->op(S::OpAccessChain, p_uint_buffer, {v_counters, c(0), rb});
				m->op(S::OpAtomicIAdd, t_uint, {counter, c(SCOPE_DEVICE), c(0), c(1)});
			}
			for (uint32_t i = 0; i < 8; i++) {
				if (!cfg.targets[i].enabled) continue;
				begin_if(bit(pixel_mask, c(i)));
				write_target(i, pixel, c(s), colors[i]);
				end_if();
			}
			end_if();
			end_if();
		}
	}
	end_if();
	m->op_void(S::OpEndInvocationInterlockEXT, {});
	m->op_void(S::OpReturn, {});
	m->end_function();

	m->entry_point(S::MODEL_FRAGMENT, main, "main", interface);
	m->execution_mode(main, S::MODE_ORIGIN_UPPER_LEFT);
	m->execution_mode(main, S::MODE_PIXEL_INTERLOCK_ORDERED);
	m->execution_mode(main, S::MODE_SIGNED_ZERO_INF_NAN_PRESERVE, {32});
	m->execution_mode(main, S::MODE_SIGNED_ZERO_INF_NAN_PRESERVE, {64});
	*spirv = m->finish();
	m = nullptr;
}


// Draws the bounding box of triangle record n with vertices 6n to 6n + 5,
// in a viewport of VIEWPORT_SIZE pixels at 0, 0: the box corners are pixel
// edges, so exactly the pixels of the box are shaded
void GPUShaderTranslator::raster_vertex_shader(std::vector<uint32_t> *spirv) {
	std::unique_ptr<SPIRVModule> module(new SPIRVModule());
	m = module.get();
	m->capability(1); // Shader
	t_void = m->type_void();
	t_bool = m->type_bool();
	t_uint = m->type_uint();
	t_int = m->type_int();
	t_float = m->type_float();
	t_vec4 = m->type_vector(t_float, 4);
	t_fn_void = m->type_function(t_void);

	uint32_t t_words = m->type_runtime_array(t_uint);
	m->decorate(t_words, S::DECORATION_ARRAY_STRIDE, {4});
	uint32_t t_block = m->type_struct({t_words});
	m->decorate(t_block, S::DECORATION_BLOCK);
	m->member_decorate(t_block, 0, S::DECORATION_OFFSET, {0});
	m->member_decorate(t_block, 0, S::DECORATION_NON_WRITABLE);
	v_data = m->variable(m->type_pointer(S::STORAGE_BUFFER, t_block), S::STORAGE_BUFFER);
	m->decorate(v_data, S::DECORATION_DESCRIPTOR_SET, {0});
	m->decorate(v_data, S::DECORATION_BINDING, {BINDING_DATA});

	uint32_t v_vertex_index = m->variable(m->type_pointer(S::STORAGE_INPUT, t_int), S::STORAGE_INPUT);
	m->decorate(v_vertex_index, S::DECORATION_BUILTIN, {S::BUILTIN_VERTEX_INDEX});
	uint32_t v_position = m->variable(m->type_pointer(S::STORAGE_OUTPUT, t_vec4), S::STORAGE_OUTPUT);
	m->decorate(v_position, S::DECORATION_BUILTIN, {S::BUILTIN_POSITION});
	uint32_t v_triangle = m->variable(m->type_pointer(S::STORAGE_OUTPUT, t_uint), S::STORAGE_OUTPUT);
	m->decorate(v_triangle, S::DECORATION_LOCATION, {0});
	m->decorate(v_triangle, S::DECORATION_FLAT);

	uint32_t main = m->begin_function(t_void, t_fn_void);
	uint32_t index = as_uint(load(t_int, v_vertex_index));
	uint32_t triangle = m->op(S::OpUDiv, t_uint, {index, c(6)});
	uint32_t k = m->op(S::OpUMod, t_uint, {index, c(6)});
	// Corners 0 1 2, 0 2 3 of the box (x0, y0), (x1, y0), (x1, y1), (x0, y1)
	uint32_t corner = select(ieq(k, c(3)), c(0), select(ieq(k, c(4)), c(2), select(ieq(k, c(5)), c(3), k)));
	uint32_t record = m->op(S::OpIAdd, t_uint, {data(c(DD_TRIANGLES)), m->op(S::OpIMul, t_uint, {triangle, data(c(DD_RECORD_SIZE))})});
	auto box = [&](uint32_t i) {
		uint32_t value = m->op(S::OpBitcast, t_int, {data(m->op(S::OpIAdd, t_uint, {record, c(TR_BOX + i)}))});
		return m->op(S::OpConvertSToF, t_float, {value});
	};
	uint32_t right = lor(ieq(corner, c(1)), ieq(corner, c(2)));
	uint32_t bottom = m->op(S::OpUGreaterThanEqual, t_bool, {corner, c(2)});
	uint32_t x = select_type(t_float, right, box(2), box(0));
	uint32_t y = select_type(t_float, bottom, box(3), box(1));
	float scale = 2.0f / VIEWPORT_SIZE;
	uint32_t ndc_x = fsub(fmul(x, cf(scale)), cf(1.0f));
	uint32_t ndc_y = fsub(fmul(y, cf(scale)), cf(1.0f));
	store(v_position, m->op(S::OpCompositeConstruct, t_vec4, {ndc_x, ndc_y, cf(0.0f), cf(1.0f)}));
	store(v_triangle, triangle);
	m->op_void(S::OpReturn, {});
	m->end_function();

	m->entry_point(S::MODEL_VERTEX, main, "main", {v_vertex_index, v_position, v_triangle});
	*spirv = m->finish();
	m = nullptr;
}
