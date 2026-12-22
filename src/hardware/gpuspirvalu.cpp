#include "hardware/gpuspirv.h"

#include "common/spirv.h"

#include <cfloat>
#include <cmath>


// The float semantics of the ALU like GPUShader (gpushader.cpp, the
// reference for every function here). GPUShader computes in double; float
// operations give the same results faster where the host GPU rounds them
// correctly (addition, multiplication, Fma if host_fma) and denormals and
// NaNs are handled on the raw bits. The functions that GLSL has only for 32 bit floats
// (exp2, log2, sin, cos) are polynomials in double, close enough that the
// float results nearly always equal those of the C library.

typedef SPIRVModule S;

static const uint32_t GENERATED_NAN = 0xFFC00000;
static const double FLOAT_OVERFLOW = 340282356779733661637539395458142568448.0; // FLT_MAX + half an ULP


uint32_t GPUShaderTranslator::is_nan_bits(uint32_t value) {
	uint32_t exponent = m->op(S::OpBitwiseAnd, t_uint, {value, c(0x7F800000)});
	uint32_t mantissa = m->op(S::OpBitwiseAnd, t_uint, {value, c(0x7FFFFF)});
	return land(ieq(exponent, c(0x7F800000)), m->op(S::OpINotEqual, t_bool, {mantissa, c(0)}));
}

// input(): a denormal reads as zero with its sign
uint32_t GPUShaderTranslator::alu_input(uint32_t value) {
	uint32_t denormal = ieq(m->op(S::OpBitwiseAnd, t_uint, {value, c(0x7F800000)}), c(0));
	value = select(denormal, m->op(S::OpBitwiseAnd, t_uint, {value, c(0x80000000)}), value);
	return to_double(as_float(value));
}

uint32_t GPUShaderTranslator::alu_input_float(uint32_t value) {
	uint32_t denormal = ieq(m->op(S::OpBitwiseAnd, t_uint, {value, c(0x7F800000)}), c(0));
	return as_float(select(denormal, m->op(S::OpBitwiseAnd, t_uint, {value, c(0x80000000)}), value));
}

// result() of a value that is exact or rounded once to float
uint32_t GPUShaderTranslator::alu_result_float(uint32_t value) {
	uint32_t bits = as_uint(value);
	uint32_t denormal = ieq(m->op(S::OpBitwiseAnd, t_uint, {bits, c(0x7F800000)}), c(0));
	bits = select(denormal, m->op(S::OpBitwiseAnd, t_uint, {bits, c(0x80000000)}), bits);
	return select(m->op(S::OpIsNan, t_bool, {value}), c(GENERATED_NAN), bits);
}

// ADD: sums near the smallest normal number are exact
uint32_t GPUShaderTranslator::alu_add(uint32_t a, uint32_t b) {
	uint32_t result = alu_result_float(fadd(alu_input_float(a), alu_input_float(b)));
	return select(is_nan_bits(a), a, select(is_nan_bits(b), b, result));
}

// MUL_IEEE. A product below FLT_MIN is zero even if it rounds up to FLT_MIN,
// so that is decided on the exponents and the exact product of the mantissas.
uint32_t GPUShaderTranslator::alu_mul(uint32_t a, uint32_t b) {
	auto u = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_uint, {x, y}); };
	uint32_t result = alu_result_float(fmul(alu_input_float(a), alu_input_float(b)));
	auto exponent = [&](uint32_t x) { return u(S::OpBitwiseAnd, u(S::OpShiftRightLogical, x, c(23)), c(0xFF)); };
	auto mantissa = [&](uint32_t x) {
		return u(S::OpBitwiseOr, u(S::OpShiftLeftLogical, x, c(8)), c(0x80000000));
	};
	uint32_t sum = u(S::OpIAdd, exponent(a), exponent(b)); // FLT_MIN * 1.0 has 128
	uint32_t pair = m->op(S::OpUMulExtended, m->type_struct({t_uint, t_uint}), {mantissa(a), mantissa(b)});
	uint32_t below_two = m->op(S::OpULessThan, t_bool, {m->op(S::OpCompositeExtract, t_uint, {pair, 1}), c(0x80000000)});
	uint32_t tiny = lor(m->op(S::OpULessThan, t_bool, {sum, c(127)}), land(ieq(sum, c(127)), below_two));
	// 0 * inf is a NaN
	tiny = land(tiny, lnot(is_nan_bits(result)));
	result = select(tiny, u(S::OpBitwiseAnd, u(S::OpBitwiseXor, a, b), c(0x80000000)), result);
	return select(is_nan_bits(a), a, select(is_nan_bits(b), b, result));
}

// (a * b + c) * scale for scale 0.5, 1, 2 or 4, rounded once like add_once()
// of the interpreter. NaN operands are handled by the caller.
uint32_t GPUShaderTranslator::alu_muladd(uint32_t a, uint32_t b, uint32_t c, double scale) {
	// add_once: the product of two floats is exact in double, the sum is
	// rounded to odd
	auto exact = [&]() {
		uint32_t product = dmul(alu_input(a), alu_input(b)), addend = alu_input(c);
		uint32_t sum = dadd(product, addend);
		uint32_t part = dsub(sum, product);
		uint32_t error = dadd(dsub(product, dsub(sum, part)), dsub(addend, part)); // NaN if the sum is infinite
		uint32_t bits = m->op(S::OpBitcast, t_uint64, {sum});
		uint32_t even = ieq(m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpUConvert, t_uint, {bits}), this->c(1)}), this->c(0));
		uint32_t up = m->op(S::OpLogicalEqual, t_bool, {m->op(S::OpFOrdGreaterThan, t_bool, {error, cd(0)}),
			m->op(S::OpFOrdGreaterThan, t_bool, {sum, cd(0)})});
		uint32_t next = select_type(t_uint64, up, m->op(S::OpIAdd, t_uint64, {bits, m->const_uint64(1)}),
			m->op(S::OpISub, t_uint64, {bits, m->const_uint64(1)}));
		uint32_t inexact = m->op(S::OpFOrdNotEqual, t_bool, {error, cd(0)});
		sum = m->op(S::OpBitcast, t_double, {select_type(t_uint64, land(inexact, even), next, bits)});
		return alu_result(dmul(sum, cd(scale)));
	};
	if (!host_fma) return exact();

	uint32_t fa = alu_input_float(a), fb = alu_input_float(b);
	uint32_t fused = alu_result_float(m->ext(S::GLSL_Fma, t_float, {fa, fb, alu_input_float(c)}));
	uint32_t value = fused;
	if (scale == 0.5) value = alu_halve(value);
	if (scale >= 2) value = alu_double(value);
	if (scale >= 4) value = alu_double(value);
	if (scale != 1) value = select(is_nan_bits(fused), fused, value);

	// The range is checked after the scale and before the rounding: a sum
	// near FLT_MIN, or above the largest float with scale 0.5, needs the
	// exact way. Without a product (a or b zero) the sum is c.
	uint32_t magnitude = m->op(S::OpBitwiseAnd, t_uint, {fused, this->c(0x7FFFFFFF)});
	uint32_t near = m->op(S::OpULessThan, t_bool, {magnitude, this->c(0x02000000)}); // 2^-123
	near = land(near, lnot(lor(m->op(S::OpFOrdEqual, t_bool, {fa, cf(0)}), m->op(S::OpFOrdEqual, t_bool, {fb, cf(0)}))));
	if (scale == 0.5) near = lor(near, ieq(magnitude, this->c(0x7F800000)));
	uint32_t result = m->local(m->type_pointer(S::STORAGE_FUNCTION, t_uint));
	store(result, value);
	begin_if(near);
	store(result, exact());
	end_if();
	return load(t_uint, result);
}

// OMOD on the bits, denormals are kept: twice the value. The encoding of a
// denormal is its value, so a shift doubles it, also into the normal range.
uint32_t GPUShaderTranslator::alu_double(uint32_t value) {
	auto u = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_uint, {x, y}); };
	uint32_t magnitude = u(S::OpBitwiseAnd, value, c(0x7FFFFFFF));
	uint32_t small = m->op(S::OpULessThan, t_bool, {magnitude, c(0x00800000)});
	uint32_t next = m->ext(S::GLSL_UMin, t_uint, {u(S::OpIAdd, magnitude, c(0x00800000)), c(0x7F800000)});
	uint32_t result = select(small, u(S::OpShiftLeftLogical, magnitude, c(1)), next);
	return u(S::OpBitwiseOr, result, u(S::OpBitwiseAnd, value, c(0x80000000)));
}

// Half the value; a denormal result rounds to nearest even
uint32_t GPUShaderTranslator::alu_halve(uint32_t value) {
	auto u = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_uint, {x, y}); };
	uint32_t magnitude = u(S::OpBitwiseAnd, value, c(0x7FFFFFFF));
	uint32_t small = m->op(S::OpULessThan, t_bool, {magnitude, c(0x01000000)});
	uint32_t half = u(S::OpShiftRightLogical, magnitude, c(1));
	half = u(S::OpIAdd, half, u(S::OpBitwiseAnd, u(S::OpBitwiseAnd, magnitude, half), c(1)));
	uint32_t infinite = ieq(magnitude, c(0x7F800000));
	uint32_t result = select(small, half, select(infinite, magnitude, u(S::OpISub, magnitude, c(0x00800000))));
	return u(S::OpBitwiseOr, result, u(S::OpBitwiseAnd, value, c(0x80000000)));
}

// result(double)
uint32_t GPUShaderTranslator::alu_result(uint32_t value) {
	uint32_t bits = m->op(S::OpBitcast, t_uint64, {value});
	uint32_t negative = m->op(S::OpINotEqual, t_bool, {m->op(S::OpShiftRightLogical, t_uint64, {bits, c(63)}),
		m->const_uint64(0)});
	uint32_t magnitude = m->ext(S::GLSL_FAbs, t_double, {value});
	uint32_t rounded = as_uint(to_float(value));
	uint32_t result = select(m->op(S::OpFOrdGreaterThanEqual, t_bool, {magnitude, cd(FLOAT_OVERFLOW)}),
		select(negative, c(0xFF800000), c(0x7F800000)), rounded);
	result = select(m->op(S::OpFOrdLessThan, t_bool, {magnitude, cd(FLT_MIN)}),
		select(negative, c(0x80000000), c(0)), result);
	return select(m->op(S::OpIsNan, t_bool, {value}), c(GENERATED_NAN), result);
}

// result(a, b, double): a NaN operand is the result
uint32_t GPUShaderTranslator::alu_result2(uint32_t a, uint32_t b, uint32_t value) {
	return select(is_nan_bits(a), a, select(is_nan_bits(b), b, alu_result(value)));
}

uint32_t GPUShaderTranslator::bits_to_double(uint32_t value) {
	auto u = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_uint, {x, y}); };
	uint32_t sign = u(S::OpBitwiseAnd, value, c(0x80000000));
	uint32_t exponent = u(S::OpBitwiseAnd, u(S::OpShiftRightLogical, value, c(23)), c(0xFF));
	uint32_t mantissa = u(S::OpBitwiseAnd, value, c(0x7FFFFF));
	uint32_t special = ieq(exponent, c(0xFF));
	uint32_t wide_exponent = select(special, c(0x7FF), u(S::OpIAdd, exponent, c(1023 - 127)));
	uint32_t high = u(S::OpBitwiseOr, u(S::OpBitwiseOr, sign, u(S::OpShiftLeftLogical, wide_exponent, c(20))),
		u(S::OpShiftRightLogical, mantissa, c(3)));
	uint32_t low = u(S::OpShiftLeftLogical, mantissa, c(29));
	uint32_t bits = m->op(S::OpBitwiseOr, t_uint64, {
		m->op(S::OpShiftLeftLogical, t_uint64, {m->op(S::OpUConvert, t_uint64, {high}), c(32)}),
		m->op(S::OpUConvert, t_uint64, {low})});
	uint32_t normal = m->op(S::OpBitcast, t_double, {bits});
	// Zero and denormals: mantissa * 2^-149
	uint32_t small = dmul(m->op(S::OpConvertUToF, t_double, {mantissa}), cd(std::ldexp(1.0, -149)));
	small = select_type(t_double, ieq(sign, c(0)), small, m->op(S::OpFNegate, t_double, {small}));
	return select_type(t_double, ieq(exponent, c(0)), small, normal);
}

uint32_t GPUShaderTranslator::double_to_bits(uint32_t value) {
	uint32_t bits = m->op(S::OpBitcast, t_uint64, {value});
	uint32_t sign = m->op(S::OpUConvert, t_uint, {m->op(S::OpShiftRightLogical, t_uint64, {bits, c(32)})});
	sign = m->op(S::OpBitwiseAnd, t_uint, {sign, c(0x80000000)});
	uint32_t magnitude = m->ext(S::GLSL_FAbs, t_double, {value});
	uint32_t scaled = m->ext(S::GLSL_RoundEven, t_double, {dmul(magnitude, cd(std::ldexp(1.0, 149)))});
	uint32_t small = m->op(S::OpBitwiseOr, t_uint, {sign, m->op(S::OpConvertFToU, t_uint, {
		select_type(t_double, m->op(S::OpFOrdLessThan, t_bool, {magnitude, cd(FLT_MIN)}), scaled, cd(0))})});
	uint32_t normal = as_uint(to_float(value));
	uint32_t result = select(m->op(S::OpFOrdLessThan, t_bool, {magnitude, cd(FLT_MIN)}), small, normal);
	return select(m->op(S::OpIsNan, t_bool, {value}), c(0x7FC00000), result);
}

// The square root of the host GPU, corrected with its exact remainder like
// div_double
uint32_t GPUShaderTranslator::sqrt_double(uint32_t value) {
	auto split = [&](uint32_t x, uint32_t *hi, uint32_t *lo) {
		uint32_t t = dmul(cd(134217729.0), x);
		*hi = dsub(t, dsub(t, x));
		*lo = dsub(x, *hi);
	};
	uint32_t s = m->ext(S::GLSL_Sqrt, t_double, {value});
	uint32_t special = lor(lor(m->op(S::OpIsNan, t_bool, {s}), m->op(S::OpIsInf, t_bool, {s})),
		m->op(S::OpFOrdEqual, t_bool, {s, cd(0)}));
	if (host_fma) {
		uint32_t half = m->op(S::OpFDiv, t_double, {cd(0.5), s});
		uint32_t q = s;
		for (int i = 0; i < 2; i++) {
			uint32_t remainder = m->ext(S::GLSL_Fma, t_double, {q, m->op(S::OpFNegate, t_double, {q}), value});
			q = m->ext(S::GLSL_Fma, t_double, {remainder, half, q});
		}
		return select_type(t_double, special, s, q);
	}
	uint32_t p = dmul(s, s);
	uint32_t sh, sl;
	split(s, &sh, &sl);
	uint32_t e = dadd(dadd(dsub(dmul(sh, sh), p), dmul(cd(2), dmul(sh, sl))), dmul(sl, sl));
	uint32_t r = dsub(dsub(value, p), e);
	uint32_t corrected = dadd(s, m->op(S::OpFDiv, t_double, {r, dmul(cd(2), s)}));
	return select_type(t_double, special, s, corrected);
}

// (int32_t)d compiled for x86: NaN and values out of range give 0x80000000
uint32_t GPUShaderTranslator::double_to_int(uint32_t value) {
	uint32_t valid = land(m->op(S::OpFOrdGreaterThanEqual, t_bool, {value, cd(-2147483648.0)}),
		m->op(S::OpFOrdLessThan, t_bool, {value, cd(2147483648.0)}));
	uint32_t result = m->op(S::OpConvertFToS, t_int, {select_type(t_double, valid, value, cd(0))});
	return select(valid, as_uint(result), c(0x80000000));
}

// 2^x: 2^n * e^(f ln 2), |f| <= 0.5, Taylor series to the 16th power (error
// below 1e-19). Arguments beyond +-200 give the same float results (0 or
// infinite) as the exact ones.
uint32_t GPUShaderTranslator::exp2_double(uint32_t value) {
	uint32_t x = double_min(double_max(value, cd(-200)), cd(200));
	x = select_type(t_double, m->op(S::OpIsNan, t_bool, {value}), value, x);
	uint32_t n = m->ext(S::GLSL_RoundEven, t_double, {x});
	uint32_t t = dmul(dsub(x, n), cd(0.69314718055994530942));
	uint32_t p = cd(0);
	double factorial = 1;
	for (int k = 1; k <= 16; k++) factorial *= k;
	for (int k = 16; k >= 0; k--) {
		p = dadd(dmul(p, t), cd(1 / factorial));
		if (k) factorial /= k;
	}
	uint32_t exponent = m->op(S::OpConvertFToS, t_int, {select_type(t_double, m->op(S::OpIsNan, t_bool, {n}), cd(0), n)});
	uint32_t result = m->ext(S::GLSL_Ldexp, t_double, {p, exponent});
	return select_type(t_double, m->op(S::OpIsNan, t_bool, {value}), value, result);
}

// log2(x) = e + 2 atanh((m - 1) / (m + 1)) / ln 2, m in [sqrt(1/2), sqrt(2)];
// for the float operands of the ALU
uint32_t GPUShaderTranslator::log2_double(uint32_t value) {
	uint32_t bits = m->op(S::OpBitcast, t_uint64, {value});
	uint32_t biased = m->op(S::OpUConvert, t_uint, {m->op(S::OpBitwiseAnd, t_uint64, {
		m->op(S::OpShiftRightLogical, t_uint64, {bits, c(52)}), m->const_uint64(0x7FF)})});
	uint32_t exponent = m->op(S::OpISub, t_int, {m->op(S::OpBitcast, t_int, {biased}), m->const_int(1023)});
	uint32_t mantissa = m->op(S::OpBitcast, t_double, {m->op(S::OpBitwiseOr, t_uint64, {
		m->op(S::OpBitwiseAnd, t_uint64, {bits, m->const_uint64(0x000FFFFFFFFFFFFFull)}),
		m->const_uint64(0x3FF0000000000000ull)})});
	uint32_t high = m->op(S::OpFOrdGreaterThan, t_bool, {mantissa, cd(1.41421356237309504880)});
	mantissa = select_type(t_double, high, dmul(mantissa, cd(0.5)), mantissa);
	exponent = select_type(t_int, high, m->op(S::OpIAdd, t_int, {exponent, m->const_int(1)}), exponent);
	uint32_t t = div_double(dsub(mantissa, cd(1)), dadd(mantissa, cd(1)));
	uint32_t s = dmul(t, t);
	uint32_t series = cd(0);
	for (int k = 12; k >= 0; k--) series = dadd(dmul(series, s), cd(1.0 / (2 * k + 1)));
	series = dmul(series, t);
	uint32_t result = dadd(m->op(S::OpConvertSToF, t_double, {exponent}), dmul(series, cd(2.88539008177792681472)));
	// Special operands: log2(inf) = inf, log2(+-0) = -inf, log2(x < 0) = NaN
	result = select_type(t_double, m->op(S::OpFOrdEqual, t_bool, {value, cd(INFINITY)}), value, result);
	result = select_type(t_double, m->op(S::OpFOrdEqual, t_bool, {value, cd(0)}), cd(-INFINITY), result);
	result = select_type(t_double, m->op(S::OpFOrdLessThan, t_bool, {value, cd(0)}), cd(NAN), result);
	return select_type(t_double, m->op(S::OpIsNan, t_bool, {value}), value, result);
}

// sin(2 pi x) or cos(2 pi x): the argument 2 pi x as the interpreter rounds
// it, reduced by multiples of pi / 2 (Cody-Waite, three parts of pi / 2 [R]
// fdlibm), then Taylor series for |r| <= pi / 4. [V] Exact for arguments up to
// about 2^20 * pi / 2; the C library reduces larger ones exactly.
uint32_t GPUShaderTranslator::sin_cos_double(uint32_t value, bool cosine) {
	const double PI = 3.14159265358979323846;
	uint32_t x = dmul(cd(2 * PI), value);
	uint32_t k = m->ext(S::GLSL_RoundEven, t_double, {dmul(x, cd(6.36619772367581382433e-01))});
	uint32_t r = dsub(x, dmul(k, cd(1.57079632673412561417e+00)));
	r = dsub(r, dmul(k, cd(6.07710050630396597660e-11)));
	r = dsub(r, dmul(k, cd(2.02226624879595063154e-21)));
	uint32_t quadrant = m->op(S::OpBitwiseAnd, t_uint, {double_to_int(k), c(3)});
	uint32_t r2 = dmul(r, r);
	// sin r = r - r^3/3! + ... - r^19/19!, cos r = 1 - r^2/2! + ... + r^20/20!
	uint32_t sin_r = cd(0), cos_r = cd(0);
	double factorial[21];
	factorial[0] = 1;
	for (int i = 1; i <= 20; i++) factorial[i] = factorial[i - 1] * i;
	for (int i = 9; i >= 0; i--) sin_r = dadd(dmul(sin_r, r2), cd((i % 2 ? -1 : 1) / factorial[2 * i + 1]));
	sin_r = dmul(sin_r, r);
	for (int i = 10; i >= 0; i--) cos_r = dadd(dmul(cos_r, r2), cd((i % 2 ? -1 : 1) / factorial[2 * i]));
	uint32_t neg_sin = m->op(S::OpFNegate, t_double, {sin_r}), neg_cos = m->op(S::OpFNegate, t_double, {cos_r});
	uint32_t values[4];
	if (cosine) {
		values[0] = cos_r; values[1] = neg_sin; values[2] = neg_cos; values[3] = sin_r;
	}
	else {
		values[0] = sin_r; values[1] = cos_r; values[2] = neg_sin; values[3] = neg_cos;
	}
	uint32_t result = values[3];
	for (int q = 2; q >= 0; q--) result = select_type(t_double, ieq(quadrant, c(q)), values[q], result);
	// Infinite and NaN arguments give NaN
	uint32_t finite = lnot(lor(m->op(S::OpIsInf, t_bool, {x}), m->op(S::OpIsNan, t_bool, {x})));
	return select_type(t_double, finite, result, cd(NAN));
}

// log2_result: LOG_* round towards zero, negative results one step of 2^-24
// closer to zero first
uint32_t GPUShaderTranslator::log2_result(uint32_t value) {
	const double STEP = 1.0 / 16777216.0;
	uint32_t negative = land(m->op(S::OpFOrdLessThan, t_bool, {value, cd(0)}), lnot(m->op(S::OpIsInf, t_bool, {value})));
	uint32_t stepped = dadd(dmul(m->ext(S::GLSL_Floor, t_double, {dmul(value, cd(1 / STEP))}), cd(STEP)), cd(STEP));
	value = select_type(t_double, negative, stepped, value);
	uint32_t magnitude = m->ext(S::GLSL_FAbs, t_double, {value});
	uint32_t special = lor(lor(m->op(S::OpIsNan, t_bool, {value}), m->op(S::OpIsInf, t_bool, {value})),
		m->op(S::OpFOrdLessThan, t_bool, {magnitude, cd(FLT_MIN)}));
	uint32_t rounded = as_uint(to_float(value));
	uint32_t larger = m->op(S::OpFOrdGreaterThan, t_bool, {m->ext(S::GLSL_FAbs, t_double, {to_double(as_float(rounded))}), magnitude});
	rounded = select(larger, m->op(S::OpISub, t_uint, {rounded, c(1)}), rounded);
	return select(special, alu_result(value), rounded);
}
