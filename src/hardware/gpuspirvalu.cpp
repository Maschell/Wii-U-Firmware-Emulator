#include "hardware/gpuspirv.h"

#include "common/spirv.h"

#include <cfloat>
#include <cmath>


// The float semantics of the ALU like GPUShader (gpushader.cpp, the
// reference for every function here): the operations compute in double on
// the raw bits of the operands. The host GPU's float operations are not used
// for results: they may flush denormals, change NaNs and are not always
// correctly rounded. The functions that GLSL has only for 32 bit floats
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
	uint32_t p = dmul(s, s);
	uint32_t sh, sl;
	split(s, &sh, &sl);
	uint32_t e = dadd(dadd(dsub(dmul(sh, sh), p), dmul(cd(2), dmul(sh, sl))), dmul(sl, sl));
	uint32_t r = dsub(dsub(value, p), e);
	uint32_t corrected = dadd(s, m->op(S::OpFDiv, t_double, {r, dmul(cd(2), s)}));
	uint32_t special = lor(lor(m->op(S::OpIsNan, t_bool, {s}), m->op(S::OpIsInf, t_bool, {s})),
		m->op(S::OpFOrdEqual, t_bool, {s, cd(0)}));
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
