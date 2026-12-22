#include "hardware/gpushader.h"
#include "hardware/gputexture.h"

#include "common/logger.h"
#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>

#include <cfloat>
#include <cmath>
#include <cstring>


// Register file offsets (bytes) [R: R700 register reference]
static const uint32_t ALU_CONSTANT_BASE = 0x30000; // SQ_ALU_CONSTANT0_0, 16 bytes per constant
static const uint32_t ALU_CONST_CACHE_PS = 0x28940; // SQ_ALU_CONST_CACHE_PS_0..15
static const uint32_t ALU_CONST_CACHE_VS = 0x28980; // SQ_ALU_CONST_CACHE_VS_0..15
static const uint32_t BOOL_CONSTANT_BASE = 0x3E380; // SQ_BOOL_CONST_0 (PS), _1 (VS), _2 (GS)
static const uint32_t VTX_SEMANTIC_BASE = 0x28380; // SQ_VTX_SEMANTIC_0..31
static const uint32_t LOOP_CONSTANT_BASE = 0x3E200; // SQ_LOOP_CONST_0 (PS 0-31, VS 32-63)
static const uint32_t VTX_BASE_VTX_LOC = 0x3CFF0; // SQ_VTX_BASE_VTX_LOC (control constant)
static const uint32_t VTX_START_INST_LOC = 0x3CFF4; // SQ_VTX_START_INST_LOC (control constant)

static const uint32_t MAX_INSTRUCTIONS = 0x100000; // per invocation, guards against endless loops

// Special source operands
static const uint32_t SRC_KCACHE0 = 128;
static const uint32_t SRC_KCACHE1 = 160;
static const uint32_t SRC_0 = 248;
static const uint32_t SRC_1 = 249;
static const uint32_t SRC_1_INT = 250;
static const uint32_t SRC_M_1_INT = 251;
static const uint32_t SRC_0_5 = 252;
static const uint32_t SRC_LITERAL = 253;
static const uint32_t SRC_PV = 254;
static const uint32_t SRC_PS = 255;
static const uint32_t SRC_CFILE = 256;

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

static uint32_t swap32(uint32_t value) {
	return (value >> 24) | ((value >> 8) & 0xFF00) | ((value << 8) & 0xFF0000) | (value << 24);
}

// Float semantics of the ALU, measured with gx2t_shader 4.1 [V console]:
// - a denormal input reads as zero with its sign;
// - a result below the smallest normal number becomes zero with its sign,
//   decided on the exact result before rounding (0x00800000 * 0x3F7FFFFF
//   gives 0, not the rounded 0x00800000);
// - a NaN input comes out unchanged, a signaling NaN too (the first NaN in
//   operand order; source modifiers change its sign);
// - a NaN the operation generates (inf - inf, 0 * inf) is 0xFFC00000;
// - rounding to nearest even (MULADD_IEEE and DOT4_IEEE round once; about 1
//   in 200 of their results is one ULP off).
// The operations compute in double: the products are exact there, sums of
// a few terms nearly always.
static const uint32_t GENERATED_NAN = 0xFFC00000;
static const double FLOAT_OVERFLOW = 340282356779733661637539395458142568448.0; // FLT_MAX + half an ULP

static bool is_nan(uint32_t value) {
	return (value & 0x7F800000) == 0x7F800000 && (value & 0x7FFFFF);
}

static uint32_t flush(uint32_t value) {
	return value & 0x7F800000 ? value : value & 0x80000000;
}

// An input operand of a float operation
static double input(uint32_t value) {
	return as_float(flush(value));
}

static uint32_t result(double value) {
	if (std::isnan(value)) return GENERATED_NAN;
	double magnitude = std::fabs(value);
	if (magnitude < FLT_MIN) return std::signbit(value) ? 0x80000000 : 0;
	if (magnitude >= FLOAT_OVERFLOW) return std::signbit(value) ? 0xFF800000 : 0x7F800000;
	return as_bits((float)value);
}

// a op b: a NaN operand is the result
static uint32_t result(uint32_t a, uint32_t b, double value) {
	if (is_nan(a)) return a;
	if (is_nan(b)) return b;
	return result(value);
}

// product + c for a float: rounded to odd, so that the conversion to float
// rounds the exact sum once [V console: gx2t_shader f_fma p197]. The product
// of two floats is exact in double.
static double add_once(double product, double c) {
	double sum = product + c;
	if (!std::isfinite(sum)) return sum;
	double part = sum - product;
	double error = (product - (sum - part)) + (c - part);
	uint64_t bits;
	memcpy(&bits, &sum, 8);
	if (error != 0 && !(bits & 1)) sum = std::nextafter(sum, error > 0 ? INFINITY : -INFINITY);
	return sum;
}

// Ordering of MIN_DX10 / MAX_DX10: denormals compare as zero, -0 < +0
// [V console: min(-0, +0) = -0, min(+0, denormal) = denormal, max(+0,
// denormal) = +0]
static bool less_dx10(uint32_t a, uint32_t b) {
	a = flush(a);
	b = flush(b);
	if (a == b) return false;
	if ((a | b) == 0x80000000) return a == 0x80000000;
	return as_float(a) < as_float(b);
}

// LOG_CLAMPED / LOG_IEEE round towards zero; a negative result is one step of
// 2^-24 closer to zero before that (log2(0.5) = -0.99999994, log2(2^-126) =
// -125.99998) [V console, gx2t_shader t_log2: 97% of the words equal, the
// others one ULP off]
static uint32_t log2_result(double value) {
	if (value < 0 && !std::isinf(value)) {
		const double STEP = 1.0 / 16777216.0;
		value = std::floor(value / STEP) * STEP + STEP;
	}
	if (std::isnan(value) || std::isinf(value) || std::fabs(value) < FLT_MIN) return result(value);
	float rounded = (float)value;
	if (std::fabs((double)rounded) > std::fabs(value)) rounded = std::nextafter(rounded, 0.0f);
	return as_bits(rounded);
}

// SIN / COS take the angle in revolutions (CafeGLSL computes sin(x) as
// SIN(FRACT(x / 2pi + 0.5) - 0.5)) and work in fixed point: the operand is
// cut to 24 fractional bits, the result to 25 fractional bits, both towards
// zero [V console, gx2t_shader t_sin / t_cos: sin(2^-24) = 6 * 2^-24,
// sin(1.5 * 2^-24) = sin(2^-24), sin(-2^-25) = +0]. The remaining
// difference is the error of the hardware approximation (a few 2^-28 near
// the zeros of the result).
static uint32_t sin_cos(uint32_t operand, bool cosine) {
	if (is_nan(operand)) return operand;
	const double PI = 3.14159265358979323846;
	double angle = std::trunc(input(operand) * 16777216.0) / 16777216.0;
	double value = cosine ? std::cos(2 * PI * angle) : std::sin(2 * PI * angle);
	value = std::trunc(value * 33554432.0) / 33554432.0;
	if (value == 0) return 0;
	return result(value);
}

// DX9 multiplication: 0 * anything = 0, also 0 * inf and 0 * NaN [V console,
// gx2t_shader t_pow: pow(-inf, -0) and pow(NaN, -0) are 1.0 through LOG_CLAMPED,
// MUL, EXP_IEEE]
static double mul_dx9(double a, double b) {
	if (a == 0 || b == 0) return 0;
	return a * b;
}

static uint32_t flt_to_int(float f) {
	if (std::isnan(f)) return 0;
	if (f >= 2147483647.0f) return 0x7FFFFFFF;
	if (f <= -2147483648.0f) return 0x80000000;
	return (uint32_t)(int32_t)f;
}

static uint32_t flt_to_uint(float f) {
	if (std::isnan(f) || f <= 0) return 0;
	if (f >= 4294967295.0f) return 0xFFFFFFFF;
	return (uint32_t)f;
}


GPUShader::GPUShader(PhysicalMemory *physmem, GPUTextureUnit *textures) {
	this->physmem = physmem;
	this->textures = textures;
}

void GPUShader::reset() {
	warned.clear();
}

void GPUShader::warn_once(uint32_t key, const char *message) {
	std::lock_guard<std::mutex> lock(warn_mutex);
	if (std::find(warned.begin(), warned.end(), key) == warned.end()) {
		warned.push_back(key);
		Logger::warning("GPU shader: %s (logged once)", message);
	}
}

uint64_t GPUShader::read64(uint32_t addr) {
	uint32_t lo = swap32(physmem->read<uint32_t>(addr));
	uint32_t hi = swap32(physmem->read<uint32_t>(addr + 4));
	return lo | ((uint64_t)hi << 32);
}

void GPUShader::init_state(State &state, const Context &context, Type type, uint32_t program, GPUVector *gpr,
	Exports *exports, uint32_t interpolated)
{
	state.interpolated[0] = state.interpolated[1] = 0;
	for (int i = 0; i < 4; i++) state.gradients[0][i] = state.gradients[1][i] = 0;
	for (uint32_t i = 0; i < interpolated && i < 128; i++) {
		state.interpolated[i / 64] |= 1ull << (i % 64);
	}
	state.context = &context;
	state.type = type;
	state.program = program;
	state.gpr = gpr;
	state.exports = exports;
	state.active = true;
	state.predicate = false;
	for (int i = 0; i < 4; i++) {
		state.ar[i] = 0;
		state.pv.v[i] = 0;
	}
	state.ps = 0;
	state.loop_index = 0;
}

void GPUShader::run(const Context &context, Type type, uint32_t program, GPUVector *gpr, Exports *exports,
	uint32_t interpolated)
{
	State state;
	init_state(state, context, type, program, gpr, exports, interpolated);
	uint32_t pc = 0;
	for (uint32_t i = 0; i < MAX_INSTRUCTIONS; i++) {
		if (!exec_cf(state, pc)) return;
		// A killed pixel writes nothing: nothing it computes after the kill
		// is visible, and it must not keep a loop running
		if (exports->killed) return;
	}
	warn_once(0x01000000, "instruction limit reached, endless loop?");
}

// The four pixels of a quad run their CF programs on their own and meet at
// every texture clause: the pixels at the clause with the lowest address
// execute it together, instruction by instruction, so a fetch sees the
// coordinates of the other pixels as they are at that instruction. Pixels
// that are not covered (helper pixels) run the shader as well; the caller
// ignores their exports. A killed pixel stops [V: the console takes its
// values for the derivatives further, not tested].
void GPUShader::run_quad(const Context &context, uint32_t program, GPUVector *const *gpr, Exports *const *exports,
	uint32_t interpolated)
{
	State states[4];
	uint32_t pc[4] = {0, 0, 0, 0};
	uint32_t steps[4] = {0, 0, 0, 0};
	bool done[4] = {false, false, false, false};
	for (int l = 0; l < 4; l++) {
		init_state(states[l], context, TYPE_PIXEL, program, gpr[l], exports[l], interpolated);
	}
	while (true) {
		uint32_t next = 0xFFFFFFFF;
		uint32_t addr = 0, count = 0;
		bool end = false;
		for (int l = 0; l < 4; l++) {
			while (!done[l]) {
				if (states[l].active && tex_clause_at(states[l], pc[l], &addr, &count, &end)) break;
				if (steps[l]++ >= MAX_INSTRUCTIONS) {
					warn_once(0x01000000, "instruction limit reached, endless loop?");
					done[l] = true;
				}
				else if (!exec_cf(states[l], pc[l]) || exports[l]->killed) done[l] = true;
			}
			if (!done[l]) next = std::min(next, pc[l]);
		}
		if (next == 0xFFFFFFFF) return;

		State *lanes[4];
		int index[4];
		uint32_t n = 0;
		for (int l = 0; l < 4; l++) {
			if (!done[l] && pc[l] == next) {
				lanes[n] = &states[l];
				index[n++] = l;
			}
		}
		tex_clause_at(*lanes[0], next, &addr, &count, &end);
		exec_tex_clause(lanes, n, index, addr, count);
		for (uint32_t k = 0; k < n; k++) {
			int l = index[k];
			pc[l]++;
			steps[l]++;
			if (end) done[l] = true;
		}
	}
}

// True if the CF instruction at pc is a texture clause
bool GPUShader::tex_clause_at(State &state, uint32_t pc, uint32_t *addr, uint32_t *count, bool *end) {
	uint64_t inst = read64(state.program + pc * 8);
	uint32_t word0 = inst & 0xFFFFFFFF;
	uint32_t word1 = inst >> 32;
	if (word1 & (1 << 29)) return false; // CF_ALU
	if (((word1 >> 23) & 0x7F) != CF_TEX) return false;
	*addr = word0;
	*count = (((word1 >> 10) & 7) | (((word1 >> 19) & 1) << 3)) + 1;
	*end = word1 & (1 << 21);
	return true;
}

// Texture instructions that take the derivatives of the quad: SAMPLE,
// SAMPLE_LB, SAMPLE_C, SAMPLE_C_LB [R R700 ISA], GET_LOD, GET_GRADIENTS_H/V
static bool needs_derivatives(uint32_t inst) {
	return inst == 0x10 || inst == 0x12 || inst == 0x18 || inst == 0x1A || (inst >= 6 && inst <= 8);
}

bool GPUShader::uses_derivatives(uint32_t program) {
	for (uint32_t pc = 0; pc < MAX_INSTRUCTIONS; pc++) {
		uint64_t inst = read64(program + pc * 8);
		uint32_t word0 = inst & 0xFFFFFFFF;
		uint32_t word1 = inst >> 32;
		if (word1 & (1 << 29)) continue; // CF_ALU
		uint32_t opcode = (word1 >> 23) & 0x7F;
		if (opcode == CF_TEX) {
			uint32_t count = (((word1 >> 10) & 7) | (((word1 >> 19) & 1) << 3)) + 1;
			for (uint32_t i = 0; i < count; i++) {
				if (needs_derivatives(read64(program + word0 * 8 + i * 16) & 0x1F)) return true;
			}
		}
		if (word1 & (1 << 21)) return false; // END_OF_PROGRAM
	}
	return false;
}

// Executes the CF instruction at pc. Returns false at the end of the program.
bool GPUShader::exec_cf(State &state, uint32_t &pc) {
	uint64_t inst = read64(state.program + pc * 8);
	uint32_t word0 = inst & 0xFFFFFFFF;
	uint32_t word1 = inst >> 32;
	pc++;

	// CF_ALU: CF_INST in bits 26-29 of word1, always 8 or more
	if (word1 & (1 << 29)) {
		uint32_t opcode = (word1 >> 26) & 0xF;
		uint32_t addr = word0 & 0x3FFFFF;
		uint32_t count = ((word1 >> 18) & 0x7F) + 1;
		switch (opcode) {
			case CF_ALU:
				if (state.active) exec_alu_clause(state, addr, count, word0, word1);
				break;
			case CF_ALU_PUSH_BEFORE:
				state.stack.push_back(state.active);
				if (state.active) exec_alu_clause(state, addr, count, word0, word1);
				break;
			case CF_ALU_POP_AFTER:
			case CF_ALU_POP2_AFTER:
				if (state.active) exec_alu_clause(state, addr, count, word0, word1);
				for (int i = 0; i < (opcode == CF_ALU_POP2_AFTER ? 2 : 1); i++) {
					if (!state.stack.empty()) {
						state.active = state.stack.back();
						state.stack.pop_back();
					}
				}
				break;
			case CF_ALU_ELSE_AFTER:
				if (state.active) exec_alu_clause(state, addr, count, word0, word1);
				state.active = !state.active && (state.stack.empty() || state.stack.back());
				break;
			default:
				// TODO: ALU_CONTINUE, ALU_BREAK (no test uses them yet)
				warn_once(0x02000000 | opcode, StringUtils::format("CF ALU instruction %i not implemented", opcode).c_str());
				break;
		}
		return true;
	}

	uint32_t opcode = (word1 >> 23) & 0x7F;
	bool end = word1 & (1 << 21);

	if (opcode == CF_EXPORT || opcode == CF_EXPORT_DONE) {
		if (state.active) exec_export(state, word0, word1);
		return !end;
	}
	if (opcode >= CF_MEM_STREAM0 && opcode <= CF_MEM_STREAM3) {
		if (state.active) exec_mem_stream(state, opcode - CF_MEM_STREAM0, word0, word1);
		return !end;
	}

	uint32_t addr = word0;
	uint32_t pop_count = word1 & 7;
	uint32_t cf_const = (word1 >> 3) & 0x1F;
	uint32_t cond = (word1 >> 8) & 3;
	uint32_t count = (((word1 >> 10) & 7) | (((word1 >> 19) & 1) << 3)) + 1;

	// COND: 0 = active, 1 = never, 2 = bool constant, 3 = not bool constant
	bool condition = true;
	if (cond == 1) condition = false;
	else if (cond >= 2) {
		uint32_t index = state.type == TYPE_PIXEL ? 0 : 1;
		uint32_t bools = state.context->regs[(BOOL_CONSTANT_BASE + index * 4) / 4];
		condition = ((bools >> cf_const) & 1) == (cond == 2 ? 1u : 0u);
	}

	auto pop = [&](uint32_t n) {
		for (uint32_t i = 0; i < n && !state.stack.empty(); i++) {
			state.active = state.stack.back();
			state.stack.pop_back();
		}
	};

	switch (opcode) {
		case CF_NOP:
			break;

		case CF_TEX:
			if (state.active) {
				State *lanes[1] = {&state};
				int index[1] = {-1};
				exec_tex_clause(lanes, 1, index, addr, count);
			}
			break;

		case CF_VTX:
		case CF_VTX_TC:
			if (state.active) exec_vtx_clause(state, addr, count);
			break;

		case CF_PUSH:
			state.stack.push_back(state.active);
			break;

		case CF_POP:
			pop(pop_count);
			break;

		// JUMP and ELSE pop POP_COUNT entries only when they jump: an ELSE with
		// POP_COUNT 1 jumps over the ALU_POP_AFTER that ends the else branch
		// and must restore the stack itself (the vertex texture fetch shader
		// of gx2t_vertex renders on the console) [V]
		case CF_JUMP:
			if (!state.active || !condition) {
				pop(pop_count);
				pc = addr;
			}
			break;

		case CF_ELSE:
			state.active = !state.active && (state.stack.empty() || state.stack.back());
			if (!state.active) {
				pop(pop_count);
				pc = addr;
			}
			break;

		case CF_CALL:
			if (condition && state.active) {
				state.calls.push_back(pc);
				pc = addr;
			}
			break;

		case CF_CALL_FS:
			if (state.type == TYPE_VERTEX) {
				State fetch = state;
				fetch.type = TYPE_FETCH;
				fetch.program = state.context->fetch_program;
				fetch.calls.clear();
				uint32_t fpc = 0;
				for (uint32_t i = 0; i < MAX_INSTRUCTIONS; i++) {
					if (!exec_cf(fetch, fpc)) break;
				}
			}
			break;

		case CF_RETURN:
			if (state.calls.empty()) return false;
			pc = state.calls.back();
			state.calls.pop_back();
			break;

		// Loops [R] R700 ISA: ADDR of LOOP_START* is the instruction after the
		// LOOP_END, ADDR of LOOP_END the first instruction of the body, ADDR
		// of LOOP_BREAK / LOOP_CONTINUE the LOOP_END. The interpreter runs one
		// pixel: a pixel that breaks or continues is inactive up to the
		// LOOP_END, and LOOP_END repeats the body while the pixel is active.
		// LOOP_START_DX10 runs until every pixel has left the loop and does not
		// use the count of the loop constant ([R] Mesa r600; CafeGLSL emits
		// it with loop constant 0x01000FFF, gx2t_shader loop_const runs 600
		// iterations on the console).
		case CF_LOOP_START:
		case CF_LOOP_START_NO_AL:
		case CF_LOOP_START_DX10: {
			Loop loop;
			loop.start = pc;
			loop.stack = state.stack.size();
			loop.dx10 = opcode == CF_LOOP_START_DX10;
			loop.set_index = opcode == CF_LOOP_START;
			loop.saved_index = state.loop_index;
			// SQ_LOOP_CONST: count 11-0, init 23-12, increment 31-24 [R] R700 ISA
			uint32_t index = (state.type == TYPE_PIXEL ? 0 : 32) + cf_const;
			uint32_t value = state.context->regs[(LOOP_CONSTANT_BASE + index * 4) / 4];
			loop.count = value & 0xFFF;
			loop.increment = (int8_t)(value >> 24);
			if (!state.active || !condition || (!loop.dx10 && loop.count == 0)) {
				pop(pop_count);
				pc = addr;
				break;
			}
			if (loop.set_index) state.loop_index = (value >> 12) & 0xFFF;
			state.loops.push_back(loop);
			break;
		}

		case CF_LOOP_END: {
			if (state.loops.empty()) {
				warn_once(0x03100000, "LOOP_END without LOOP_START");
				break;
			}
			Loop &loop = state.loops.back();
			state.stack.count = (int)loop.stack;
			bool again = state.active;
			if (!loop.dx10) {
				loop.count--;
				if (loop.count == 0) again = false;
			}
			if (again) {
				if (loop.set_index) state.loop_index += loop.increment;
				pc = loop.start;
			}
			else {
				// Every pixel that entered the loop was active
				state.active = true;
				state.loop_index = loop.saved_index;
				state.loops.pop_back();
				pop(pop_count);
			}
			break;
		}

		case CF_LOOP_BREAK:
		case CF_LOOP_CONTINUE:
			if (state.active && condition && !state.loops.empty()) {
				state.stack.count = (int)state.loops.back().stack;
				state.active = opcode == CF_LOOP_CONTINUE;
				pc = addr;
			}
			break;

		case CF_KILL:
			if (state.active && condition) {
				state.exports->killed = true;
				state.active = false;
			}
			break;

		default:
			warn_once(0x03000000 | opcode, StringUtils::format("CF instruction %i not implemented", opcode).c_str());
			break;
	}
	return !end;
}

void GPUShader::exec_export(State &state, uint32_t word0, uint32_t word1) {
	uint32_t base = word0 & 0x1FFF;
	uint32_t type = (word0 >> 13) & 3;
	uint32_t gpr = (word0 >> 15) & 0x7F;
	uint32_t burst = ((word1 >> 17) & 0xF) + 1;
	uint32_t sel[4] = {word1 & 7, (word1 >> 3) & 7, (word1 >> 6) & 7, (word1 >> 9) & 7};

	for (uint32_t i = 0; i < burst; i++) {
		GPUVector value;
		const GPUVector &src = state.gpr[(gpr + i) & 0x7F];
		for (int c = 0; c < 4; c++) {
			// SEL: 0-3 = x-w, 4 = 0, 5 = 1, 7 = masked
			if (sel[c] < 4) value.v[c] = src.v[sel[c]];
			else if (sel[c] == 5) value.v[c] = FLOAT_ONE;
			else value.v[c] = 0;
		}

		uint32_t index = base + i;
		Exports *e = state.exports;
		if (type == 1) { // position
			if (index >= 60 && index < 64) {
				e->pos[index - 60] = value;
				e->pos_mask |= 1 << (index - 60);
			}
		}
		else if (type == 2) { // parameter
			if (index < 32) {
				e->param[index] = value;
				e->param_mask |= 1 << index;
			}
		}
		else if (type == 0) { // pixel; 61 = depth
			if (index < 8) {
				e->pixel[index] = value;
				e->pixel_mask |= 1 << index;
			}
			else if (index == 61) {
				e->depth = value.v[0];
				e->depth_written = true;
			}
			else {
				warn_once(0x04000000 | index, StringUtils::format("pixel export %i not implemented", index).c_str());
			}
		}
		else {
			warn_once(0x05000000 | type, StringUtils::format("export type %i not implemented", type).c_str());
		}
	}
}

// MEM_STREAM0-3: stream out of a vertex to buffer 0-3. word0: ARRAY_BASE
// (12-0), TYPE (14-13, 0 = write), RW_GPR (21-15), RW_REL (22), INDEX_GPR
// (29-23), ELEM_SIZE (31-30, dwords - 1); word1: ARRAY_SIZE (11-0), COMP_MASK
// (15-12), BURST_COUNT (20-17) [R] R700 ISA. Component c of burst i goes to
// dword ARRAY_BASE + i * (ELEM_SIZE + 1) + c of the vertex ([R] Mesa r600
// emit_streamout: ARRAY_BASE = dword offset - first component, ELEM_SIZE 3).
// The stream out pass of the draw (GPUStreamOut) collects the dwords; the
// renderers ignore them.
void GPUShader::exec_mem_stream(State &state, uint32_t buffer, uint32_t word0, uint32_t word1) {
	if (!state.exports->stream) return;
	uint32_t base = word0 & 0x1FFF;
	uint32_t type = (word0 >> 13) & 3;
	uint32_t gpr = (word0 >> 15) & 0x7F;
	uint32_t elem_size = ((word0 >> 30) & 3) + 1;
	uint32_t mask = (word1 >> 12) & 0xF;
	uint32_t burst = ((word1 >> 17) & 0xF) + 1;
	if (type != 0 || ((word0 >> 22) & 1)) {
		warn_once(0x0E000000 | type, StringUtils::format("MEM_STREAM type %i / relative GPR not implemented", type).c_str());
		return;
	}
	for (uint32_t i = 0; i < burst; i++) {
		const GPUVector &src = state.gpr[(gpr + i) & 0x7F];
		for (uint32_t c = 0; c < 4; c++) {
			if (mask & (1 << c)) {
				state.exports->stream->push_back({buffer, base + i * elem_size + c, src.v[c]});
			}
		}
	}
}

bool GPUShader::is_trans_only(const AluInst &inst) {
	if (inst.op3) return false;
	// The shifts run in the vector slots on R7xx ([R] mesa r600_isa; the
	// console runs a vertex shader with ASHR_INT in slot x and reads its PV.x
	// in the next group [V gx2t_vertex])
	if (inst.opcode >= OP2_ASHR_INT && inst.opcode <= OP2_LSHL_INT) return false;
	return inst.opcode >= OP2_EXP_IEEE && inst.opcode <= OP2_FLT_TO_UINT;
}

void GPUShader::exec_alu_clause(State &state, uint32_t addr, uint32_t count, uint32_t word0, uint32_t word1) {
	// Constant cache: two windows of 16 or 32 constants into uniform blocks
	// Windows that are not locked (mode 0) must not be read by the clause and
	// stay uninitialized: the clause runs for every vertex and pixel.
	uint32_t kcache[2][32 * 4];
	uint32_t banks[2] = {(word0 >> 22) & 0xF, (word0 >> 26) & 0xF};
	uint32_t modes[2] = {word0 >> 30, word1 & 3};
	uint32_t addrs[2] = {(word1 >> 2) & 0xFF, (word1 >> 10) & 0xFF};
	uint32_t cache_base = state.type == TYPE_PIXEL ? ALU_CONST_CACHE_PS : ALU_CONST_CACHE_VS;
	for (int k = 0; k < 2; k++) {
		if (!modes[k]) continue;
		if (modes[k] == 3) {
			warn_once(0x06000000, "kcache lock to loop index not implemented");
		}
		uint32_t buffer = state.context->regs[(cache_base + banks[k] * 4) / 4] << 8;
		uint32_t constants = modes[k] == 2 ? 32 : 16;
		for (uint32_t i = 0; i < constants * 4; i++) {
			uint32_t offset = (addrs[k] * 16 * 4 + i) * 4;
			kcache[k][i] = swap32(physmem->read<uint32_t>(buffer + offset));
		}
	}

	uint32_t slot = 0;
	uint32_t end = addr + count;
	uint32_t pos = addr;
	AluGroup group;
	while (pos < end) {
		group.clear();
		bool last = false;
		uint32_t literal_chans = 0;
		while (!last) {
			uint64_t raw = read64(state.program + pos * 8);
			pos++;
			AluInst inst;
			inst.word0 = raw & 0xFFFFFFFF;
			inst.word1 = raw >> 32;
			inst.op3 = ((inst.word1 >> 15) & 7) != 0;
			inst.opcode = inst.op3 ? (inst.word1 >> 13) & 0x1F : (inst.word1 >> 7) & 0x7FF;
			last = inst.word0 >> 31;

			uint32_t sel0 = inst.word0 & 0x1FF, chan0 = (inst.word0 >> 10) & 3;
			uint32_t sel1 = (inst.word0 >> 13) & 0x1FF, chan1 = (inst.word0 >> 23) & 3;
			if (sel0 == SRC_LITERAL) literal_chans |= 1 << chan0;
			if (sel1 == SRC_LITERAL) literal_chans |= 1 << chan1;
			if (inst.op3) {
				uint32_t sel2 = inst.word1 & 0x1FF, chan2 = (inst.word1 >> 10) & 3;
				if (sel2 == SRC_LITERAL) literal_chans |= 1 << chan2;
			}
			group.push_back(inst);
		}

		// Slots: the vector slot of the destination channel, else the trans slot
		bool used[5] = {false};
		for (size_t g = 0; g < group.size(); g++) {
			AluInst &inst = group[g];
			uint32_t chan = (inst.word1 >> 29) & 3;
			if (!is_trans_only(inst) && !used[chan]) inst.slot = chan;
			else inst.slot = 4;
			used[inst.slot] = true;
		}

		uint32_t literals[4] = {0};
		if (literal_chans) {
			uint64_t lit = read64(state.program + pos * 8);
			literals[0] = lit & 0xFFFFFFFF;
			literals[1] = lit >> 32;
			pos++;
			if (literal_chans & 0xC) {
				lit = read64(state.program + pos * 8);
				literals[2] = lit & 0xFFFFFFFF;
				literals[3] = lit >> 32;
				pos++;
			}
		}

		exec_alu_group(state, group, literals, &kcache[0][0]);
		slot++;
	}
}

bool GPUShader::is_float_result(const AluInst &inst) {
	if (inst.op3) return inst.opcode < OP3_CNDE_INT;
	return inst.opcode < OP2_PRED_SETGT_UINT ||
		(inst.opcode >= OP2_DOT4 && inst.opcode <= OP2_MAX4) ||
		(inst.opcode >= OP2_EXP_IEEE && inst.opcode <= OP2_SQRT_IEEE) ||
		inst.opcode == OP2_INT_TO_FLT || inst.opcode == OP2_UINT_TO_FLT ||
		inst.opcode == OP2_SIN || inst.opcode == OP2_COS;
}

uint32_t GPUShader::modify_result(const AluInst &inst, uint32_t value) {
	uint32_t omod = inst.op3 ? 0 : (inst.word1 >> 5) & 3;
	if (omod) {
		float f = as_float(value);
		if (omod == 1) f *= 2;
		else if (omod == 2) f *= 4;
		else f /= 2;
		value = as_bits(f);
	}
	if (inst.word1 >> 31) { // CLAMP
		float f = as_float(value);
		if (!(f > 0)) f = 0;
		if (f > 1) f = 1;
		value = as_bits(f);
	}
	return value;
}

uint32_t GPUShader::read_src(State &state, uint32_t sel, uint32_t chan, bool rel, bool neg, bool abs,
	const uint32_t *literals, const uint32_t *kcache, uint32_t index_mode)
{
	int32_t offset = 0;
	if (rel) offset = index_mode < 4 ? state.ar[index_mode] : state.loop_index;

	uint32_t value;
	if (sel < SRC_KCACHE0) {
		value = state.gpr[(sel + offset) & 0x7F].v[chan];
	}
	else if (sel < SRC_KCACHE1 + 32) {
		uint32_t index = (sel - SRC_KCACHE0 + offset) & 63;
		value = kcache[index * 4 + chan];
	}
	else if (sel == SRC_0) value = 0;
	else if (sel == SRC_1) value = FLOAT_ONE;
	else if (sel == SRC_1_INT) value = 1;
	else if (sel == SRC_M_1_INT) value = 0xFFFFFFFF;
	else if (sel == SRC_0_5) value = 0x3F000000;
	else if (sel == SRC_LITERAL) value = literals[chan];
	else if (sel == SRC_PV) value = state.pv.v[chan];
	else if (sel == SRC_PS) value = state.ps;
	else if (sel >= SRC_CFILE) {
		uint32_t base = state.type == TYPE_PIXEL ? 0 : 256;
		uint32_t index = (base + sel - SRC_CFILE + offset) & 0x1FF;
		value = state.context->regs[(ALU_CONSTANT_BASE + index * 16 + chan * 4) / 4];
	}
	else {
		warn_once(0x07000000 | sel, StringUtils::format("ALU source %i not implemented", sel).c_str());
		value = 0;
	}

	if (abs) value &= 0x7FFFFFFF;
	if (neg) value ^= 0x80000000;
	return value;
}

void GPUShader::exec_alu_group(State &state, AluGroup &group, const uint32_t *literals, const uint32_t *kcache) {
	struct Result {
		uint32_t value;
		bool write;
		uint32_t gpr;
		uint32_t chan;
	};
	Result results[5];
	int count = 0;

	// Sources of the vector slots, for reductions (DOT4, MAX4)
	uint32_t vec[4][2] = {{0}};
	uint32_t srcs[5][3];
	for (size_t i = 0; i < group.size(); i++) {
		const AluInst &inst = group[i];
		uint32_t index_mode = (inst.word0 >> 26) & 7;
		srcs[i][0] = read_src(state, inst.word0 & 0x1FF, (inst.word0 >> 10) & 3, (inst.word0 >> 9) & 1,
			(inst.word0 >> 12) & 1, !inst.op3 && (inst.word1 & 1), literals, kcache, index_mode);
		srcs[i][1] = read_src(state, (inst.word0 >> 13) & 0x1FF, (inst.word0 >> 23) & 3, (inst.word0 >> 22) & 1,
			(inst.word0 >> 25) & 1, !inst.op3 && (inst.word1 & 2), literals, kcache, index_mode);
		srcs[i][2] = inst.op3 ? read_src(state, inst.word1 & 0x1FF, (inst.word1 >> 10) & 3, (inst.word1 >> 9) & 1,
			(inst.word1 >> 12) & 1, false, literals, kcache, index_mode) : 0;
		if (inst.slot < 4) {
			vec[inst.slot][0] = srcs[i][0];
			vec[inst.slot][1] = srcs[i][1];
		}
	}

	GPUVector pv = state.pv;
	uint32_t ps = state.ps;
	for (size_t i = 0; i < group.size(); i++) {
		const AluInst &inst = group[i];
		bool write = true;
		uint32_t value;
		if (inst.op3) value = alu_op3(inst, srcs[i]);
		else value = alu_op2(state, inst, srcs[i], vec, &write);

		if (is_float_result(inst)) value = modify_result(inst, value);

		// PRED_SEL: 0 = always, 2 = predicate false, 3 = predicate true
		uint32_t pred_sel = (inst.word0 >> 29) & 3;
		if (pred_sel == 2 && state.predicate) write = false;
		if (pred_sel == 3 && !state.predicate) write = false;
		if (!inst.op3 && !(inst.word1 & 0x10)) write = false;

		uint32_t gpr = (inst.word1 >> 21) & 0x7F;
		// TODO: read-after-relative-write hazard: in gx2t_shader dyn_lwrite a
		// read of the next group returns PV instead of the GPR in some
		// pixels on the console (rule unknown, GX2_TEST_PLAN.md level 4)
		if ((inst.word1 >> 28) & 1) {
			uint32_t index_mode = (inst.word0 >> 26) & 7;
			gpr += index_mode < 4 ? state.ar[index_mode] : state.loop_index;
		}
		results[count].value = value;
		results[count].write = write;
		results[count].gpr = gpr & 0x7F;
		results[count].chan = (inst.word1 >> 29) & 3;
		count++;

		if (inst.slot < 4) pv.v[inst.slot] = value;
		else ps = value;
	}

	for (int i = 0; i < count; i++) {
		if (results[i].write) {
			state.gpr[results[i].gpr].v[results[i].chan] = results[i].value;
			state.interpolated[results[i].gpr / 64] &= ~(1ull << (results[i].gpr % 64));
		}
	}
	state.pv = pv;
	state.ps = ps;
}

uint32_t GPUShader::alu_op2(State &state, const AluInst &inst, const uint32_t *src, const uint32_t (*vec)[2], bool *write) {
	uint32_t a = src[0], b = src[1];
	double fa = input(a), fb = input(b);
	int32_t ia = (int32_t)a, ib = (int32_t)b;
	bool update_exec = (inst.word1 >> 2) & 1;
	bool update_pred = (inst.word1 >> 3) & 1;

	auto pred = [&](bool cond) -> uint32_t {
		if (update_exec) state.active = cond;
		if (update_pred) state.predicate = cond;
		return cond ? FLOAT_ONE : 0;
	};
	auto kill = [&](bool cond) -> uint32_t {
		if (cond) {
			state.exports->killed = true;
			state.active = false;
		}
		return cond ? FLOAT_ONE : 0;
	};
	// One float operand: a NaN is the result
	auto unary = [&](double value) -> uint32_t {
		return is_nan(a) ? a : result(value);
	};
	auto mova = [&](int32_t value) {
		if (value < -256) value = -256;
		if (value > 255) value = 255;
		state.ar[(inst.word1 >> 29) & 3] = value;
	};

	switch (inst.opcode) {
		case OP2_ADD: return result(a, b, fa + fb);
		case OP2_MUL: return fa == 0 || fb == 0 ? 0 : result(a, b, fa * fb);
		case OP2_MUL_IEEE: return result(a, b, fa * fb);
		case OP2_MAX: return result(fa >= fb ? fa : fb);
		case OP2_MIN: return result(fa < fb ? fa : fb);
		// MIN_DX10 / MAX_DX10 return an operand unchanged, also a denormal; a
		// NaN loses against a number, two NaNs give a [V console]
		case OP2_MAX_DX10:
			if (is_nan(a)) return is_nan(b) ? a : b;
			if (is_nan(b)) return a;
			return less_dx10(a, b) ? b : a;
		case OP2_MIN_DX10:
			if (is_nan(a)) return is_nan(b) ? a : b;
			if (is_nan(b)) return a;
			return less_dx10(a, b) ? a : b;
		case OP2_SETE: return fa == fb ? FLOAT_ONE : 0;
		case OP2_SETGT: return fa > fb ? FLOAT_ONE : 0;
		case OP2_SETGE: return fa >= fb ? FLOAT_ONE : 0;
		case OP2_SETNE: return fa != fb ? FLOAT_ONE : 0;
		case OP2_SETE_DX10: return fa == fb ? 0xFFFFFFFF : 0;
		case OP2_SETGT_DX10: return fa > fb ? 0xFFFFFFFF : 0;
		case OP2_SETGE_DX10: return fa >= fb ? 0xFFFFFFFF : 0;
		case OP2_SETNE_DX10: return fa != fb ? 0xFFFFFFFF : 0;
		case OP2_FRACT: return unary(fa - std::floor(fa));
		case OP2_TRUNC: return unary(std::trunc(fa));
		case OP2_CEIL: return unary(std::ceil(fa));
		case OP2_RNDNE: return unary(std::nearbyint(fa));
		case OP2_FLOOR: return unary(std::floor(fa));
		case OP2_MOVA: mova((int32_t)std::floor(fa + 0.5f)); return a;
		case OP2_MOVA_FLOOR: mova((int32_t)std::floor(fa)); return a;
		case OP2_MOVA_INT: mova(ia); return a;
		case OP2_MOV: return a;
		case OP2_NOP: *write = false; return 0;
		case OP2_PRED_SETGT_UINT: return pred(a > b);
		case OP2_PRED_SETGE_UINT: return pred(a >= b);
		case OP2_PRED_SETE: return pred(fa == fb);
		case OP2_PRED_SETGT: return pred(fa > fb);
		case OP2_PRED_SETGE: return pred(fa >= fb);
		case OP2_PRED_SETNE: return pred(fa != fb);
		case OP2_KILLE: return kill(fa == fb);
		case OP2_KILLGT: return kill(fa > fb);
		case OP2_KILLGE: return kill(fa >= fb);
		case OP2_KILLNE: return kill(fa != fb);
		case OP2_AND_INT: return a & b;
		case OP2_OR_INT: return a | b;
		case OP2_XOR_INT: return a ^ b;
		case OP2_NOT_INT: return ~a;
		case OP2_ADD_INT: return a + b;
		case OP2_SUB_INT: return a - b;
		case OP2_MAX_INT: return ia > ib ? a : b;
		case OP2_MIN_INT: return ia < ib ? a : b;
		case OP2_MAX_UINT: return a > b ? a : b;
		case OP2_MIN_UINT: return a < b ? a : b;
		case OP2_SETE_INT: return a == b ? 0xFFFFFFFF : 0;
		case OP2_SETGT_INT: return ia > ib ? 0xFFFFFFFF : 0;
		case OP2_SETGE_INT: return ia >= ib ? 0xFFFFFFFF : 0;
		case OP2_SETNE_INT: return a != b ? 0xFFFFFFFF : 0;
		case OP2_SETGT_UINT: return a > b ? 0xFFFFFFFF : 0;
		case OP2_SETGE_UINT: return a >= b ? 0xFFFFFFFF : 0;
		case OP2_KILLGT_UINT: return kill(a > b);
		case OP2_KILLGE_UINT: return kill(a >= b);
		case OP2_KILLE_INT: return kill(a == b);
		case OP2_KILLGT_INT: return kill(ia > ib);
		case OP2_KILLGE_INT: return kill(ia >= ib);
		case OP2_KILLNE_INT: return kill(a != b);
		case OP2_PRED_SETE_INT: return pred(a == b);
		case OP2_PRED_SETGT_INT: return pred(ia > ib);
		case OP2_PRED_SETGE_INT: return pred(ia >= ib);
		case OP2_PRED_SETNE_INT: return pred(a != b);

		// DOT4_IEEE: one rounding of the sum, a NaN operand gives the
		// generated NaN [V console]
		// TODO: f_dot2/3/4 of gx2t_shader are one ULP off in effective
		// subtractions (GX2_TEST_PLAN.md level 4); the adder of the hardware
		// is not known
		case OP2_DOT4:
		case OP2_DOT4_IEEE: {
			double sum = 0;
			for (int i = 0; i < 4; i++) {
				if (is_nan(vec[i][0]) || is_nan(vec[i][1])) return GENERATED_NAN;
				double x = input(vec[i][0]), y = input(vec[i][1]);
				sum += inst.opcode == OP2_DOT4 ? mul_dx9(x, y) : x * y;
			}
			return result(sum);
		}
		// CUBE: the cube map face of the direction (x, y, z) in the first
		// sources of the vector slots (src0.zzxy, src1.yxzz). Slot x gets
		// the face coordinate T, y S, z twice the major axis, w the face
		// (+x, -x, +y, -y, +z, -z = 0-5); the shader divides S and T by the
		// major axis and adds 1.5 for the texture fetch. [R] AMD R600/R700
		// ISA (CUBE), with the face table of OpenGL (cube map selection);
		// [R] decaf has another sign of S for x major.
		case OP2_CUBE: {
			float x = as_float(vec[2][0]), y = as_float(vec[3][0]), z = as_float(vec[0][0]);
			float sc, tc, ma, face;
			if (std::fabs(z) >= std::fabs(x) && std::fabs(z) >= std::fabs(y)) {
				ma = z;
				sc = z < 0 ? -x : x;
				tc = -y;
				face = z < 0 ? 5 : 4;
			}
			else if (std::fabs(y) >= std::fabs(x)) {
				ma = y;
				sc = x;
				tc = y < 0 ? -z : z;
				face = y < 0 ? 3 : 2;
			}
			else {
				ma = x;
				sc = x < 0 ? z : -z;
				tc = -y;
				face = x < 0 ? 1 : 0;
			}
			float values[4] = {tc, sc, 2 * ma, face};
			return as_bits(values[inst.slot & 3]);
		}
		case OP2_MAX4: {
			double m = input(vec[0][0]);
			for (int i = 1; i < 4; i++) m = std::max(m, input(vec[i][0]));
			return result(m);
		}

		case OP2_MOVA_GPR_INT: mova(ia); return a;
		// TODO: EXP, LOG, RECIP, RECIPSQRT and SQRT are approximations on the
		// console (faithful, not correctly rounded: t_recip up to 0.78 ULP,
		// t_exp2 up to 3 ULP); the exact results below differ by 1-3 ULP
		// (GX2_TEST_PLAN.md level 4)
		case OP2_EXP_IEEE: return unary(std::exp2(fa));
		case OP2_LOG_IEEE: return is_nan(a) ? a : log2_result(std::log2(fa));
		case OP2_LOG_CLAMPED: {
			double r = std::log2(fa);
			if (std::isinf(r) && r < 0) r = -FLT_MAX;
			return is_nan(a) ? a : log2_result(r);
		}
		case OP2_RECIP_IEEE: return unary(1.0 / fa);
		case OP2_RECIP_CLAMPED:
		case OP2_RECIP_FF: {
			double r = 1.0 / fa;
			if (std::fabs(r) > FLT_MAX) r = r > 0 ? FLT_MAX : -FLT_MAX;
			return unary(r);
		}
		case OP2_RECIPSQRT_IEEE: return unary(1.0 / std::sqrt(fa));
		case OP2_RECIPSQRT_CLAMPED:
		case OP2_RECIPSQRT_FF: {
			double r = 1.0 / std::sqrt(fa);
			if (r > FLT_MAX) r = FLT_MAX;
			return unary(r);
		}
		case OP2_SQRT_IEEE: return unary(std::sqrt(fa));
		case OP2_FLT_TO_INT: return flt_to_int(fa);
		case OP2_INT_TO_FLT: return as_bits((float)ia);
		case OP2_UINT_TO_FLT: return as_bits((float)a);
		case OP2_SIN: return sin_cos(a, false);
		case OP2_COS: return sin_cos(a, true);
		case OP2_ASHR_INT: return (uint32_t)(ia >> (b & 31));
		case OP2_LSHR_INT: return a >> (b & 31);
		case OP2_LSHL_INT: return a << (b & 31);
		case OP2_MULLO_INT: return (uint32_t)((int64_t)ia * ib);
		case OP2_MULHI_INT: return (uint32_t)(((int64_t)ia * ib) >> 32);
		case OP2_MULLO_UINT: return (uint32_t)((uint64_t)a * b);
		case OP2_MULHI_UINT: return (uint32_t)(((uint64_t)a * b) >> 32);
		case OP2_FLT_TO_UINT: return flt_to_uint(fa);
	}

	warn_once(0x08000000 | inst.opcode, StringUtils::format("ALU OP2 instruction 0x%X not implemented", inst.opcode).c_str());
	*write = false;
	return 0;
}

uint32_t GPUShader::alu_op3(const AluInst &inst, const uint32_t *src) {
	double a = input(src[0]), b = input(src[1]), c = input(src[2]);
	// NaN operands in operand order; for MULADD_IEEE the NaN of 0 * inf comes
	// before a NaN in c [V console]
	auto muladd = [&](double product, double scale) -> uint32_t {
		bool dx9 = inst.opcode != OP3_MULADD_IEEE;
		if (dx9 && (a == 0 || b == 0)) return is_nan(src[2]) ? src[2] : result(c * scale);
		if (is_nan(src[0])) return src[0];
		if (is_nan(src[1])) return src[1];
		if (std::isnan(product)) return GENERATED_NAN;
		if (is_nan(src[2])) return src[2];
		return result(add_once(product, c) * scale);
	};
	switch (inst.opcode) {
		case OP3_MULADD: return muladd(mul_dx9(a, b), 1);
		case OP3_MULADD_M2: return muladd(mul_dx9(a, b), 2);
		case OP3_MULADD_M4: return muladd(mul_dx9(a, b), 4);
		case OP3_MULADD_D2: return muladd(mul_dx9(a, b), 0.5);
		// Fused
		// TODO: f_fma/f_muladd are one ULP off in some effective
		// subtractions (console rounds 0.5-0.7 ULP down, 0.5 + 2.5 ULP up)
		case OP3_MULADD_IEEE: return muladd(a * b, 1);
		case OP3_CNDE: return a == 0 ? src[1] : src[2];
		case OP3_CNDGT: return a > 0 ? src[1] : src[2];
		case OP3_CNDGE: return a >= 0 ? src[1] : src[2];
		case OP3_CNDE_INT: return src[0] == 0 ? src[1] : src[2];
		case OP3_CNDGT_INT: return (int32_t)src[0] > 0 ? src[1] : src[2];
		case OP3_CNDGE_INT: return (int32_t)src[0] >= 0 ? src[1] : src[2];
	}
	warn_once(0x09000000 | inst.opcode, StringUtils::format("ALU OP3 instruction 0x%X not implemented", inst.opcode).c_str());
	return 0;
}

// Vertex fetch clause: 16 bytes per instruction
void GPUShader::exec_vtx_clause(State &state, uint32_t addr, uint32_t count) {
	for (uint32_t i = 0; i < count; i++) {
		uint32_t base = state.program + addr * 8 + i * 16;
		uint64_t lo = read64(base);
		uint64_t hi = read64(base + 8);
		uint32_t word0 = lo & 0xFFFFFFFF;
		uint32_t word1 = lo >> 32;
		uint32_t word2 = hi & 0xFFFFFFFF;
		exec_vtx_fetch(state, word0, word1, word2);
	}
}

// The fields of a vertex fetch instruction but the index
void GPUShader::decode_fetch(uint32_t word0, uint32_t word1, uint32_t word2, Type type, GPUTextureUnit::VertexFetch *fetch) {
	// BUFFER_ID is relative to the resources of the shader stage, like
	// RESOURCE_ID: GX2 sets the attribute buffers at 320 + n and the
	// fetch shader reads them with BUFFER_ID 160 + n [RE run log].
	fetch->buffer = (word0 >> 8) & 0xFF;
	if (type != TYPE_PIXEL) fetch->buffer += 160;
	fetch->index = 0;
	fetch->use_const_fields = (word1 >> 21) & 1;
	fetch->format = (word1 >> 22) & 0x3F;
	fetch->num_format = (word1 >> 28) & 3;
	fetch->format_signed = (word1 >> 30) & 1;
	fetch->offset = word2 & 0xFFFF;
	fetch->endian = (word2 >> 16) & 3;
}

// One vertex fetch instruction, from a vertex fetch clause or a texture
// clause (TEX_INST 0 = VTX_FETCH: a pixel shader reads a uniform block with a
// dynamic index this way)
void GPUShader::exec_vtx_fetch(State &state, uint32_t word0, uint32_t word1, uint32_t word2) {
	// VC_INST: 0 = FETCH, 1 = SEMANTIC. A semantic fetch (GX2 fetch
	// shaders) names a semantic id in place of the destination GPR. The
	// vertex shader input GPR n + 1 has the semantic id in
	// SQ_VTX_SEMANTIC_n [R: decaf, R6xx register reference].
	uint32_t inst = word0 & 0x1F;
	uint32_t dst = word1 & 0x7F;
	if (inst == 1) {
		uint32_t semantic = word1 & 0xFF;
		bool found = false;
		for (uint32_t n = 0; n < 32 && !found; n++) {
			if ((state.context->regs[(VTX_SEMANTIC_BASE + n * 4) / 4] & 0xFF) == semantic) {
				dst = n + 1;
				found = true;
			}
		}
		if (!found) return;
	}
	else if (inst != 0) {
		warn_once(0x0A000000 | inst, StringUtils::format("VTX instruction %i not implemented", inst).c_str());
		return;
	}

	GPUTextureUnit::VertexFetch fetch;
	decode_fetch(word0, word1, word2, state.type, &fetch);
	uint32_t src_gpr = (word0 >> 16) & 0x7F;
	uint32_t src_sel = (word0 >> 24) & 3;
	fetch.index = state.gpr[src_gpr].v[src_sel];
	// FETCH_TYPE (6-5): 0 = vertex data (+ SQ_VTX_BASE_VTX_LOC), 1 = instance
	// data (+ SQ_VTX_START_INST_LOC), 2 = no index offset [R] R6xx/R7xx ISA;
	// GX2DrawIndexedEx sets the base vertex there [V console, gx2t_raster
	// indexed_base4]
	uint32_t fetch_type = (word0 >> 5) & 3;
	if (fetch_type == 0) fetch.index += state.context->regs[VTX_BASE_VTX_LOC / 4];
	else if (fetch_type == 1) fetch.index += state.context->regs[VTX_START_INST_LOC / 4];

	uint32_t data[4];
	if (!textures->fetch_vertex(state.context->regs, fetch, data)) return;

	// SEL_1 is the integer 1 for integer data (NUM_FORMAT_ALL INT) [V
	// gx2t_vertex fmt_8_uint]
	uint32_t one = fetch.num_format == GPUTextureUnit::NUM_INT ? 1 : FLOAT_ONE;
	uint32_t sel[4] = {(word1 >> 9) & 7, (word1 >> 12) & 7, (word1 >> 15) & 7, (word1 >> 18) & 7};
	for (int c = 0; c < 4; c++) {
		if (sel[c] < 4) state.gpr[dst].v[c] = data[sel[c]];
		else if (sel[c] == 4) state.gpr[dst].v[c] = 0;
		else if (sel[c] == 5) state.gpr[dst].v[c] = one;
	}
	state.interpolated[dst / 64] &= ~(1ull << (dst % 64));
}

// Texture clause: 16 bytes per instruction
// Executes a texture clause for one pixel or vertex (lane_index -1) or for
// the pixels of a quad at the clause (lane_index: their position, 0-3).
// The derivatives of a coordinate are the differences in the quad: in x
// pixel 1 - pixel 0 (pixel 3 - pixel 2 if one is missing), in y pixel 2 -
// pixel 0 (pixel 3 - pixel 1), the same for the four pixels [V console
// gx2t_texture mip_deriv_quad, qlod_quad: one LOD per quad].
void GPUShader::exec_tex_clause(State *const *lanes, uint32_t count_lanes, const int *lane_index, uint32_t addr,
	uint32_t count)
{
	State &first = *lanes[0];
	bool quad = lane_index[0] >= 0;
	for (uint32_t i = 0; i < count; i++) {
		uint32_t base = first.program + addr * 8 + i * 16;
		uint64_t lo = read64(base);
		uint64_t hi = read64(base + 8);
		uint32_t word0 = lo & 0xFFFFFFFF;
		uint32_t word1 = lo >> 32;
		uint32_t word2 = hi & 0xFFFFFFFF;

		if ((word0 & 0x1F) == TEX_VTX_FETCH) {
			for (uint32_t l = 0; l < count_lanes; l++) exec_vtx_fetch(*lanes[l], word0, word1, word2);
			continue;
		}

		GPUTextureUnit::TextureFetch fetches[4];
		float coords[4][4];
		bool present[4] = {false, false, false, false};
		uint32_t src_gpr = (word0 >> 16) & 0x7F;
		uint32_t src_sel[4] = {(word2 >> 20) & 7, (word2 >> 23) & 7, (word2 >> 26) & 7, (word2 >> 29) & 7};
		for (uint32_t l = 0; l < count_lanes; l++) {
			State &state = *lanes[l];
			GPUTextureUnit::TextureFetch &fetch = fetches[l];
			fetch.inst = word0 & 0x1F;
			fetch.resource = (word0 >> 8) & 0xFF;
			fetch.sampler = (word2 >> 15) & 0x1F;
			if (state.type != TYPE_PIXEL) {
				fetch.resource += 160; // [R] resources of the vertex shader start at 160
				fetch.sampler += 18; // samplers of the vertex shader start at 18
			}
			for (int c = 0; c < 4; c++) {
				uint32_t s = src_sel[c];
				if (s < 4) fetch.coord[c] = as_float(state.gpr[src_gpr].v[s]);
				else fetch.coord[c] = s == 5 ? 1.0f : 0.0f;
				fetch.coord_bits[c] = s < 4 ? state.gpr[src_gpr].v[s] : 0;
				fetch.normalized[c] = (word1 >> (28 + c)) & 1; // COORD_TYPE: 1 = normalized
			}
			fetch.interpolated = state.type == TYPE_PIXEL && ((state.interpolated[src_gpr / 64] >> (src_gpr % 64)) & 1);
			fetch.offset[0] = ((int32_t)(word2 << 27)) >> 28; // 5 bit signed, in half texels
			fetch.offset[1] = ((int32_t)(word2 << 22)) >> 28;
			fetch.offset[2] = ((int32_t)(word2 << 17)) >> 28;
			if (quad) {
				present[lane_index[l]] = true;
				for (int c = 0; c < 4; c++) coords[lane_index[l]][c] = fetch.coord[c];
			}
		}
		uint32_t inst = word0 & 0x1F;

		// SET_GRADIENTS_H/V: the derivatives of the coordinate in x and y
		// for the SAMPLE_G* instructions that follow [R R700 ISA]
		if (inst == TEX_SET_GRADIENTS_H || inst == TEX_SET_GRADIENTS_V) {
			for (uint32_t l = 0; l < count_lanes; l++) {
				for (int c = 0; c < 4; c++) lanes[l]->gradients[inst - TEX_SET_GRADIENTS_H][c] = fetches[l].coord[c];
			}
			continue;
		}

		float derivatives[2][4];
		for (int c = 0; c < 4; c++) {
			float dx = 0, dy = 0;
			if (present[0] && present[1]) dx = coords[1][c] - coords[0][c];
			else if (present[2] && present[3]) dx = coords[3][c] - coords[2][c];
			if (present[0] && present[2]) dy = coords[2][c] - coords[0][c];
			else if (present[1] && present[3]) dy = coords[3][c] - coords[1][c];
			derivatives[0][c] = dx;
			derivatives[1][c] = dy;
		}

		uint32_t dst = word1 & 0x7F;
		uint32_t sel[4] = {(word1 >> 9) & 7, (word1 >> 12) & 7, (word1 >> 15) & 7, (word1 >> 18) & 7};
		for (uint32_t l = 0; l < count_lanes; l++) {
			State &state = *lanes[l];
			GPUTextureUnit::TextureFetch &fetch = fetches[l];
			for (int c = 0; c < 4; c++) {
				fetch.gradients[0][c] = state.gradients[0][c];
				fetch.gradients[1][c] = state.gradients[1][c];
				fetch.derivatives[0][c] = derivatives[0][c];
				fetch.derivatives[1][c] = derivatives[1][c];
			}
			fetch.quad = quad;

			uint32_t data[4];
			if (inst == TEX_GET_GRADIENTS_H || inst == TEX_GET_GRADIENTS_V) {
				// [R R700 ISA] the derivatives of the source in x or y
				for (int c = 0; c < 4; c++) data[c] = as_bits(derivatives[inst - TEX_GET_GRADIENTS_H][c]);
			}
			else if (!textures->fetch_texture(state.context->regs, fetch, data)) {
				warn_once(0x0B000000 | inst, StringUtils::format("TEX instruction %i not implemented", inst).c_str());
				continue;
			}

			for (int c = 0; c < 4; c++) {
				if (sel[c] < 4) state.gpr[dst].v[c] = data[sel[c]];
				else if (sel[c] == 4) state.gpr[dst].v[c] = 0;
				else if (sel[c] == 5) state.gpr[dst].v[c] = FLOAT_ONE;
			}
			state.interpolated[dst / 64] &= ~(1ull << (dst % 64));
		}
	}
}
