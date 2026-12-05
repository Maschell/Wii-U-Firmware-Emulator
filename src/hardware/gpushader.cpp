#include "hardware/gpushader.h"
#include "hardware/gputexture.h"

#include "common/logger.h"
#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>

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

// DX9 multiplication: 0 * anything = 0
static float mul_dx9(float a, float b) {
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

void GPUShader::run(const Context &context, Type type, uint32_t program, GPUVector *gpr, Exports *exports) {
	State state;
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

	uint32_t pc = 0;
	for (uint32_t i = 0; i < MAX_INSTRUCTIONS; i++) {
		if (!exec_cf(state, pc)) return;
	}
	warn_once(0x01000000, "instruction limit reached, endless loop?");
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
			if (state.active) exec_tex_clause(state, addr, count);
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

		case CF_JUMP:
			pop(pop_count);
			if (!state.active || !condition) pc = addr;
			break;

		case CF_ELSE:
			pop(pop_count);
			state.active = !state.active && (state.stack.empty() || state.stack.back());
			if (!state.active) pc = addr;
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
			else if (index != 61) {
				warn_once(0x04000000 | index, StringUtils::format("pixel export %i not implemented", index).c_str());
			}
		}
		else {
			warn_once(0x05000000 | type, StringUtils::format("export type %i not implemented", type).c_str());
		}
	}
}

bool GPUShader::is_trans_only(const AluInst &inst) {
	if (inst.op3) return false;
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

		// OMOD and CLAMP apply to float results
		bool is_float = inst.op3 ? inst.opcode < OP3_CNDE_INT : inst.opcode < OP2_PRED_SETGT_UINT ||
			(inst.opcode >= OP2_DOT4 && inst.opcode <= OP2_MAX4) ||
			(inst.opcode >= OP2_EXP_IEEE && inst.opcode <= OP2_SQRT_IEEE) ||
			inst.opcode == OP2_INT_TO_FLT || inst.opcode == OP2_UINT_TO_FLT ||
			inst.opcode == OP2_SIN || inst.opcode == OP2_COS;
		if (!inst.op3 && is_float) {
			uint32_t omod = (inst.word1 >> 5) & 3;
			float f = as_float(value);
			if (omod == 1) f *= 2;
			else if (omod == 2) f *= 4;
			else if (omod == 3) f /= 2;
			if (omod) value = as_bits(f);
		}
		if ((inst.word1 >> 31) && is_float) {
			float f = as_float(value);
			if (!(f > 0)) f = 0;
			if (f > 1) f = 1;
			value = as_bits(f);
		}

		// PRED_SEL: 0 = always, 2 = predicate false, 3 = predicate true
		uint32_t pred_sel = (inst.word0 >> 29) & 3;
		if (pred_sel == 2 && state.predicate) write = false;
		if (pred_sel == 3 && !state.predicate) write = false;
		if (!inst.op3 && !(inst.word1 & 0x10)) write = false;

		uint32_t gpr = (inst.word1 >> 21) & 0x7F;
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
		}
	}
	state.pv = pv;
	state.ps = ps;
}

uint32_t GPUShader::alu_op2(State &state, const AluInst &inst, const uint32_t *src, const uint32_t (*vec)[2], bool *write) {
	uint32_t a = src[0], b = src[1];
	float fa = as_float(a), fb = as_float(b);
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
	auto mova = [&](int32_t value) {
		if (value < -256) value = -256;
		if (value > 255) value = 255;
		state.ar[(inst.word1 >> 29) & 3] = value;
	};

	switch (inst.opcode) {
		case OP2_ADD: return as_bits(fa + fb);
		case OP2_MUL: return as_bits(mul_dx9(fa, fb));
		case OP2_MUL_IEEE: return as_bits(fa * fb);
		case OP2_MAX: return as_bits(fa >= fb ? fa : fb);
		case OP2_MIN: return as_bits(fa < fb ? fa : fb);
		case OP2_MAX_DX10: return as_bits(std::fmax(fa, fb));
		case OP2_MIN_DX10: return as_bits(std::fmin(fa, fb));
		case OP2_SETE: return fa == fb ? FLOAT_ONE : 0;
		case OP2_SETGT: return fa > fb ? FLOAT_ONE : 0;
		case OP2_SETGE: return fa >= fb ? FLOAT_ONE : 0;
		case OP2_SETNE: return fa != fb ? FLOAT_ONE : 0;
		case OP2_SETE_DX10: return fa == fb ? 0xFFFFFFFF : 0;
		case OP2_SETGT_DX10: return fa > fb ? 0xFFFFFFFF : 0;
		case OP2_SETGE_DX10: return fa >= fb ? 0xFFFFFFFF : 0;
		case OP2_SETNE_DX10: return fa != fb ? 0xFFFFFFFF : 0;
		case OP2_FRACT: return as_bits(fa - std::floor(fa));
		case OP2_TRUNC: return as_bits(std::trunc(fa));
		case OP2_CEIL: return as_bits(std::ceil(fa));
		case OP2_RNDNE: return as_bits(std::nearbyint(fa));
		case OP2_FLOOR: return as_bits(std::floor(fa));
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
		case OP2_PRED_SETE_INT: return pred(a == b);
		case OP2_PRED_SETGT_INT: return pred(ia > ib);
		case OP2_PRED_SETGE_INT: return pred(ia >= ib);
		case OP2_PRED_SETNE_INT: return pred(a != b);

		case OP2_DOT4:
		case OP2_DOT4_IEEE: {
			float sum = 0;
			for (int i = 0; i < 4; i++) {
				float x = as_float(vec[i][0]), y = as_float(vec[i][1]);
				sum += inst.opcode == OP2_DOT4 ? mul_dx9(x, y) : x * y;
			}
			return as_bits(sum);
		}
		case OP2_MAX4: {
			float m = as_float(vec[0][0]);
			for (int i = 1; i < 4; i++) m = std::max(m, as_float(vec[i][0]));
			return as_bits(m);
		}

		case OP2_MOVA_GPR_INT: mova(ia); return a;
		case OP2_EXP_IEEE: return as_bits(std::exp2(fa));
		case OP2_LOG_IEEE: return as_bits(std::log2(fa));
		case OP2_LOG_CLAMPED: {
			float r = std::log2(fa);
			if (std::isinf(r) && r < 0) r = -3.402823466e+38f;
			return as_bits(r);
		}
		case OP2_RECIP_IEEE: return as_bits(1.0f / fa);
		case OP2_RECIP_CLAMPED:
		case OP2_RECIP_FF: {
			float r = 1.0f / fa;
			if (std::isinf(r)) r = r > 0 ? 3.402823466e+38f : -3.402823466e+38f;
			return as_bits(r);
		}
		case OP2_RECIPSQRT_IEEE: return as_bits(1.0f / std::sqrt(fa));
		case OP2_RECIPSQRT_CLAMPED:
		case OP2_RECIPSQRT_FF: {
			float r = 1.0f / std::sqrt(fa);
			if (std::isinf(r)) r = 3.402823466e+38f;
			return as_bits(r);
		}
		case OP2_SQRT_IEEE: return as_bits(std::sqrt(fa));
		case OP2_FLT_TO_INT: return flt_to_int(fa);
		case OP2_INT_TO_FLT: return as_bits((float)ia);
		case OP2_UINT_TO_FLT: return as_bits((float)a);
		case OP2_SIN: return as_bits(std::sin(fa));
		case OP2_COS: return as_bits(std::cos(fa));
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
	float a = as_float(src[0]), b = as_float(src[1]), c = as_float(src[2]);
	switch (inst.opcode) {
		case OP3_MULADD: return as_bits(mul_dx9(a, b) + c);
		case OP3_MULADD_M2: return as_bits((mul_dx9(a, b) + c) * 2);
		case OP3_MULADD_M4: return as_bits((mul_dx9(a, b) + c) * 4);
		case OP3_MULADD_D2: return as_bits((mul_dx9(a, b) + c) / 2);
		case OP3_MULADD_IEEE: return as_bits(a * b + c);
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
			if (!found) continue;
		}
		else if (inst != 0) {
			warn_once(0x0A000000 | inst, StringUtils::format("VTX instruction %i not implemented", inst).c_str());
			continue;
		}

		GPUTextureUnit::VertexFetch fetch;
		// BUFFER_ID is relative to the resources of the shader stage, like
		// RESOURCE_ID: GX2 sets the attribute buffers at 320 + n and the
		// fetch shader reads them with BUFFER_ID 160 + n [RE run log].
		fetch.buffer = (word0 >> 8) & 0xFF;
		if (state.type != TYPE_PIXEL) fetch.buffer += 160;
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
		fetch.use_const_fields = (word1 >> 21) & 1;
		fetch.format = (word1 >> 22) & 0x3F;
		fetch.num_format = (word1 >> 28) & 3;
		fetch.format_signed = (word1 >> 30) & 1;
		fetch.offset = word2 & 0xFFFF;
		fetch.endian = (word2 >> 16) & 3;

		uint32_t data[4];
		if (!textures->fetch_vertex(state.context->regs, fetch, data)) continue;

		uint32_t sel[4] = {(word1 >> 9) & 7, (word1 >> 12) & 7, (word1 >> 15) & 7, (word1 >> 18) & 7};
		for (int c = 0; c < 4; c++) {
			if (sel[c] < 4) state.gpr[dst].v[c] = data[sel[c]];
			else if (sel[c] == 4) state.gpr[dst].v[c] = 0;
			else if (sel[c] == 5) state.gpr[dst].v[c] = FLOAT_ONE;
		}
	}
}

// Texture clause: 16 bytes per instruction
void GPUShader::exec_tex_clause(State &state, uint32_t addr, uint32_t count) {
	for (uint32_t i = 0; i < count; i++) {
		uint32_t base = state.program + addr * 8 + i * 16;
		uint64_t lo = read64(base);
		uint64_t hi = read64(base + 8);
		uint32_t word0 = lo & 0xFFFFFFFF;
		uint32_t word1 = lo >> 32;
		uint32_t word2 = hi & 0xFFFFFFFF;

		GPUTextureUnit::TextureFetch fetch;
		fetch.inst = word0 & 0x1F;
		fetch.resource = (word0 >> 8) & 0xFF;
		fetch.sampler = (word2 >> 15) & 0x1F;
		if (state.type != TYPE_PIXEL) {
			fetch.resource += 160; // [R] resources of the vertex shader start at 160
			fetch.sampler += 18; // samplers of the vertex shader start at 18
		}
		uint32_t src_gpr = (word0 >> 16) & 0x7F;
		uint32_t src_sel[4] = {(word2 >> 20) & 7, (word2 >> 23) & 7, (word2 >> 26) & 7, (word2 >> 29) & 7};
		for (int c = 0; c < 4; c++) {
			uint32_t s = src_sel[c];
			if (s < 4) fetch.coord[c] = as_float(state.gpr[src_gpr].v[s]);
			else fetch.coord[c] = s == 5 ? 1.0f : 0.0f;
			fetch.coord_bits[c] = s < 4 ? state.gpr[src_gpr].v[s] : 0;
			fetch.normalized[c] = (word1 >> (28 + c)) & 1; // COORD_TYPE: 1 = normalized
		}
		fetch.offset[0] = ((int32_t)(word2 << 27)) >> 28; // 5 bit signed, in half texels
		fetch.offset[1] = ((int32_t)(word2 << 22)) >> 28;
		fetch.offset[2] = ((int32_t)(word2 << 17)) >> 28;

		uint32_t data[4];
		if (!textures->fetch_texture(state.context->regs, fetch, data)) {
			warn_once(0x0B000000 | fetch.inst, StringUtils::format("TEX instruction %i not implemented", fetch.inst).c_str());
			continue;
		}

		uint32_t dst = word1 & 0x7F;
		uint32_t sel[4] = {(word1 >> 9) & 7, (word1 >> 12) & 7, (word1 >> 15) & 7, (word1 >> 18) & 7};
		for (int c = 0; c < 4; c++) {
			if (sel[c] < 4) state.gpr[dst].v[c] = data[sel[c]];
			else if (sel[c] == 4) state.gpr[dst].v[c] = 0;
			else if (sel[c] == 5) state.gpr[dst].v[c] = FLOAT_ONE;
		}
	}
}
