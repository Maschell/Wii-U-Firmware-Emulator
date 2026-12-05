#include "hardware/gpuspirv.h"
#include "hardware/gpubackend.h"
#include "hardware/gpuregs.h"
#include "hardware/gputexture.h"

#include "common/spirv.h"
#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>
#include <memory>

#include <cstring>


typedef SPIRVModule S;

// CF_INST (word1 bits 29-23) and CF_ALU_INST (word1 bits 29-26)
// [R: AMD R700-Family Instruction Set Architecture], as in GPUShader
enum {
	CF_NOP = 0,
	CF_TEX = 1,
	CF_VTX = 2,
	CF_VTX_TC = 3,
	CF_JUMP = 10,
	CF_PUSH = 11,
	CF_ELSE = 13,
	CF_POP = 14,
	CF_CALL = 18,
	CF_CALL_FS = 19,
	CF_RETURN = 20,
	CF_KILL = 24,
	CF_EXPORT = 39,
	CF_EXPORT_DONE = 40
};

enum {
	CF_ALU = 8,
	CF_ALU_PUSH_BEFORE = 9,
	CF_ALU_POP_AFTER = 10,
	CF_ALU_POP2_AFTER = 11,
	CF_ALU_ELSE_AFTER = 15
};

enum {
	OP2_ADD = 0x00,
	OP2_MUL = 0x01,
	OP2_MUL_IEEE = 0x02,
	OP2_MAX = 0x03,
	OP2_MIN = 0x04,
	OP2_MAX_DX10 = 0x05,
	OP2_MIN_DX10 = 0x06,
	OP2_SETE = 0x08,
	OP2_SETGT = 0x09,
	OP2_SETGE = 0x0A,
	OP2_SETNE = 0x0B,
	OP2_SETE_DX10 = 0x0C,
	OP2_SETGT_DX10 = 0x0D,
	OP2_SETGE_DX10 = 0x0E,
	OP2_SETNE_DX10 = 0x0F,
	OP2_FRACT = 0x10,
	OP2_TRUNC = 0x11,
	OP2_CEIL = 0x12,
	OP2_RNDNE = 0x13,
	OP2_FLOOR = 0x14,
	OP2_MOVA = 0x15,
	OP2_MOVA_FLOOR = 0x16,
	OP2_MOVA_INT = 0x18,
	OP2_MOV = 0x19,
	OP2_NOP = 0x1A,
	OP2_PRED_SETGT_UINT = 0x1E,
	OP2_PRED_SETGE_UINT = 0x1F,
	OP2_PRED_SETE = 0x20,
	OP2_PRED_SETGT = 0x21,
	OP2_PRED_SETGE = 0x22,
	OP2_PRED_SETNE = 0x23,
	OP2_KILLE = 0x2C,
	OP2_KILLGT = 0x2D,
	OP2_KILLGE = 0x2E,
	OP2_KILLNE = 0x2F,
	OP2_AND_INT = 0x30,
	OP2_OR_INT = 0x31,
	OP2_XOR_INT = 0x32,
	OP2_NOT_INT = 0x33,
	OP2_ADD_INT = 0x34,
	OP2_SUB_INT = 0x35,
	OP2_MAX_INT = 0x36,
	OP2_MIN_INT = 0x37,
	OP2_MAX_UINT = 0x38,
	OP2_MIN_UINT = 0x39,
	OP2_SETE_INT = 0x3A,
	OP2_SETGT_INT = 0x3B,
	OP2_SETGE_INT = 0x3C,
	OP2_SETNE_INT = 0x3D,
	OP2_SETGT_UINT = 0x3E,
	OP2_SETGE_UINT = 0x3F,
	OP2_PRED_SETE_INT = 0x42,
	OP2_PRED_SETGT_INT = 0x43,
	OP2_PRED_SETGE_INT = 0x44,
	OP2_PRED_SETNE_INT = 0x45,
	OP2_DOT4 = 0x50,
	OP2_DOT4_IEEE = 0x51,
	OP2_MAX4 = 0x53,
	OP2_MOVA_GPR_INT = 0x60,
	OP2_EXP_IEEE = 0x61,
	OP2_LOG_CLAMPED = 0x62,
	OP2_LOG_IEEE = 0x63,
	OP2_RECIP_CLAMPED = 0x64,
	OP2_RECIP_FF = 0x65,
	OP2_RECIP_IEEE = 0x66,
	OP2_RECIPSQRT_CLAMPED = 0x67,
	OP2_RECIPSQRT_FF = 0x68,
	OP2_RECIPSQRT_IEEE = 0x69,
	OP2_SQRT_IEEE = 0x6A,
	OP2_FLT_TO_INT = 0x6B,
	OP2_INT_TO_FLT = 0x6C,
	OP2_UINT_TO_FLT = 0x6D,
	OP2_SIN = 0x6E,
	OP2_COS = 0x6F,
	OP2_ASHR_INT = 0x70,
	OP2_LSHR_INT = 0x71,
	OP2_LSHL_INT = 0x72,
	OP2_MULLO_INT = 0x73,
	OP2_MULHI_INT = 0x74,
	OP2_MULLO_UINT = 0x75,
	OP2_MULHI_UINT = 0x76,
	OP2_FLT_TO_UINT = 0x79
};

enum {
	OP3_MULADD = 0x10,
	OP3_MULADD_M2 = 0x11,
	OP3_MULADD_M4 = 0x12,
	OP3_MULADD_D2 = 0x13,
	OP3_MULADD_IEEE = 0x14,
	OP3_CNDE = 0x18,
	OP3_CNDGT = 0x19,
	OP3_CNDGE = 0x1A,
	OP3_CNDE_INT = 0x1C,
	OP3_CNDGT_INT = 0x1D,
	OP3_CNDGE_INT = 0x1E
};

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

// TEX_INST
static const uint32_t TEX_LD = 0x03;
static const uint32_t TEX_GET_RESINFO = 0x04;
static const uint32_t TEX_SAMPLE = 0x10;
static const uint32_t TEX_SAMPLE_LZ = 0x13;

// Resources (SQ_TEX_RESOURCE_WORD6 TYPE) and texture dimensions
static const uint32_t RESOURCE_TEXTURE = 2;
static const uint32_t RESOURCE_BUFFER = 3;
static const uint32_t DIM_1D = 0;
static const uint32_t DIM_1D_ARRAY = 4;
static const uint32_t DIM_2D_ARRAY = 5;

static const uint32_t FLOAT_ONE = 0x3F800000;
static const uint32_t MAX_CF = 0x1000; // CF instructions of a program
static const uint32_t STACK_SIZE = 32;
static const uint32_t MAX_GPRS = 128;
static const float FLOAT_MAX = 3.402823466e+38f;

static uint32_t swap32(uint32_t value) {
	return (value >> 24) | ((value >> 8) & 0xFF00) | ((value << 8) & 0xFF0000) | (value << 24);
}


bool GPUShaderTranslator::KcacheWindows::operator==(const KcacheWindows &other) const {
	return pixel == other.pixel && memcmp(bank, other.bank, sizeof(bank)) == 0 &&
		memcmp(mode, other.mode, sizeof(mode)) == 0 && memcmp(addr, other.addr, sizeof(addr)) == 0;
}


GPUShaderTranslator::GPUShaderTranslator(PhysicalMemory *physmem, GPUWarnings *warnings) {
	this->physmem = physmem;
	this->warnings = warnings;
	m = nullptr;
}

void GPUShaderTranslator::warn(uint32_t key, const char *message) {
	warnings->warn(key, message);
}

uint32_t GPUShaderTranslator::reg(uint32_t offset) {
	uint32_t value = regs[offset / 4];
	for (auto &dep : program->regs) {
		if (dep.first == offset) return value;
	}
	program->regs.push_back(std::make_pair(offset, value));
	return value;
}

// Shader code is little endian, like in the interpreter
uint64_t GPUShaderTranslator::read64(uint32_t addr) {
	code_words.insert(addr);
	uint32_t lo = swap32(physmem->read<uint32_t>(addr));
	uint32_t hi = swap32(physmem->read<uint32_t>(addr + 4));
	return lo | ((uint64_t)hi << 32);
}

bool GPUShaderTranslator::matches(const Program &program, const uint32_t *regs) {
	for (auto &dep : program.regs) {
		if (regs[dep.first / 4] != dep.second) return false;
	}
	std::vector<uint8_t> bytes;
	for (auto &range : program.code) {
		bytes.resize(range.second.size());
		physmem->read(range.first, bytes.data(), bytes.size());
		if (bytes != range.second) return false;
	}
	return true;
}


// Helpers

uint32_t GPUShaderTranslator::c(uint32_t value) {
	return m->const_uint(value);
}

uint32_t GPUShaderTranslator::cf(float value) {
	return m->const_float(value);
}

uint32_t GPUShaderTranslator::load(uint32_t type, uint32_t pointer) {
	return m->op(S::OpLoad, type, {pointer});
}

void GPUShaderTranslator::store(uint32_t pointer, uint32_t value) {
	m->op_void(S::OpStore, {pointer, value});
}

uint32_t GPUShaderTranslator::as_float(uint32_t value) {
	return m->op(S::OpBitcast, t_float, {value});
}

uint32_t GPUShaderTranslator::as_uint(uint32_t value) {
	return m->op(S::OpBitcast, t_uint, {value});
}

uint32_t GPUShaderTranslator::select(uint32_t cond, uint32_t a, uint32_t b) {
	return m->op(S::OpSelect, t_uint, {cond, a, b});
}

uint32_t GPUShaderTranslator::data(uint32_t index) {
	uint32_t ptr = m->op(S::OpAccessChain, m->type_pointer(S::STORAGE_BUFFER, t_uint), {v_data, c(0), index});
	return load(t_uint, ptr);
}

uint32_t GPUShaderTranslator::data_float(uint32_t index) {
	return as_float(data(index));
}

uint32_t GPUShaderTranslator::gpr_pointer(uint32_t index, int chan) {
	if (chan < 0) return m->op(S::OpAccessChain, p_uvec4_private, {v_gpr, index});
	return m->op(S::OpAccessChain, p_uint_private, {v_gpr, index, c(chan)});
}

uint32_t GPUShaderTranslator::private_var(uint32_t type) {
	return m->variable(m->type_pointer(S::STORAGE_PRIVATE, type), S::STORAGE_PRIVATE);
}

void GPUShaderTranslator::begin_if(uint32_t cond) {
	uint32_t then = m->id(), merge = m->id();
	m->op_void(S::OpSelectionMerge, {merge, 0});
	m->op_void(S::OpBranchConditional, {cond, then, merge});
	m->label(then);
	merges.push_back(merge);
}

void GPUShaderTranslator::end_if() {
	uint32_t merge = merges.back();
	merges.pop_back();
	m->op_void(S::OpBranch, {merge});
	m->label(merge);
}

void GPUShaderTranslator::kill_if(uint32_t cond) {
	uint32_t kill = m->id(), merge = m->id();
	m->op_void(S::OpSelectionMerge, {merge, 0});
	m->op_void(S::OpBranchConditional, {cond, kill, merge});
	m->label(kill);
	m->op_void(S::OpKill, {});
	m->label(merge);
}


// Module setup: types, the draw data and the interpreter state as private
// variables
void GPUShaderTranslator::begin_module(bool pixel) {
	this->pixel = pixel;
	m->capability(1); // Shader

	t_void = m->type_void();
	t_bool = m->type_bool();
	t_uint = m->type_uint();
	t_int = m->type_int();
	t_float = m->type_float();
	t_uvec4 = m->type_vector(t_uint, 4);
	t_vec4 = m->type_vector(t_float, 4);
	t_vec3 = m->type_vector(t_float, 3);
	t_ivec3 = m->type_vector(t_int, 3);
	t_fn_void = m->type_function(t_void);
	p_uint_private = m->type_pointer(S::STORAGE_PRIVATE, t_uint);
	p_uvec4_private = m->type_pointer(S::STORAGE_PRIVATE, t_uvec4);
	p_bool_private = m->type_pointer(S::STORAGE_PRIVATE, t_bool);
	p_int_private = m->type_pointer(S::STORAGE_PRIVATE, t_int);
	p_uint_function = m->type_pointer(S::STORAGE_FUNCTION, t_uint);
	p_bool_function = m->type_pointer(S::STORAGE_FUNCTION, t_bool);

	uint32_t t_words = m->type_runtime_array(t_uint);
	m->decorate(t_words, S::DECORATION_ARRAY_STRIDE, {4});
	uint32_t t_block = m->type_struct({t_words});
	m->decorate(t_block, S::DECORATION_BLOCK);
	m->member_decorate(t_block, 0, S::DECORATION_OFFSET, {0});
	m->member_decorate(t_block, 0, S::DECORATION_NON_WRITABLE);
	v_data = m->variable(m->type_pointer(S::STORAGE_BUFFER, t_block), S::STORAGE_BUFFER);
	m->decorate(v_data, S::DECORATION_DESCRIPTOR_SET, {0});
	m->decorate(v_data, S::DECORATION_BINDING, {0});
	m->name(v_data, "draw_data");

	v_gpr = private_var(m->type_array(t_uvec4, MAX_GPRS));
	m->name(v_gpr, "R");
	v_active = private_var(t_bool);
	v_predicate = private_var(t_bool);
	v_killed = private_var(t_bool);
	v_ar = private_var(m->type_array(t_int, 4));
	v_pv = private_var(m->type_array(t_uint, 4));
	v_ps = private_var(t_uint);
	v_pos = private_var(m->type_array(t_uvec4, 4));
	v_param = private_var(m->type_array(t_uvec4, 32));
	v_pixel = private_var(m->type_array(t_uvec4, 8));
	v_pos_mask = private_var(t_uint);
	v_param_mask = private_var(t_uint);
	v_pixel_mask = private_var(t_uint);

	for (uint32_t i = 0; i < MAX_TEXTURES; i++) v_textures[i] = 0;
	fetch_function = 0;
}

// Interpreter state at the start of an invocation
void GPUShaderTranslator::init_state() {
	store(v_gpr, m->const_null(m->type_array(t_uvec4, MAX_GPRS)));
	store(v_active, m->const_bool(true));
	store(v_predicate, m->const_bool(false));
	store(v_killed, m->const_bool(false));
	store(v_ar, m->const_null(m->type_array(t_int, 4)));
	store(v_pv, m->const_null(m->type_array(t_uint, 4)));
	store(v_ps, c(0));
	store(v_pos_mask, c(0));
	store(v_param_mask, c(0));
	store(v_pixel_mask, c(0));
}

uint32_t GPUShaderTranslator::buffer_slot(uint32_t resource) {
	for (size_t i = 0; i < program->buffers.size(); i++) {
		if (program->buffers[i] == resource) return i;
	}
	if (program->buffers.size() >= MAX_BUFFERS) return MAX_BUFFERS;
	program->buffers.push_back(resource);
	return program->buffers.size() - 1;
}

// The image variable is declared in the module that uses the slot
uint32_t GPUShaderTranslator::texture_slot(uint32_t resource, uint32_t sampler) {
	uint32_t slot = MAX_TEXTURES;
	for (size_t i = 0; i < program->textures.size(); i++) {
		if (program->textures[i].resource == resource && program->textures[i].sampler == sampler) slot = i;
	}
	if (slot == MAX_TEXTURES) {
		if (program->textures.size() >= MAX_TEXTURES) return MAX_TEXTURES;
		TextureSlot texture = {resource, sampler};
		program->textures.push_back(texture);
		slot = program->textures.size() - 1;
	}
	if (!v_textures[slot]) {
		uint32_t t_image = m->type_sampled_image(m->type_image_2d_array(t_float));
		v_textures[slot] = m->variable(m->type_pointer(S::STORAGE_UNIFORM_CONSTANT, t_image), S::STORAGE_UNIFORM_CONSTANT);
		m->decorate(v_textures[slot], S::DECORATION_DESCRIPTOR_SET, {0});
		m->decorate(v_textures[slot], S::DECORATION_BINDING, {1 + slot});
	}
	return slot;
}


// CF programs

// The CF instructions that can be reached from the start
void GPUShaderTranslator::scan_program(uint32_t program, std::set<uint32_t> &reachable) {
	std::vector<uint32_t> pending = {0};
	while (!pending.empty()) {
		uint32_t pc = pending.back();
		pending.pop_back();
		if (pc >= MAX_CF || reachable.count(pc)) continue;
		reachable.insert(pc);

		uint64_t inst = read64(program + pc * 8);
		uint32_t word0 = inst & 0xFFFFFFFF;
		uint32_t word1 = inst >> 32;
		if (word1 & (1 << 29)) {
			pending.push_back(pc + 1);
			continue;
		}
		uint32_t opcode = (word1 >> 23) & 0x7F;
		bool end = word1 & (1 << 21);
		if (opcode == CF_JUMP || opcode == CF_ELSE || opcode == CF_CALL) {
			pending.push_back(word0);
		}
		// A fetch shader ends with RETURN, not with END_OF_PROGRAM
		if (!end && opcode != CF_RETURN) pending.push_back(pc + 1);
	}
}

// One function per program: a loop around a switch on the program counter,
// one case per CF instruction
uint32_t GPUShaderTranslator::translate_program(uint32_t program, Type type) {
	std::set<uint32_t> reachable;
	scan_program(program, reachable);

	uint32_t function = m->begin_function(t_void, t_fn_void);
	Flow flow;
	flow.type = type;
	flow.program = program;
	flow.pc = m->local(p_uint_function);
	flow.running = m->local(p_bool_function);
	flow.stack = m->local(m->type_pointer(S::STORAGE_FUNCTION, m->type_array(t_bool, STACK_SIZE)));
	flow.sp = m->local(p_uint_function);
	flow.calls = m->local(m->type_pointer(S::STORAGE_FUNCTION, m->type_array(t_uint, STACK_SIZE)));
	flow.csp = m->local(p_uint_function);
	store(flow.pc, c(0));
	store(flow.running, m->const_bool(true));
	store(flow.sp, c(0));
	store(flow.csp, c(0));

	uint32_t header = m->id(), body = m->id(), cont = m->id(), exit = m->id();
	uint32_t merge = m->id(), fallback = m->id();
	m->op_void(S::OpBranch, {header});
	m->label(header);
	m->op_void(S::OpLoopMerge, {exit, cont, 0});
	m->op_void(S::OpBranch, {body});
	m->label(body);

	std::vector<uint32_t> labels;
	std::vector<uint32_t> operands = {load(t_uint, flow.pc), fallback};
	for (uint32_t pc : reachable) {
		labels.push_back(m->id());
		operands.push_back(pc);
		operands.push_back(labels.back());
	}
	m->op_void(S::OpSelectionMerge, {merge, 0});
	m->op_void(S::OpSwitch, operands);

	size_t i = 0;
	for (uint32_t pc : reachable) {
		m->label(labels[i++]);
		emit_cf(flow, pc);
		m->op_void(S::OpBranch, {merge});
	}
	m->label(fallback);
	store(flow.running, m->const_bool(false));
	m->op_void(S::OpBranch, {merge});

	m->label(merge);
	m->op_void(S::OpBranch, {cont});
	m->label(cont);
	m->op_void(S::OpBranchConditional, {load(t_bool, flow.running), header, exit});
	m->label(exit);
	m->op_void(S::OpReturn, {});
	m->end_function();
	return function;
}

// COND: 0 = active, 1 = never, 2 = bool constant, 3 = not bool constant
uint32_t GPUShaderTranslator::cf_condition(Flow &flow, uint32_t cond, uint32_t cf_const) {
	if (cond == 0) return m->const_bool(true);
	if (cond == 1) return m->const_bool(false);
	uint32_t bools = data(c(flow.type == TYPE_PIXEL ? DD_BOOL_PS : DD_BOOL_VS));
	uint32_t bit = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {bools, c(cf_const)}), c(1)});
	return m->op(S::OpIEqual, t_bool, {bit, c(cond == 2 ? 1 : 0)});
}

void GPUShaderTranslator::push_active(Flow &flow) {
	uint32_t sp = load(t_uint, flow.sp);
	begin_if(m->op(S::OpULessThan, t_bool, {sp, c(STACK_SIZE)}));
	store(m->op(S::OpAccessChain, p_bool_function, {flow.stack, sp}), load(t_bool, v_active));
	store(flow.sp, m->op(S::OpIAdd, t_uint, {sp, c(1)}));
	end_if();
}

void GPUShaderTranslator::pop_active(Flow &flow, uint32_t count) {
	for (uint32_t i = 0; i < count; i++) {
		uint32_t sp = load(t_uint, flow.sp);
		begin_if(m->op(S::OpUGreaterThan, t_bool, {sp, c(0)}));
		uint32_t top = m->op(S::OpISub, t_uint, {sp, c(1)});
		store(flow.sp, top);
		store(v_active, load(t_bool, m->op(S::OpAccessChain, p_bool_function, {flow.stack, top})));
		end_if();
	}
}

// stack.empty() || stack.back()
uint32_t GPUShaderTranslator::stack_top(Flow &flow) {
	uint32_t sp = load(t_uint, flow.sp);
	uint32_t empty = m->op(S::OpIEqual, t_bool, {sp, c(0)});
	uint32_t index = m->op(S::OpISub, t_uint, {m->ext(S::GLSL_UMax, t_uint, {sp, c(1)}), c(1)});
	uint32_t top = load(t_bool, m->op(S::OpAccessChain, p_bool_function, {flow.stack, index}));
	return m->op(S::OpLogicalOr, t_bool, {empty, top});
}

// TODO: parity with the interpreter (gx2t_shader, GX2_TEST_PLAN.md level 4):
// loops, the integer KILLs, VTX_FETCH in texture clauses, depth export
// (PIXEL 61) and the measured float semantics are missing here
void GPUShaderTranslator::emit_cf(Flow &flow, uint32_t pc) {
	uint64_t inst = read64(flow.program + pc * 8);
	uint32_t word0 = inst & 0xFFFFFFFF;
	uint32_t word1 = inst >> 32;
	store(flow.pc, c(pc + 1));

	if (word1 & (1 << 29)) {
		uint32_t opcode = (word1 >> 26) & 0xF;
		uint32_t addr = word0 & 0x3FFFFF;
		uint32_t count = ((word1 >> 18) & 0x7F) + 1;
		auto clause = [&]() {
			begin_if(load(t_bool, v_active));
			emit_alu_clause(flow, addr, count, word0, word1);
			end_if();
		};
		switch (opcode) {
			case CF_ALU:
				clause();
				break;
			case CF_ALU_PUSH_BEFORE:
				push_active(flow);
				clause();
				break;
			case CF_ALU_POP_AFTER:
			case CF_ALU_POP2_AFTER:
				clause();
				pop_active(flow, opcode == CF_ALU_POP2_AFTER ? 2 : 1);
				break;
			case CF_ALU_ELSE_AFTER: {
				clause();
				uint32_t active = load(t_bool, v_active);
				uint32_t top = stack_top(flow);
				store(v_active, m->op(S::OpLogicalAnd, t_bool, {m->op(S::OpLogicalNot, t_bool, {active}), top}));
				break;
			}
			default:
				warn(0x02000000 | opcode, StringUtils::format("CF ALU instruction %i not implemented", opcode).c_str());
				break;
		}
		return;
	}

	uint32_t opcode = (word1 >> 23) & 0x7F;
	bool end = word1 & (1 << 21);

	if (opcode == CF_EXPORT || opcode == CF_EXPORT_DONE) {
		begin_if(load(t_bool, v_active));
		emit_export(word0, word1);
		end_if();
		if (end) store(flow.running, m->const_bool(false));
		return;
	}

	uint32_t addr = word0;
	uint32_t pop_count = word1 & 7;
	uint32_t cf_const = (word1 >> 3) & 0x1F;
	uint32_t cond = (word1 >> 8) & 3;
	uint32_t count = (((word1 >> 10) & 7) | (((word1 >> 19) & 1) << 3)) + 1;

	switch (opcode) {
		case CF_NOP:
			break;

		case CF_TEX:
			begin_if(load(t_bool, v_active));
			emit_tex_clause(flow, addr, count);
			end_if();
			break;

		case CF_VTX:
		case CF_VTX_TC:
			begin_if(load(t_bool, v_active));
			emit_vtx_clause(flow, addr, count);
			end_if();
			break;

		case CF_PUSH:
			push_active(flow);
			break;

		case CF_POP:
			pop_active(flow, pop_count);
			break;

		case CF_JUMP: {
			pop_active(flow, pop_count);
			uint32_t active = load(t_bool, v_active);
			uint32_t condition = cf_condition(flow, cond, cf_const);
			uint32_t jump = m->op(S::OpLogicalOr, t_bool, {m->op(S::OpLogicalNot, t_bool, {active}),
				m->op(S::OpLogicalNot, t_bool, {condition})});
			store(flow.pc, select(jump, c(addr), c(pc + 1)));
			break;
		}

		case CF_ELSE: {
			pop_active(flow, pop_count);
			uint32_t active = load(t_bool, v_active);
			uint32_t now = m->op(S::OpLogicalAnd, t_bool, {m->op(S::OpLogicalNot, t_bool, {active}), stack_top(flow)});
			store(v_active, now);
			store(flow.pc, select(now, c(pc + 1), c(addr)));
			break;
		}

		case CF_CALL: {
			uint32_t taken = m->op(S::OpLogicalAnd, t_bool, {cf_condition(flow, cond, cf_const), load(t_bool, v_active)});
			begin_if(taken);
			uint32_t csp = load(t_uint, flow.csp);
			begin_if(m->op(S::OpULessThan, t_bool, {csp, c(STACK_SIZE)}));
			store(m->op(S::OpAccessChain, p_uint_function, {flow.calls, csp}), c(pc + 1));
			store(flow.csp, m->op(S::OpIAdd, t_uint, {csp, c(1)}));
			end_if();
			store(flow.pc, c(addr));
			end_if();
			break;
		}

		// The fetch shader works on a copy of the interpreter state; only
		// its GPR writes are kept
		case CF_CALL_FS:
			if (flow.type == TYPE_VERTEX && fetch_function) {
				uint32_t t_ar = m->type_array(t_int, 4), t_pv = m->type_array(t_uint, 4);
				uint32_t active = load(t_bool, v_active), predicate = load(t_bool, v_predicate);
				uint32_t ar = load(t_ar, v_ar), pv = load(t_pv, v_pv), ps = load(t_uint, v_ps);
				m->op(S::OpFunctionCall, t_void, {fetch_function});
				store(v_active, active);
				store(v_predicate, predicate);
				store(v_ar, ar);
				store(v_pv, pv);
				store(v_ps, ps);
			}
			break;

		case CF_RETURN: {
			uint32_t csp = load(t_uint, flow.csp);
			uint32_t empty = m->op(S::OpIEqual, t_bool, {csp, c(0)});
			uint32_t top = m->op(S::OpISub, t_uint, {m->ext(S::GLSL_UMax, t_uint, {csp, c(1)}), c(1)});
			uint32_t target = load(t_uint, m->op(S::OpAccessChain, p_uint_function, {flow.calls, top}));
			store(flow.csp, top);
			store(flow.pc, select(empty, c(pc + 1), target));
			store(flow.running, m->op(S::OpLogicalNot, t_bool, {empty}));
			break;
		}

		case CF_KILL: {
			uint32_t kill = m->op(S::OpLogicalAnd, t_bool, {load(t_bool, v_active), cf_condition(flow, cond, cf_const)});
			begin_if(kill);
			store(v_killed, m->const_bool(true));
			store(v_active, m->const_bool(false));
			end_if();
			break;
		}

		default:
			warn(0x03000000 | opcode, StringUtils::format("CF instruction %i not implemented", opcode).c_str());
			break;
	}
	if (end) store(flow.running, m->const_bool(false));
}

void GPUShaderTranslator::emit_export(uint32_t word0, uint32_t word1) {
	uint32_t base = word0 & 0x1FFF;
	uint32_t type = (word0 >> 13) & 3;
	uint32_t gpr = (word0 >> 15) & 0x7F;
	uint32_t burst = ((word1 >> 17) & 0xF) + 1;
	uint32_t sel[4] = {word1 & 7, (word1 >> 3) & 7, (word1 >> 6) & 7, (word1 >> 9) & 7};

	for (uint32_t i = 0; i < burst; i++) {
		uint32_t src = load(t_uvec4, gpr_pointer(c((gpr + i) & 0x7F), -1));
		std::vector<uint32_t> comps;
		for (int k = 0; k < 4; k++) {
			// SEL: 0-3 = x-w, 4 = 0, 5 = 1, 7 = masked
			if (sel[k] < 4) comps.push_back(m->op(S::OpCompositeExtract, t_uint, {src, sel[k]}));
			else comps.push_back(c(sel[k] == 5 ? FLOAT_ONE : 0));
		}
		uint32_t value = m->op(S::OpCompositeConstruct, t_uvec4, comps);

		uint32_t index = base + i;
		uint32_t array = 0, mask = 0, element = 0;
		if (type == 1 && index >= 60 && index < 64) {
			array = v_pos;
			mask = v_pos_mask;
			element = index - 60;
		}
		else if (type == 2 && index < 32) {
			array = v_param;
			mask = v_param_mask;
			element = index;
			vs_params |= 1 << index;
		}
		else if (type == 0 && index < 8) {
			array = v_pixel;
			mask = v_pixel_mask;
			element = index;
		}
		else if (type == 0 && index == 61) {} // depth
		else if (type == 0) {
			warn(0x04000000 | index, StringUtils::format("pixel export %i not implemented", index).c_str());
		}
		else if (type == 3) {
			warn(0x05000000 | type, StringUtils::format("export type %i not implemented", type).c_str());
		}
		if (!array) continue;
		store(m->op(S::OpAccessChain, p_uvec4_private, {array, c(element)}), value);
		store(mask, m->op(S::OpBitwiseOr, t_uint, {load(t_uint, mask), c(1 << element)}));
	}
}

bool GPUShaderTranslator::is_trans_only(const AluInst &inst) {
	if (inst.op3) return false;
	// The shifts are vector instructions, as in GPUShader::is_trans_only
	if (inst.opcode >= OP2_ASHR_INT && inst.opcode <= OP2_LSHL_INT) return false;
	return inst.opcode >= OP2_MOVA_GPR_INT + 1 && inst.opcode <= OP2_FLT_TO_UINT;
}

void GPUShaderTranslator::emit_alu_clause(Flow &flow, uint32_t addr, uint32_t count, uint32_t word0, uint32_t word1) {
	// Constant cache: two windows of 16 or 32 constants into uniform blocks,
	// filled by the renderer
	KcacheWindows windows;
	windows.pixel = flow.type == TYPE_PIXEL;
	windows.bank[0] = (word0 >> 22) & 0xF;
	windows.bank[1] = (word0 >> 26) & 0xF;
	windows.mode[0] = word0 >> 30;
	windows.mode[1] = word1 & 3;
	windows.addr[0] = (word1 >> 2) & 0xFF;
	windows.addr[1] = (word1 >> 10) & 0xFF;
	uint32_t kcache = 0;
	if (windows.mode[0] || windows.mode[1]) {
		if (windows.mode[0] == 3 || windows.mode[1] == 3) {
			warn(0x06000000, "kcache lock to loop index not implemented");
		}
		size_t index = 0;
		while (index < program->kcache.size() && !(program->kcache[index] == windows)) index++;
		if (index == program->kcache.size()) program->kcache.push_back(windows);
		kcache = DD_KCACHE + index * KCACHE_DWORDS;
	}

	uint32_t end = addr + count;
	uint32_t pos = addr;
	std::vector<AluInst> group;
	while (pos < end) {
		group.clear();
		bool last = false;
		uint32_t literal_chans = 0;
		while (!last && group.size() < 5) {
			uint64_t raw = read64(flow.program + pos * 8);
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
		for (AluInst &inst : group) {
			uint32_t chan = (inst.word1 >> 29) & 3;
			if (!is_trans_only(inst) && !used[chan]) inst.slot = chan;
			else inst.slot = 4;
			used[inst.slot] = true;
		}

		uint32_t literals[4] = {0};
		if (literal_chans) {
			uint64_t lit = read64(flow.program + pos * 8);
			literals[0] = lit & 0xFFFFFFFF;
			literals[1] = lit >> 32;
			pos++;
			if (literal_chans & 0xC) {
				lit = read64(flow.program + pos * 8);
				literals[2] = lit & 0xFFFFFFFF;
				literals[3] = lit >> 32;
				pos++;
			}
		}

		emit_alu_group(flow, group, literals, kcache);
	}
}

uint32_t GPUShaderTranslator::read_src(Flow &flow, uint32_t sel, uint32_t chan, bool rel, bool neg, bool abs,
	const uint32_t *literals, uint32_t kcache, uint32_t index_mode)
{
	uint32_t offset = c(0);
	if (rel && index_mode < 4) {
		offset = as_uint(load(t_int, m->op(S::OpAccessChain, p_int_private, {v_ar, c(index_mode)})));
	}

	uint32_t value;
	if (sel < SRC_KCACHE0) {
		uint32_t index = rel ? m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpIAdd, t_uint, {c(sel), offset}), c(0x7F)}) : c(sel);
		value = load(t_uint, gpr_pointer(index, chan));
	}
	else if (sel < SRC_KCACHE1 + 32) {
		if (!kcache) {
			warn(0x0C000000, "kcache read without a locked window");
			value = c(0);
		}
		else {
			uint32_t index = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpIAdd, t_uint, {c(sel - SRC_KCACHE0), offset}), c(63)});
			value = data(m->op(S::OpIAdd, t_uint, {c(kcache + chan), m->op(S::OpIMul, t_uint, {index, c(4)})}));
		}
	}
	else if (sel == SRC_0) value = c(0);
	else if (sel == SRC_1) value = c(FLOAT_ONE);
	else if (sel == SRC_1_INT) value = c(1);
	else if (sel == SRC_M_1_INT) value = c(0xFFFFFFFF);
	else if (sel == SRC_0_5) value = c(0x3F000000);
	else if (sel == SRC_LITERAL) value = c(literals[chan]);
	else if (sel == SRC_PV) value = load(t_uint, m->op(S::OpAccessChain, p_uint_private, {v_pv, c(chan)}));
	else if (sel == SRC_PS) value = load(t_uint, v_ps);
	else if (sel >= SRC_CFILE) {
		uint32_t base = flow.type == TYPE_PIXEL ? 0 : 256;
		uint32_t index = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpIAdd, t_uint, {c(base + sel - SRC_CFILE), offset}), c(0x1FF)});
		value = data(m->op(S::OpIAdd, t_uint, {c(DD_CFILE + chan), m->op(S::OpIMul, t_uint, {index, c(4)})}));
	}
	else {
		warn(0x07000000 | sel, StringUtils::format("ALU source %i not implemented", sel).c_str());
		value = c(0);
	}

	if (abs) value = m->op(S::OpBitwiseAnd, t_uint, {value, c(0x7FFFFFFF)});
	if (neg) value = m->op(S::OpBitwiseXor, t_uint, {value, c(0x80000000)});
	return value;
}

void GPUShaderTranslator::emit_alu_group(Flow &flow, std::vector<AluInst> &group, const uint32_t *literals, uint32_t kcache) {
	// All sources are read before any instruction of the group executes
	uint32_t vec[4][2] = {{c(0), c(0)}, {c(0), c(0)}, {c(0), c(0)}, {c(0), c(0)}};
	uint32_t srcs[5][3];
	for (size_t i = 0; i < group.size(); i++) {
		const AluInst &inst = group[i];
		uint32_t index_mode = (inst.word0 >> 26) & 7;
		srcs[i][0] = read_src(flow, inst.word0 & 0x1FF, (inst.word0 >> 10) & 3, (inst.word0 >> 9) & 1,
			(inst.word0 >> 12) & 1, !inst.op3 && (inst.word1 & 1), literals, kcache, index_mode);
		srcs[i][1] = read_src(flow, (inst.word0 >> 13) & 0x1FF, (inst.word0 >> 23) & 3, (inst.word0 >> 22) & 1,
			(inst.word0 >> 25) & 1, !inst.op3 && (inst.word1 & 2), literals, kcache, index_mode);
		srcs[i][2] = inst.op3 ? read_src(flow, inst.word1 & 0x1FF, (inst.word1 >> 10) & 3, (inst.word1 >> 9) & 1,
			(inst.word1 >> 12) & 1, false, literals, kcache, index_mode) : c(0);
		if (inst.slot < 4) {
			vec[inst.slot][0] = srcs[i][0];
			vec[inst.slot][1] = srcs[i][1];
		}
	}

	std::vector<Result> results;
	uint32_t pv[4] = {0, 0, 0, 0}, ps = 0;
	for (size_t i = 0; i < group.size(); i++) {
		const AluInst &inst = group[i];
		bool write = true;
		uint32_t value;
		if (inst.op3) value = alu_op3(inst, srcs[i]);
		else value = alu_op2(inst, srcs[i], vec, &write);

		// OMOD and CLAMP apply to float results
		bool is_float = inst.op3 ? inst.opcode < OP3_CNDE_INT : inst.opcode < OP2_PRED_SETGT_UINT ||
			(inst.opcode >= OP2_DOT4 && inst.opcode <= OP2_MAX4) ||
			(inst.opcode >= OP2_EXP_IEEE && inst.opcode <= OP2_SQRT_IEEE) ||
			inst.opcode == OP2_INT_TO_FLT || inst.opcode == OP2_UINT_TO_FLT ||
			inst.opcode == OP2_SIN || inst.opcode == OP2_COS;
		if (!inst.op3 && is_float) {
			uint32_t omod = (inst.word1 >> 5) & 3;
			if (omod) {
				float factor = omod == 1 ? 2.0f : omod == 2 ? 4.0f : 0.5f;
				value = as_uint(m->op(S::OpFMul, t_float, {as_float(value), cf(factor)}));
			}
		}
		if ((inst.word1 >> 31) && is_float) {
			uint32_t f = as_float(value);
			uint32_t positive = m->op(S::OpFOrdGreaterThan, t_bool, {f, cf(0)});
			f = m->op(S::OpSelect, t_float, {positive, f, cf(0)});
			f = m->op(S::OpSelect, t_float, {m->op(S::OpFOrdGreaterThan, t_bool, {f, cf(1)}), cf(1), f});
			value = as_uint(f);
		}

		// PRED_SEL: 0 = always, 2 = predicate false, 3 = predicate true
		Result result;
		result.value = value;
		result.write = 0;
		uint32_t pred_sel = (inst.word0 >> 29) & 3;
		if (pred_sel == 2) result.write = m->op(S::OpLogicalNot, t_bool, {load(t_bool, v_predicate)});
		if (pred_sel == 3) result.write = load(t_bool, v_predicate);
		if (!inst.op3 && !(inst.word1 & 0x10)) write = false;

		uint32_t gpr = (inst.word1 >> 21) & 0x7F;
		result.gpr = c(gpr);
		if ((inst.word1 >> 28) & 1) {
			uint32_t index_mode = (inst.word0 >> 26) & 7;
			if (index_mode < 4) {
				uint32_t ar = as_uint(load(t_int, m->op(S::OpAccessChain, p_int_private, {v_ar, c(index_mode)})));
				result.gpr = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpIAdd, t_uint, {c(gpr), ar}), c(0x7F)});
			}
		}
		result.chan = (inst.word1 >> 29) & 3;
		if (write) results.push_back(result);

		if (inst.slot < 4) pv[inst.slot] = value;
		else ps = value;
	}

	for (const Result &result : results) {
		uint32_t pointer = gpr_pointer(result.gpr, result.chan);
		uint32_t value = result.value;
		if (result.write) value = select(result.write, value, load(t_uint, pointer));
		store(pointer, value);
	}
	for (int i = 0; i < 4; i++) {
		if (pv[i]) store(m->op(S::OpAccessChain, p_uint_private, {v_pv, c(i)}), pv[i]);
	}
	if (ps) store(v_ps, ps);
}

uint32_t GPUShaderTranslator::alu_op2(const AluInst &inst, const uint32_t *src, const uint32_t (*vec)[2], bool *write) {
	uint32_t a = src[0], b = src[1];
	uint32_t fa = as_float(a), fb = as_float(b);
	uint32_t ia = m->op(S::OpBitcast, t_int, {a}), ib = m->op(S::OpBitcast, t_int, {b});
	bool update_exec = (inst.word1 >> 2) & 1;
	bool update_pred = (inst.word1 >> 3) & 1;
	uint32_t one = c(FLOAT_ONE), zero = c(0), ones = c(0xFFFFFFFF);

	auto fop = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_float, {x, y}); };
	auto uop = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_uint, {x, y}); };
	auto cmp = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_bool, {x, y}); };
	auto fext = [&](uint32_t inst, uint32_t x) { return m->ext(inst, t_float, {x}); };
	// DX9 multiplication: 0 * anything = 0
	auto mul_dx9 = [&](uint32_t x, uint32_t y) {
		uint32_t zero_in = m->op(S::OpLogicalOr, t_bool, {cmp(S::OpFOrdEqual, x, cf(0)), cmp(S::OpFOrdEqual, y, cf(0))});
		return m->op(S::OpSelect, t_float, {zero_in, cf(0), fop(S::OpFMul, x, y)});
	};
	auto pred = [&](uint32_t cond) {
		if (update_exec) store(v_active, cond);
		if (update_pred) store(v_predicate, cond);
		return select(cond, one, zero);
	};
	auto kill = [&](uint32_t cond) {
		store(v_killed, m->op(S::OpLogicalOr, t_bool, {load(t_bool, v_killed), cond}));
		store(v_active, m->op(S::OpLogicalAnd, t_bool, {load(t_bool, v_active), m->op(S::OpLogicalNot, t_bool, {cond})}));
		return select(cond, one, zero);
	};
	auto mova = [&](uint32_t value) { // int
		value = m->ext(S::GLSL_SMax, t_int, {value, m->const_int(-256)});
		value = m->ext(S::GLSL_SMin, t_int, {value, m->const_int(255)});
		store(m->op(S::OpAccessChain, p_int_private, {v_ar, c((inst.word1 >> 29) & 3)}), value);
	};
	// The interpreter's float to integer conversions, without undefined
	// results for NaN and out of range values
	auto flt_to_int = [&](uint32_t f) {
		uint32_t nan = m->op(S::OpIsNan, t_bool, {f});
		uint32_t high = cmp(S::OpFOrdGreaterThanEqual, f, cf(2147483647.0f));
		uint32_t low = cmp(S::OpFOrdLessThanEqual, f, cf(-2147483648.0f));
		uint32_t safe = m->op(S::OpSelect, t_float, {m->op(S::OpLogicalOr, t_bool, {nan, m->op(S::OpLogicalOr, t_bool, {high, low})}), cf(0), f});
		uint32_t value = as_uint(m->op(S::OpConvertFToS, t_int, {safe}));
		value = select(low, c(0x80000000), value);
		value = select(high, c(0x7FFFFFFF), value);
		return select(nan, zero, value);
	};
	auto flt_to_uint = [&](uint32_t f) {
		uint32_t nan = m->op(S::OpIsNan, t_bool, {f});
		uint32_t low = m->op(S::OpLogicalOr, t_bool, {nan, cmp(S::OpFOrdLessThanEqual, f, cf(0))});
		uint32_t high = cmp(S::OpFOrdGreaterThanEqual, f, cf(4294967295.0f));
		uint32_t safe = m->op(S::OpSelect, t_float, {m->op(S::OpLogicalOr, t_bool, {low, high}), cf(0), f});
		uint32_t value = m->op(S::OpConvertFToU, t_uint, {safe});
		value = select(high, ones, value);
		return select(low, zero, value);
	};
	auto clamp_inf = [&](uint32_t r, bool positive_only) {
		uint32_t inf = m->op(S::OpIsInf, t_bool, {r});
		uint32_t max = cf(FLOAT_MAX);
		if (!positive_only) {
			max = m->op(S::OpSelect, t_float, {cmp(S::OpFOrdGreaterThan, r, cf(0)), cf(FLOAT_MAX), cf(-FLOAT_MAX)});
		}
		return as_uint(m->op(S::OpSelect, t_float, {inf, max, r}));
	};

	switch (inst.opcode) {
		case OP2_ADD: return as_uint(fop(S::OpFAdd, fa, fb));
		case OP2_MUL: return as_uint(mul_dx9(fa, fb));
		case OP2_MUL_IEEE: return as_uint(fop(S::OpFMul, fa, fb));
		case OP2_MAX: return select(cmp(S::OpFOrdGreaterThanEqual, fa, fb), a, b);
		case OP2_MIN: return select(cmp(S::OpFOrdLessThan, fa, fb), a, b);
		case OP2_MAX_DX10: return as_uint(m->ext(S::GLSL_NMax, t_float, {fa, fb}));
		case OP2_MIN_DX10: return as_uint(m->ext(S::GLSL_NMin, t_float, {fa, fb}));
		case OP2_SETE: return select(cmp(S::OpFOrdEqual, fa, fb), one, zero);
		case OP2_SETGT: return select(cmp(S::OpFOrdGreaterThan, fa, fb), one, zero);
		case OP2_SETGE: return select(cmp(S::OpFOrdGreaterThanEqual, fa, fb), one, zero);
		case OP2_SETNE: return select(cmp(S::OpFUnordNotEqual, fa, fb), one, zero);
		case OP2_SETE_DX10: return select(cmp(S::OpFOrdEqual, fa, fb), ones, zero);
		case OP2_SETGT_DX10: return select(cmp(S::OpFOrdGreaterThan, fa, fb), ones, zero);
		case OP2_SETGE_DX10: return select(cmp(S::OpFOrdGreaterThanEqual, fa, fb), ones, zero);
		case OP2_SETNE_DX10: return select(cmp(S::OpFUnordNotEqual, fa, fb), ones, zero);
		case OP2_FRACT: return as_uint(fop(S::OpFSub, fa, fext(S::GLSL_Floor, fa)));
		case OP2_TRUNC: return as_uint(fext(S::GLSL_Trunc, fa));
		case OP2_CEIL: return as_uint(fext(S::GLSL_Ceil, fa));
		case OP2_RNDNE: return as_uint(fext(S::GLSL_RoundEven, fa));
		case OP2_FLOOR: return as_uint(fext(S::GLSL_Floor, fa));
		case OP2_MOVA:
			mova(m->op(S::OpBitcast, t_int, {flt_to_int(fext(S::GLSL_Floor, fop(S::OpFAdd, fa, cf(0.5f))))}));
			return a;
		case OP2_MOVA_FLOOR:
			mova(m->op(S::OpBitcast, t_int, {flt_to_int(fext(S::GLSL_Floor, fa))}));
			return a;
		case OP2_MOVA_INT:
		case OP2_MOVA_GPR_INT:
			mova(ia);
			return a;
		case OP2_MOV: return a;
		case OP2_NOP: *write = false; return zero;
		case OP2_PRED_SETGT_UINT: return pred(cmp(S::OpUGreaterThan, a, b));
		case OP2_PRED_SETGE_UINT: return pred(cmp(S::OpUGreaterThanEqual, a, b));
		case OP2_PRED_SETE: return pred(cmp(S::OpFOrdEqual, fa, fb));
		case OP2_PRED_SETGT: return pred(cmp(S::OpFOrdGreaterThan, fa, fb));
		case OP2_PRED_SETGE: return pred(cmp(S::OpFOrdGreaterThanEqual, fa, fb));
		case OP2_PRED_SETNE: return pred(cmp(S::OpFUnordNotEqual, fa, fb));
		case OP2_KILLE: return kill(cmp(S::OpFOrdEqual, fa, fb));
		case OP2_KILLGT: return kill(cmp(S::OpFOrdGreaterThan, fa, fb));
		case OP2_KILLGE: return kill(cmp(S::OpFOrdGreaterThanEqual, fa, fb));
		case OP2_KILLNE: return kill(cmp(S::OpFUnordNotEqual, fa, fb));
		case OP2_AND_INT: return uop(S::OpBitwiseAnd, a, b);
		case OP2_OR_INT: return uop(S::OpBitwiseOr, a, b);
		case OP2_XOR_INT: return uop(S::OpBitwiseXor, a, b);
		case OP2_NOT_INT: return m->op(S::OpNot, t_uint, {a});
		case OP2_ADD_INT: return uop(S::OpIAdd, a, b);
		case OP2_SUB_INT: return uop(S::OpISub, a, b);
		case OP2_MAX_INT: return select(cmp(S::OpSGreaterThan, ia, ib), a, b);
		case OP2_MIN_INT: return select(cmp(S::OpSLessThan, ia, ib), a, b);
		case OP2_MAX_UINT: return select(cmp(S::OpUGreaterThan, a, b), a, b);
		case OP2_MIN_UINT: return select(cmp(S::OpULessThan, a, b), a, b);
		case OP2_SETE_INT: return select(cmp(S::OpIEqual, a, b), ones, zero);
		case OP2_SETGT_INT: return select(cmp(S::OpSGreaterThan, ia, ib), ones, zero);
		case OP2_SETGE_INT: return select(cmp(S::OpSGreaterThanEqual, ia, ib), ones, zero);
		case OP2_SETNE_INT: return select(cmp(S::OpINotEqual, a, b), ones, zero);
		case OP2_SETGT_UINT: return select(cmp(S::OpUGreaterThan, a, b), ones, zero);
		case OP2_SETGE_UINT: return select(cmp(S::OpUGreaterThanEqual, a, b), ones, zero);
		case OP2_PRED_SETE_INT: return pred(cmp(S::OpIEqual, a, b));
		case OP2_PRED_SETGT_INT: return pred(cmp(S::OpSGreaterThan, ia, ib));
		case OP2_PRED_SETGE_INT: return pred(cmp(S::OpSGreaterThanEqual, ia, ib));
		case OP2_PRED_SETNE_INT: return pred(cmp(S::OpINotEqual, a, b));

		case OP2_DOT4:
		case OP2_DOT4_IEEE: {
			uint32_t sum = cf(0);
			for (int i = 0; i < 4; i++) {
				uint32_t x = as_float(vec[i][0]), y = as_float(vec[i][1]);
				uint32_t product = inst.opcode == OP2_DOT4 ? mul_dx9(x, y) : fop(S::OpFMul, x, y);
				sum = fop(S::OpFAdd, sum, product);
			}
			return as_uint(sum);
		}
		case OP2_MAX4: {
			uint32_t max = as_float(vec[0][0]);
			for (int i = 1; i < 4; i++) {
				uint32_t x = as_float(vec[i][0]);
				max = m->op(S::OpSelect, t_float, {cmp(S::OpFOrdLessThan, max, x), x, max});
			}
			return as_uint(max);
		}

		case OP2_EXP_IEEE: return as_uint(fext(S::GLSL_Exp2, fa));
		case OP2_LOG_IEEE: return as_uint(fext(S::GLSL_Log2, fa));
		case OP2_LOG_CLAMPED: {
			uint32_t r = fext(S::GLSL_Log2, fa);
			uint32_t minus_inf = m->op(S::OpLogicalAnd, t_bool, {m->op(S::OpIsInf, t_bool, {r}), cmp(S::OpFOrdLessThan, r, cf(0))});
			return as_uint(m->op(S::OpSelect, t_float, {minus_inf, cf(-FLOAT_MAX), r}));
		}
		case OP2_RECIP_IEEE: return as_uint(fop(S::OpFDiv, cf(1), fa));
		case OP2_RECIP_CLAMPED:
		case OP2_RECIP_FF: return clamp_inf(fop(S::OpFDiv, cf(1), fa), false);
		case OP2_RECIPSQRT_IEEE: return as_uint(fop(S::OpFDiv, cf(1), fext(S::GLSL_Sqrt, fa)));
		case OP2_RECIPSQRT_CLAMPED:
		case OP2_RECIPSQRT_FF: return clamp_inf(fop(S::OpFDiv, cf(1), fext(S::GLSL_Sqrt, fa)), true);
		case OP2_SQRT_IEEE: return as_uint(fext(S::GLSL_Sqrt, fa));
		case OP2_FLT_TO_INT: return flt_to_int(fa);
		case OP2_INT_TO_FLT: return as_uint(m->op(S::OpConvertSToF, t_float, {ia}));
		case OP2_UINT_TO_FLT: return as_uint(m->op(S::OpConvertUToF, t_float, {a}));
		// The angle is in revolutions (gpushader.cpp sin_cos; the fixed point steps
		// of the hardware are not modelled here)
		case OP2_SIN: return as_uint(fext(S::GLSL_Sin, fop(S::OpFMul, fa, cf(6.28318530717958647692f))));
		case OP2_COS: return as_uint(fext(S::GLSL_Cos, fop(S::OpFMul, fa, cf(6.28318530717958647692f))));
		case OP2_ASHR_INT: return as_uint(m->op(S::OpShiftRightArithmetic, t_int, {ia, uop(S::OpBitwiseAnd, b, c(31))}));
		case OP2_LSHR_INT: return uop(S::OpShiftRightLogical, a, uop(S::OpBitwiseAnd, b, c(31)));
		case OP2_LSHL_INT: return uop(S::OpShiftLeftLogical, a, uop(S::OpBitwiseAnd, b, c(31)));
		case OP2_MULLO_INT:
		case OP2_MULLO_UINT: return uop(S::OpIMul, a, b);
		case OP2_MULHI_INT: {
			uint32_t t_pair = m->type_struct({t_int, t_int});
			uint32_t pair = m->op(S::OpSMulExtended, t_pair, {ia, ib});
			return as_uint(m->op(S::OpCompositeExtract, t_int, {pair, 1}));
		}
		case OP2_MULHI_UINT: {
			uint32_t t_pair = m->type_struct({t_uint, t_uint});
			uint32_t pair = m->op(S::OpUMulExtended, t_pair, {a, b});
			return m->op(S::OpCompositeExtract, t_uint, {pair, 1});
		}
		case OP2_FLT_TO_UINT: return flt_to_uint(fa);
	}

	warn(0x08000000 | inst.opcode, StringUtils::format("ALU OP2 instruction 0x%X not implemented", inst.opcode).c_str());
	*write = false;
	return zero;
}

uint32_t GPUShaderTranslator::alu_op3(const AluInst &inst, const uint32_t *src) {
	uint32_t a = as_float(src[0]), b = as_float(src[1]), cc = as_float(src[2]);
	auto fop = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_float, {x, y}); };
	auto cmp = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_bool, {x, y}); };
	auto mul_dx9 = [&](uint32_t x, uint32_t y) {
		uint32_t zero_in = m->op(S::OpLogicalOr, t_bool, {cmp(S::OpFOrdEqual, x, cf(0)), cmp(S::OpFOrdEqual, y, cf(0))});
		return m->op(S::OpSelect, t_float, {zero_in, cf(0), fop(S::OpFMul, x, y)});
	};
	uint32_t ia = m->op(S::OpBitcast, t_int, {src[0]});

	switch (inst.opcode) {
		case OP3_MULADD: return as_uint(fop(S::OpFAdd, mul_dx9(a, b), cc));
		case OP3_MULADD_M2: return as_uint(fop(S::OpFMul, fop(S::OpFAdd, mul_dx9(a, b), cc), cf(2)));
		case OP3_MULADD_M4: return as_uint(fop(S::OpFMul, fop(S::OpFAdd, mul_dx9(a, b), cc), cf(4)));
		case OP3_MULADD_D2: return as_uint(fop(S::OpFDiv, fop(S::OpFAdd, mul_dx9(a, b), cc), cf(2)));
		case OP3_MULADD_IEEE: return as_uint(fop(S::OpFAdd, fop(S::OpFMul, a, b), cc));
		case OP3_CNDE: return select(cmp(S::OpFOrdEqual, a, cf(0)), src[1], src[2]);
		case OP3_CNDGT: return select(cmp(S::OpFOrdGreaterThan, a, cf(0)), src[1], src[2]);
		case OP3_CNDGE: return select(cmp(S::OpFOrdGreaterThanEqual, a, cf(0)), src[1], src[2]);
		case OP3_CNDE_INT: return select(cmp(S::OpIEqual, src[0], c(0)), src[1], src[2]);
		case OP3_CNDGT_INT: return select(cmp(S::OpSGreaterThan, ia, m->const_int(0)), src[1], src[2]);
		case OP3_CNDGE_INT: return select(cmp(S::OpSGreaterThanEqual, ia, m->const_int(0)), src[1], src[2]);
	}
	warn(0x09000000 | inst.opcode, StringUtils::format("ALU OP3 instruction 0x%X not implemented", inst.opcode).c_str());
	return c(0);
}

// Vertex fetch clause: 16 bytes per instruction
void GPUShaderTranslator::emit_vtx_clause(Flow &flow, uint32_t addr, uint32_t count) {
	for (uint32_t i = 0; i < count; i++) {
		uint32_t base = flow.program + addr * 8 + i * 16;
		uint64_t lo = read64(base);
		uint64_t hi = read64(base + 8);
		uint32_t word0 = lo & 0xFFFFFFFF;
		uint32_t word1 = lo >> 32;
		uint32_t word2 = hi & 0xFFFFFFFF;

		// VC_INST: 0 = FETCH, 1 = SEMANTIC (destination GPR n + 1 for the
		// semantic id in SQ_VTX_SEMANTIC_n)
		uint32_t inst = word0 & 0x1F;
		uint32_t dst = word1 & 0x7F;
		if (inst == 1) {
			uint32_t semantic = word1 & 0xFF;
			bool found = false;
			for (uint32_t n = 0; n < 32 && !found; n++) {
				if ((reg(SQ_VTX_SEMANTIC_0 + n * 4) & 0xFF) == semantic) {
					dst = n + 1;
					found = true;
				}
			}
			if (!found) continue;
		}
		else if (inst != 0) {
			warn(0x0A000000 | inst, StringUtils::format("VTX instruction %i not implemented", inst).c_str());
			continue;
		}

		uint32_t buffer = (word0 >> 8) & 0xFF;
		if (flow.type != TYPE_PIXEL) buffer += 160;
		uint32_t src_gpr = (word0 >> 16) & 0x7F;
		uint32_t src_sel = (word0 >> 24) & 3;
		bool use_const_fields = (word1 >> 21) & 1;
		uint32_t format = (word1 >> 22) & 0x3F;
		uint32_t num_format = (word1 >> 28) & 3;
		bool format_signed = (word1 >> 30) & 1;
		uint32_t offset = word2 & 0xFFFF;
		uint32_t endian = (word2 >> 16) & 3;

		uint32_t res6 = reg(SQ_TEX_RESOURCE_WORD0_0 + buffer * 0x1C + 24);
		if ((res6 >> 30) != RESOURCE_BUFFER) {
			warn(0x0D000000 | buffer, StringUtils::format("vertex fetch from resource %i, which is not a buffer", buffer).c_str());
			continue;
		}
		if (use_const_fields) {
			uint32_t res2 = reg(SQ_TEX_RESOURCE_WORD0_0 + buffer * 0x1C + 8);
			format = (res2 >> 20) & 0x3F;
			num_format = (res2 >> 26) & 3;
			format_signed = (res2 >> 28) & 1;
			endian = res2 >> 30;
		}
		uint32_t slot = buffer_slot(buffer);
		if (slot == MAX_BUFFERS) {
			warn(0x0E000000, "too many vertex buffers");
			continue;
		}

		uint32_t index = load(t_uint, gpr_pointer(c(src_gpr), src_sel));
		uint32_t data[4];
		emit_vertex_fetch(slot, index, offset, format, num_format, format_signed, endian, data);
		if (!data[0]) {
			warn(0x0F000000 | format, StringUtils::format("vertex format 0x%X not implemented", format).c_str());
			continue;
		}

		uint32_t sel[4] = {(word1 >> 9) & 7, (word1 >> 12) & 7, (word1 >> 15) & 7, (word1 >> 18) & 7};
		for (int k = 0; k < 4; k++) {
			uint32_t value;
			if (sel[k] < 4) value = data[sel[k]];
			else if (sel[k] == 4) value = c(0);
			else if (sel[k] == 5) value = c(FLOAT_ONE);
			else continue;
			store(gpr_pointer(c(dst), k), value);
		}
	}
}

// Reads one element from vertex buffer slot and converts it like
// GPUTextureUnit::decode. Out of bounds fetches return 0.
void GPUShaderTranslator::emit_vertex_fetch(uint32_t slot, uint32_t index, uint32_t offset, uint32_t format,
	uint32_t num_format, bool format_signed, uint32_t endian, uint32_t *result)
{
	uint32_t bits[4];
	bool is_float;
	result[0] = 0;
	if (!GPUTextureUnit::format_components(format, bits, &is_float)) return;
	uint32_t bytes = GPUTextureUnit::format_bits(format) / 8;

	uint32_t base = data(c(DD_BUFFERS + slot * 4));
	uint32_t size = data(c(DD_BUFFERS + slot * 4 + 1));
	uint32_t stride = data(c(DD_BUFFERS + slot * 4 + 2));
	uint32_t pos = m->op(S::OpIAdd, t_uint, {m->op(S::OpIMul, t_uint, {index, stride}), c(offset)});
	uint32_t inside = m->op(S::OpULessThan, t_bool, {m->op(S::OpIAdd, t_uint, {pos, c(bytes - 1)}), size});
	uint32_t addr = m->op(S::OpIAdd, t_uint, {base, select(inside, pos, c(0))});

	// Endian swap: byte i of the element is byte perm(i) in memory
	uint32_t unit = endian == 1 ? 2 : endian == 2 ? 4 : endian == 3 ? 8 : 1;
	uint32_t byte_values[16] = {0};
	auto byte = [&](uint32_t i) {
		if (!byte_values[i]) {
			uint32_t mem = unit > 1 && i / unit * unit + unit <= bytes ? i / unit * unit + (unit - 1 - i % unit) : i;
			uint32_t a = m->op(S::OpIAdd, t_uint, {addr, c(mem)});
			uint32_t word = data(m->op(S::OpShiftRightLogical, t_uint, {a, c(2)}));
			uint32_t shift = m->op(S::OpIMul, t_uint, {m->op(S::OpBitwiseAnd, t_uint, {a, c(3)}), c(8)});
			byte_values[i] = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpShiftRightLogical, t_uint, {word, shift}), c(0xFF)});
		}
		return byte_values[i];
	};

	// Components that are not in the format: 0, 0, 0, 1 (all 0 out of bounds)
	result[0] = c(0);
	result[1] = c(0);
	result[2] = c(0);
	result[3] = select(inside, c(num_format == GPUTextureUnit::NUM_INT ? 1 : FLOAT_ONE), c(0));

	uint32_t p = 0;
	for (int k = 0; k < 4; k++) {
		uint32_t b = bits[k];
		if (!b) break;
		uint32_t first = p / 8, last = (p + b - 1) / 8;
		uint32_t raw = c(0);
		for (uint32_t i = first; i <= last; i++) {
			raw = m->op(S::OpBitwiseOr, t_uint, {raw, m->op(S::OpShiftLeftLogical, t_uint, {byte(i), c((i - first) * 8)})});
		}
		uint32_t value = m->op(S::OpShiftRightLogical, t_uint, {raw, c(p & 7)});
		if (b < 32) value = m->op(S::OpBitwiseAnd, t_uint, {value, c((1u << b) - 1)});
		p += b;

		uint32_t out;
		if (is_float) {
			if (b == 16) {
				uint32_t t_vec2 = m->type_vector(t_float, 2);
				out = as_uint(m->op(S::OpCompositeExtract, t_float, {m->ext(S::GLSL_UnpackHalf2x16, t_vec2, {value}), 0}));
			}
			else out = value;
		}
		else {
			uint32_t svalue = value;
			if (format_signed && b < 32) {
				svalue = as_uint(m->op(S::OpBitFieldSExtract, t_int, {m->op(S::OpBitcast, t_int, {value}), c(0), c(b)}));
			}
			if (num_format == GPUTextureUnit::NUM_INT) {
				out = format_signed ? svalue : value;
			}
			else if (num_format == GPUTextureUnit::NUM_SCALED) {
				if (format_signed) out = as_uint(m->op(S::OpConvertSToF, t_float, {m->op(S::OpBitcast, t_int, {svalue})}));
				else out = as_uint(m->op(S::OpConvertUToF, t_float, {value}));
			}
			else if (format_signed) {
				uint32_t f = m->op(S::OpConvertSToF, t_float, {m->op(S::OpBitcast, t_int, {svalue})});
				f = m->op(S::OpFDiv, t_float, {f, cf((float)((1ull << (b - 1)) - 1))});
				out = as_uint(m->ext(S::GLSL_FMax, t_float, {f, cf(-1)}));
			}
			else {
				uint32_t f = m->op(S::OpConvertUToF, t_float, {value});
				out = as_uint(m->op(S::OpFDiv, t_float, {f, cf((float)((double)((1ull << b) - 1)))}));
			}
		}
		result[k] = select(inside, out, c(0));
	}
}

// Texture clause: 16 bytes per instruction
void GPUShaderTranslator::emit_tex_clause(Flow &flow, uint32_t addr, uint32_t count) {
	for (uint32_t i = 0; i < count; i++) {
		uint32_t base = flow.program + addr * 8 + i * 16;
		uint64_t lo = read64(base);
		uint64_t hi = read64(base + 8);
		uint32_t word0 = lo & 0xFFFFFFFF;
		uint32_t word1 = lo >> 32;
		uint32_t word2 = hi & 0xFFFFFFFF;

		uint32_t inst = word0 & 0x1F;
		uint32_t resource = (word0 >> 8) & 0xFF;
		uint32_t sampler = (word2 >> 15) & 0x1F;
		if (flow.type != TYPE_PIXEL) {
			resource += 160;
			sampler += 18;
		}
		if (inst != TEX_LD && inst != TEX_GET_RESINFO && (inst < TEX_SAMPLE || inst > TEX_SAMPLE_LZ)) {
			warn(0x0B000000 | inst, StringUtils::format("TEX instruction %i not implemented", inst).c_str());
			continue;
		}

		uint32_t src_gpr = (word0 >> 16) & 0x7F;
		uint32_t src_sel[4] = {(word2 >> 20) & 7, (word2 >> 23) & 7, (word2 >> 26) & 7, (word2 >> 29) & 7};
		uint32_t src = load(t_uvec4, gpr_pointer(c(src_gpr), -1));
		uint32_t coord_bits[4], coord[4];
		bool normalized[4];
		for (int k = 0; k < 4; k++) {
			uint32_t s = src_sel[k];
			coord_bits[k] = s < 4 ? m->op(S::OpCompositeExtract, t_uint, {src, s}) : c(0);
			coord[k] = s < 4 ? as_float(coord_bits[k]) : cf(s == 5 ? 1.0f : 0.0f);
			normalized[k] = (word1 >> (28 + k)) & 1; // COORD_TYPE: 1 = normalized
		}
		int32_t offset[3];
		offset[0] = ((int32_t)(word2 << 27)) >> 28;
		offset[1] = ((int32_t)(word2 << 22)) >> 28;
		offset[2] = ((int32_t)(word2 << 17)) >> 28;

		uint32_t raw[4] = {c(0), c(0), c(0), c(0)};
		bool valid = false, integer = false;
		uint32_t swizzle[4] = {4, 4, 4, 4};

		const uint32_t res = SQ_TEX_RESOURCE_WORD0_0 + resource * 0x1C;
		if ((reg(res + 24) >> 30) != RESOURCE_TEXTURE) {
			warn(0x10000000 | resource, StringUtils::format("texture fetch from resource %i, which is not a texture", resource).c_str());
		}
		else {
			uint32_t word0r = reg(res), word1r = reg(res + 4), word4r = reg(res + 16);
			uint32_t dim = word0r & 7;
			uint32_t format = word1r >> 26;
			integer = ((word4r >> 8) & 3) == GPUTextureUnit::NUM_INT;
			for (int k = 0; k < 4; k++) swizzle[k] = (word4r >> (16 + k * 3)) & 7;
			bool array = dim == DIM_1D_ARRAY || dim == DIM_2D_ARRAY;
			valid = GPUTextureUnit::format_bits(format) != 0;

			uint32_t slot = valid ? texture_slot(resource, sampler) : MAX_TEXTURES;
			if (slot == MAX_TEXTURES) {
				if (valid) warn(0x11000000, "too many textures");
				valid = false;
			}
			else {
				uint32_t info = DD_TEXTURES + slot * 4;
				uint32_t t_image = m->type_image_2d_array(t_float);
				uint32_t sampled = load(m->type_sampled_image(t_image), v_textures[slot]);
				uint32_t texel = 0;
				if (inst == TEX_GET_RESINFO) {
					for (int k = 0; k < 4; k++) raw[k] = data(c(info + k));
				}
				else if (inst == TEX_LD) {
					// Integer texel coordinates
					uint32_t x = m->op(S::OpIAdd, t_uint, {coord_bits[0], c((uint32_t)offset[0])});
					uint32_t y = dim == DIM_1D ? c(0) : m->op(S::OpIAdd, t_uint, {coord_bits[1], c((uint32_t)offset[1])});
					uint32_t layer = array ? coord_bits[dim == DIM_1D_ARRAY ? 1 : 2] : c(0);
					uint32_t inside = m->op(S::OpLogicalAnd, t_bool, {
						m->op(S::OpULessThan, t_bool, {x, data(c(info))}),
						m->op(S::OpULessThan, t_bool, {y, data(c(info + 1))})
					});
					uint32_t max_layer = m->op(S::OpISub, t_uint, {m->ext(S::GLSL_UMax, t_uint, {data(c(info + 2)), c(1)}), c(1)});
					layer = m->ext(S::GLSL_UMin, t_uint, {layer, max_layer});
					x = select(inside, x, c(0));
					y = select(inside, y, c(0));
					uint32_t pos = m->op(S::OpCompositeConstruct, t_ivec3, {
						m->op(S::OpBitcast, t_int, {x}), m->op(S::OpBitcast, t_int, {y}), m->op(S::OpBitcast, t_int, {layer})
					});
					uint32_t image = m->op(S::OpImage, t_image, {sampled});
					texel = m->op(S::OpImageFetch, t_vec4, {image, pos, 2, m->const_int(0)});
					uint32_t zero4 = m->const_null(t_vec4);
					uint32_t t_bvec4 = m->type_vector(t_bool, 4);
					uint32_t inside4 = m->op(S::OpCompositeConstruct, t_bvec4, {inside, inside, inside, inside});
					texel = m->op(S::OpSelect, t_vec4, {inside4, texel, zero4});
				}
				else {
					// Texel space coordinates like the interpreter, then
					// normalized for Vulkan. No mip selection: level 0.
					uint32_t width = m->op(S::OpConvertUToF, t_float, {data(c(info))});
					uint32_t height = m->op(S::OpConvertUToF, t_float, {data(c(info + 1))});
					uint32_t u = coord[0];
					uint32_t v = dim == DIM_1D || dim == DIM_1D_ARRAY ? cf(0) : coord[1];
					if (normalized[0]) u = m->op(S::OpFMul, t_float, {u, width});
					if (normalized[1]) v = m->op(S::OpFMul, t_float, {v, height});
					u = m->op(S::OpFAdd, t_float, {u, cf((float)offset[0])});
					v = m->op(S::OpFAdd, t_float, {v, cf((float)offset[1])});
					u = m->op(S::OpFDiv, t_float, {u, width});
					v = m->op(S::OpFDiv, t_float, {v, height});
					uint32_t layer = cf(0);
					if (array) {
						uint32_t s = coord[dim == DIM_1D_ARRAY ? 1 : 2];
						layer = m->ext(S::GLSL_FMax, t_float, {cf(0), m->ext(S::GLSL_Floor, t_float, {m->op(S::OpFAdd, t_float, {s, cf(0.5f)})})});
					}
					uint32_t pos = m->op(S::OpCompositeConstruct, t_vec3, {u, v, layer});
					texel = m->op(S::OpImageSampleExplicitLod, t_vec4, {sampled, pos, 2, cf(0)});
				}
				if (texel) {
					for (int k = 0; k < 4; k++) {
						uint32_t f = m->op(S::OpCompositeExtract, t_float, {texel, (uint32_t)k});
						raw[k] = integer ? m->op(S::OpConvertFToU, t_uint, {f}) : as_uint(f);
					}
				}
			}
		}

		// DST_SEL of the resource: 0-3 = x-w, 4 = 0, 5 = 1
		uint32_t result[4];
		for (int k = 0; k < 4; k++) {
			uint32_t s = swizzle[k];
			if (!valid) result[k] = c(0);
			else if (s < 4) result[k] = raw[s];
			else if (s == 5) result[k] = c(integer ? 1 : FLOAT_ONE);
			else result[k] = c(0);
		}

		uint32_t dst = word1 & 0x7F;
		uint32_t sel[4] = {(word1 >> 9) & 7, (word1 >> 12) & 7, (word1 >> 15) & 7, (word1 >> 18) & 7};
		for (int k = 0; k < 4; k++) {
			uint32_t value;
			if (sel[k] < 4) value = result[sel[k]];
			else if (sel[k] == 4) value = c(0);
			else if (sel[k] == 5) value = c(FLOAT_ONE);
			else continue;
			store(gpr_pointer(c(dst), k), value);
		}
	}
}


// Window coordinates of the position export, like GPURenderer::shade_vertex
void GPUShaderTranslator::window_position(const Config &config, uint32_t *wx, uint32_t *wy, uint32_t *wz, uint32_t *winv_w) {
	uint32_t pos = load(t_uvec4, m->op(S::OpAccessChain, p_uvec4_private, {v_pos, c(0)}));
	uint32_t x = as_float(m->op(S::OpCompositeExtract, t_uint, {pos, 0}));
	uint32_t y = as_float(m->op(S::OpCompositeExtract, t_uint, {pos, 1}));
	uint32_t z = as_float(m->op(S::OpCompositeExtract, t_uint, {pos, 2}));
	uint32_t w = as_float(m->op(S::OpCompositeExtract, t_uint, {pos, 3}));

	// PA_CL_VTE_CNTL: VTX_XY_FMT (8), VTX_Z_FMT (9): no division by w;
	// VTX_W0_FMT (10): w is not 1/w yet
	uint32_t vte = data(c(DD_VTE));
	auto flag = [&](uint32_t bit) {
		return m->op(S::OpINotEqual, t_bool, {m->op(S::OpBitwiseAnd, t_uint, {vte, c(1 << bit)}), c(0)});
	};
	uint32_t inv_w = m->op(S::OpSelect, t_float, {flag(10), m->op(S::OpFDiv, t_float, {cf(1), w}), w});
	x = m->op(S::OpSelect, t_float, {flag(8), x, m->op(S::OpFMul, t_float, {x, inv_w})});
	y = m->op(S::OpSelect, t_float, {flag(8), y, m->op(S::OpFMul, t_float, {y, inv_w})});
	z = m->op(S::OpSelect, t_float, {flag(9), z, m->op(S::OpFMul, t_float, {z, inv_w})});

	x = m->op(S::OpFAdd, t_float, {m->op(S::OpFMul, t_float, {x, data_float(c(DD_VIEWPORT))}), data_float(c(DD_VIEWPORT + 1))});
	y = m->op(S::OpFAdd, t_float, {m->op(S::OpFMul, t_float, {y, data_float(c(DD_VIEWPORT + 2))}), data_float(c(DD_VIEWPORT + 3))});
	z = m->op(S::OpFAdd, t_float, {m->op(S::OpFMul, t_float, {z, data_float(c(DD_VIEWPORT + 4))}), data_float(c(DD_VIEWPORT + 5))});

	// Snapped to the subpixel grid like GPURenderState::snap
	uint32_t subpixels = data_float(c(DD_SUBPIXELS));
	auto snap = [&](uint32_t value) {
		uint32_t scaled = m->op(S::OpFMul, t_float, {value, subpixels});
		uint32_t lower = m->ext(S::GLSL_Floor, t_float, {scaled});
		switch (config.round_mode) {
			case 0: scaled = lower; break;
			case 1: scaled = m->ext(S::GLSL_Floor, t_float, {m->op(S::OpFAdd, t_float, {scaled, cf(0.5f)})}); break;
			case 2: scaled = m->ext(S::GLSL_RoundEven, t_float, {scaled}); break;
			default: {
				uint32_t half = m->op(S::OpFMul, t_float, {lower, cf(0.5f)});
				uint32_t lower_odd = m->op(S::OpFUnordNotEqual, t_bool, {m->ext(S::GLSL_Floor, t_float, {half}), half});
				uint32_t keep = m->op(S::OpLogicalOr, t_bool, {m->op(S::OpFOrdEqual, t_bool, {scaled, lower}), lower_odd});
				scaled = m->op(S::OpSelect, t_float, {keep, lower, m->op(S::OpFAdd, t_float, {lower, cf(1)})});
				break;
			}
		}
		return m->op(S::OpFDiv, t_float, {scaled, subpixels});
	};
	*wx = snap(x);
	*wy = snap(y);
	*wz = z;
	*winv_w = inv_w;
}

void GPUShaderTranslator::translate_vertex_shader(const GPURenderState &state, const Config &config, std::vector<uint32_t> *spirv) {
	std::unique_ptr<SPIRVModule> module(new SPIRVModule());
	m = module.get();
	begin_module(false);

	if (fetch_program) fetch_function = translate_program(fetch_program, TYPE_FETCH);
	vs_params = 0;
	uint32_t guest = translate_program(reg(SQ_PGM_START_VS) << 8, TYPE_VERTEX);

	// Interface
	uint32_t p_in_uint = m->type_pointer(S::STORAGE_INPUT, t_int);
	uint32_t v_vertex_index = m->variable(p_in_uint, S::STORAGE_INPUT);
	m->decorate(v_vertex_index, S::DECORATION_BUILTIN, {S::BUILTIN_VERTEX_INDEX});
	uint32_t v_instance_index = m->variable(p_in_uint, S::STORAGE_INPUT);
	m->decorate(v_instance_index, S::DECORATION_BUILTIN, {S::BUILTIN_INSTANCE_INDEX});
	uint32_t p_out_vec4 = m->type_pointer(S::STORAGE_OUTPUT, t_vec4);
	uint32_t v_position = m->variable(p_out_vec4, S::STORAGE_OUTPUT);
	m->decorate(v_position, S::DECORATION_BUILTIN, {S::BUILTIN_POSITION});
	std::vector<uint32_t> interface = {v_vertex_index, v_instance_index, v_position};

	// One output per pixel shader input that reads a parameter
	uint32_t outputs[32] = {0};
	for (uint32_t i = 0; i < state.ps_input_count; i++) {
		ps_input_param[i] = state.vs_param(i, vs_params);
		if (ps_input_param[i] < 0) continue;
		outputs[i] = m->variable(p_out_vec4, S::STORAGE_OUTPUT);
		m->decorate(outputs[i], S::DECORATION_LOCATION, {i});
		uint32_t cntl = state.ps_input_cntl[i];
		if ((cntl >> 10) & 1) m->decorate(outputs[i], S::DECORATION_FLAT);
		else if ((cntl >> 12) & 1) m->decorate(outputs[i], S::DECORATION_NO_PERSPECTIVE);
		interface.push_back(outputs[i]);
	}

	uint32_t main = m->begin_function(t_void, t_fn_void);
	uint32_t vertex = as_uint(load(t_int, v_vertex_index));
	uint32_t instance = as_uint(load(t_int, v_instance_index));
	uint32_t indices = data(c(DD_INDICES));

	// Runs the guest program for vertex index n (first dword of the index
	// list + n) and returns the window position and the parameters
	struct Shaded {
		uint32_t pos[4]; // x, y, z, inv_w
		uint32_t params[32];
	};
	auto shade = [&](uint32_t n) {
		Shaded shaded;
		init_state();
		uint32_t index = data(m->op(S::OpIAdd, t_uint, {indices, n}));
		store(gpr_pointer(c(0), 0), m->op(S::OpIAdd, t_uint, {index, data(c(DD_INDEX_OFFSET))}));
		store(gpr_pointer(c(0), 3), instance);
		m->op(S::OpFunctionCall, t_void, {guest});
		window_position(config, &shaded.pos[0], &shaded.pos[1], &shaded.pos[2], &shaded.pos[3]);
		for (uint32_t i = 0; i < state.ps_input_count; i++) {
			if (!outputs[i]) continue;
			uint32_t param = load(t_uvec4, m->op(S::OpAccessChain, p_uvec4_private, {v_param, c(ps_input_param[i])}));
			shaded.params[i] = m->op(S::OpBitcast, t_vec4, {param});
		}
		return shaded;
	};

	Shaded out;
	if (!config.rect) {
		out = shade(vertex);
	}
	else {
		// RECTLIST: three corners of a screen aligned rectangle per three
		// indices, drawn as the triangles (c, a, b) and (a, d, b) where c is
		// the corner with the right angle and d = a + (b - c) (like
		// GPURenderer::draw_rect)
		uint32_t rect = m->op(S::OpUDiv, t_uint, {vertex, c(6)});
		uint32_t k = m->op(S::OpUMod, t_uint, {vertex, c(6)});
		Shaded v[3];
		for (int i = 0; i < 3; i++) {
			v[i] = shade(m->op(S::OpIAdd, t_uint, {m->op(S::OpIMul, t_uint, {rect, c(3)}), c(i)}));
		}
		auto feq = [&](uint32_t a, uint32_t b) { return m->op(S::OpFOrdEqual, t_bool, {a, b}); };
		auto lor = [&](uint32_t a, uint32_t b) { return m->op(S::OpLogicalOr, t_bool, {a, b}); };
		auto land = [&](uint32_t a, uint32_t b) { return m->op(S::OpLogicalAnd, t_bool, {a, b}); };
		uint32_t is_corner[3];
		for (int i = 0; i < 3; i++) {
			const Shaded &a = v[(i + 1) % 3], &b = v[(i + 2) % 3];
			uint32_t shares_x = lor(feq(v[i].pos[0], a.pos[0]), feq(v[i].pos[0], b.pos[0]));
			uint32_t shares_y = lor(feq(v[i].pos[1], a.pos[1]), feq(v[i].pos[1], b.pos[1]));
			is_corner[i] = land(shares_x, shares_y);
		}
		uint32_t corner = select(is_corner[0], c(0), select(is_corner[1], c(1), select(is_corner[2], c(2), c(0))));

		// OpSelect of a vector needs a vector condition in SPIR-V 1.3
		uint32_t t_bvec4 = m->type_vector(t_bool, 4);
		auto choose = [&](uint32_t type, uint32_t cond, uint32_t a, uint32_t b) {
			if (type == t_vec4) cond = m->op(S::OpCompositeConstruct, t_bvec4, {cond, cond, cond, cond});
			return m->op(S::OpSelect, type, {cond, a, b});
		};
		// Picks a value of vertex (corner + offset) % 3
		auto pick = [&](uint32_t type, const uint32_t *values, uint32_t offset) {
			uint32_t index = m->op(S::OpUMod, t_uint, {m->op(S::OpIAdd, t_uint, {corner, c(offset)}), c(3)});
			uint32_t value = values[2];
			value = choose(type, m->op(S::OpIEqual, t_bool, {index, c(1)}), values[1], value);
			value = choose(type, m->op(S::OpIEqual, t_bool, {index, c(0)}), values[0], value);
			return value;
		};
		// Vertex k of (c, a, b, a, d, b), d = a + (b - c)
		auto vertex_value = [&](uint32_t type, const uint32_t *values) {
			uint32_t cv = pick(type, values, 0), av = pick(type, values, 1), bv = pick(type, values, 2);
			uint32_t dv = m->op(S::OpFAdd, type, {av, m->op(S::OpFSub, type, {bv, cv})});
			uint32_t value = bv;
			value = choose(type, m->op(S::OpIEqual, t_bool, {k, c(4)}), dv, value);
			value = choose(type, m->op(S::OpLogicalOr, t_bool, {
				m->op(S::OpIEqual, t_bool, {k, c(1)}), m->op(S::OpIEqual, t_bool, {k, c(3)})}), av, value);
			value = choose(type, m->op(S::OpIEqual, t_bool, {k, c(0)}), cv, value);
			return value;
		};
		for (int p = 0; p < 4; p++) {
			uint32_t values[3] = {v[0].pos[p], v[1].pos[p], v[2].pos[p]};
			out.pos[p] = vertex_value(t_float, values);
		}
		for (uint32_t i = 0; i < state.ps_input_count; i++) {
			if (!outputs[i]) continue;
			uint32_t values[3] = {v[0].params[i], v[1].params[i], v[2].params[i]};
			out.params[i] = vertex_value(t_vec4, values);
		}
	}

	// Window coordinates to Vulkan clip coordinates. The viewport of the
	// pipeline covers the render area, the pixel center is moved to the
	// Vulkan convention, and the clip w is 1 / inv_w so that the
	// interpolation is perspective correct like in the software renderer.
	uint32_t shift = data_float(c(DD_PIXEL_SHIFT));
	uint32_t clip_w = m->op(S::OpFDiv, t_float, {cf(1), out.pos[3]});
	uint32_t ndc_x = m->op(S::OpFSub, t_float, {m->op(S::OpFMul, t_float, {m->op(S::OpFAdd, t_float, {out.pos[0], shift}), data_float(c(DD_NDC_SCALE))}), cf(1)});
	uint32_t ndc_y = m->op(S::OpFSub, t_float, {m->op(S::OpFMul, t_float, {m->op(S::OpFAdd, t_float, {out.pos[1], shift}), data_float(c(DD_NDC_SCALE + 1))}), cf(1)});
	uint32_t position = m->op(S::OpCompositeConstruct, t_vec4, {
		m->op(S::OpFMul, t_float, {ndc_x, clip_w}),
		m->op(S::OpFMul, t_float, {ndc_y, clip_w}),
		m->op(S::OpFMul, t_float, {out.pos[2], clip_w}),
		clip_w
	});
	store(v_position, position);
	for (uint32_t i = 0; i < state.ps_input_count; i++) {
		if (outputs[i]) store(outputs[i], out.params[i]);
	}
	m->op_void(S::OpReturn, {});
	m->end_function();

	m->entry_point(S::MODEL_VERTEX, main, "main", interface);
	*spirv = m->finish();
	m = nullptr;
}

static bool alpha_compare_needs_ord(uint32_t func) {
	return func != 5;
}

void GPUShaderTranslator::translate_pixel_shader(const GPURenderState &state, const Config &config, std::vector<uint32_t> *spirv) {
	std::unique_ptr<SPIRVModule> module(new SPIRVModule());
	m = module.get();
	begin_module(true);

	uint32_t guest = translate_program(reg(SQ_PGM_START_PS) << 8, TYPE_PIXEL);

	std::vector<uint32_t> interface;
	uint32_t p_in_vec4 = m->type_pointer(S::STORAGE_INPUT, t_vec4);
	uint32_t inputs[32] = {0};
	for (uint32_t i = 0; i < state.ps_input_count; i++) {
		if (ps_input_param[i] < 0) continue;
		inputs[i] = m->variable(p_in_vec4, S::STORAGE_INPUT);
		m->decorate(inputs[i], S::DECORATION_LOCATION, {i});
		uint32_t cntl = state.ps_input_cntl[i];
		if ((cntl >> 10) & 1) m->decorate(inputs[i], S::DECORATION_FLAT);
		else if ((cntl >> 12) & 1) m->decorate(inputs[i], S::DECORATION_NO_PERSPECTIVE);
		interface.push_back(inputs[i]);
	}
	uint32_t v_frag_coord = 0, v_front = 0, v_depth = 0;
	if (state.ps_position) {
		v_frag_coord = m->variable(p_in_vec4, S::STORAGE_INPUT);
		m->decorate(v_frag_coord, S::DECORATION_BUILTIN, {S::BUILTIN_FRAG_COORD});
		interface.push_back(v_frag_coord);
	}
	if (state.ps_face) {
		v_front = m->variable(m->type_pointer(S::STORAGE_INPUT, t_bool), S::STORAGE_INPUT);
		m->decorate(v_front, S::DECORATION_BUILTIN, {S::BUILTIN_FRONT_FACING});
		interface.push_back(v_front);
	}
	uint32_t outputs[8] = {0};
	uint32_t output_types[8] = {0};
	for (uint32_t i = 0; i < 8; i++) {
		if (config.targets[i] == TARGET_NONE) continue;
		uint32_t component = config.targets[i] == TARGET_FLOAT ? t_float : config.targets[i] == TARGET_UINT ? t_uint : t_int;
		output_types[i] = m->type_vector(component, 4);
		outputs[i] = m->variable(m->type_pointer(S::STORAGE_OUTPUT, output_types[i]), S::STORAGE_OUTPUT);
		m->decorate(outputs[i], S::DECORATION_LOCATION, {i});
		interface.push_back(outputs[i]);
	}
	if (config.depth_clear) {
		v_depth = m->variable(m->type_pointer(S::STORAGE_OUTPUT, t_float), S::STORAGE_OUTPUT);
		m->decorate(v_depth, S::DECORATION_BUILTIN, {S::BUILTIN_FRAG_DEPTH});
		interface.push_back(v_depth);
	}

	uint32_t main = m->begin_function(t_void, t_fn_void);
	init_state();

	// Interpolated inputs, or DEFAULT_VAL (9-8)
	for (uint32_t i = 0; i < state.ps_input_count; i++) {
		uint32_t value;
		if (inputs[i]) {
			value = m->op(S::OpBitcast, t_uvec4, {load(t_vec4, inputs[i])});
		}
		else {
			uint32_t def = (state.ps_input_cntl[i] >> 8) & 3;
			uint32_t xyz = c(def >= 2 ? FLOAT_ONE : 0);
			value = m->const_composite(t_uvec4, {xyz, xyz, xyz, c(def & 1 ? FLOAT_ONE : 0)});
		}
		store(gpr_pointer(c(i), -1), value);
	}
	if (v_frag_coord) {
		uint32_t frag = load(t_vec4, v_frag_coord);
		uint32_t shift = data_float(c(DD_PIXEL_SHIFT));
		uint32_t x = m->op(S::OpFSub, t_float, {m->op(S::OpCompositeExtract, t_float, {frag, 0}), shift});
		uint32_t y = m->op(S::OpFSub, t_float, {m->op(S::OpCompositeExtract, t_float, {frag, 1}), shift});
		uint32_t value = m->op(S::OpCompositeConstruct, t_vec4, {x, y,
			m->op(S::OpCompositeExtract, t_float, {frag, 2}), m->op(S::OpCompositeExtract, t_float, {frag, 3})});
		store(gpr_pointer(c(state.ps_position_gpr), -1), m->op(S::OpBitcast, t_uvec4, {value}));
	}
	if (v_front) {
		uint32_t front = load(t_bool, v_front);
		store(gpr_pointer(c(state.ps_face_gpr), state.ps_face_chan),
			select(front, c(state.ps_face_all_bits ? 0xFFFFFFFF : FLOAT_ONE), c(0)));
	}

	m->op_void(S::OpFunctionCall, {t_void, m->id(), guest});

	kill_if(load(t_bool, v_killed));
	if (config.alpha_test) {
		uint32_t pixel0 = load(t_uvec4, m->op(S::OpAccessChain, p_uvec4_private, {v_pixel, c(0)}));
		uint32_t alpha = as_float(m->op(S::OpCompositeExtract, t_uint, {pixel0, 3}));
		uint32_t ref = data_float(c(DD_ALPHA_REF));
		uint32_t pass;
		switch (config.alpha_func) {
			case 0: pass = m->const_bool(false); break;
			case 1: pass = m->op(S::OpFOrdLessThan, t_bool, {alpha, ref}); break;
			case 2: pass = m->op(S::OpFOrdEqual, t_bool, {alpha, ref}); break;
			case 3: pass = m->op(S::OpFOrdLessThanEqual, t_bool, {alpha, ref}); break;
			case 4: pass = m->op(S::OpFOrdGreaterThan, t_bool, {alpha, ref}); break;
			case 5: pass = m->op(S::OpFUnordNotEqual, t_bool, {alpha, ref}); break;
			case 6: pass = m->op(S::OpFOrdGreaterThanEqual, t_bool, {alpha, ref}); break;
			default: pass = m->const_bool(true); break;
		}
		(void)alpha_compare_needs_ord;
		uint32_t exported = m->op(S::OpINotEqual, t_bool, {m->op(S::OpBitwiseAnd, t_uint, {load(t_uint, v_pixel_mask), c(1)}), c(0)});
		kill_if(m->op(S::OpLogicalAnd, t_bool, {exported, m->op(S::OpLogicalNot, t_bool, {pass})}));
	}

	for (uint32_t i = 0; i < 8; i++) {
		if (!outputs[i]) continue;
		uint32_t value = load(t_uvec4, m->op(S::OpAccessChain, p_uvec4_private, {v_pixel, c(i)}));
		store(outputs[i], m->op(S::OpBitcast, output_types[i], {value}));
	}
	if (v_depth) store(v_depth, data_float(c(DD_DEPTH_CLEAR)));
	m->op_void(S::OpReturn, {});
	m->end_function();

	m->entry_point(S::MODEL_FRAGMENT, main, "main", interface);
	m->execution_mode(main, S::MODE_ORIGIN_UPPER_LEFT);
	if (v_depth) m->execution_mode(main, S::MODE_DEPTH_REPLACING);
	*spirv = m->finish();
	m = nullptr;
}

void GPUShaderTranslator::translate(const uint32_t *regs, const GPURenderState &state, const Config &config, Program *program) {
	this->regs = regs;
	this->program = program;
	code_words.clear();
	program->kcache.clear();
	program->buffers.clear();
	program->textures.clear();
	program->regs.clear();
	program->code.clear();

	// Registers that GPURenderState read for the parameter routing
	for (uint32_t i = 0; i < 8; i++) reg(SPI_VS_OUT_ID_0 + i * 4);
	for (uint32_t i = 0; i < 32; i++) reg(SPI_PS_INPUT_CNTL_0 + i * 4);
	reg(SPI_PS_IN_CONTROL_0);
	reg(SPI_PS_IN_CONTROL_1);
	fetch_program = reg(SQ_PGM_START_FS) << 8;

	translate_vertex_shader(state, config, &program->vs);
	translate_pixel_shader(state, config, &program->ps);

	// Shader code as ranges of bytes
	uint32_t start = 0, end = 0;
	auto flush = [&]() {
		if (end > start) {
			std::vector<uint8_t> bytes(end - start);
			physmem->read(start, bytes.data(), bytes.size());
			program->code.push_back(std::make_pair(start, bytes));
		}
	};
	for (uint32_t addr : code_words) {
		if (addr != end) {
			flush();
			start = addr;
		}
		end = addr + 8;
	}
	flush();
}
