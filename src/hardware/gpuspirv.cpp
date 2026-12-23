#include "hardware/gpuspirv.h"
#include "hardware/gpubackend.h"
#include "hardware/gpuregs.h"
#include "hardware/gputexture.h"

#include "common/spirv.h"
#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>
#include <memory>

#include <cfloat>
#include <cstring>


typedef SPIRVModule S;

static const uint32_t GENERATED_NAN = 0xFFC00000; // a NaN that an ALU operation generates

// CF_INST (word1 bits 29-23) and CF_ALU_INST (word1 bits 29-26)
// [R: AMD R700-Family Instruction Set Architecture], as in GPUShader
enum {
	CF_NOP = 0,
	CF_TEX = 1,
	CF_VTX = 2,
	CF_VTX_TC = 3,
	CF_LOOP_START = 4,
	CF_LOOP_END = 5,
	CF_LOOP_START_DX10 = 6,
	CF_LOOP_START_NO_AL = 7,
	CF_LOOP_CONTINUE = 8,
	CF_LOOP_BREAK = 9,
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
	OP2_KILLGT_UINT = 0x40,
	OP2_KILLGE_UINT = 0x41,
	OP2_PRED_SETE_INT = 0x42,
	OP2_PRED_SETGT_INT = 0x43,
	OP2_PRED_SETGE_INT = 0x44,
	OP2_PRED_SETNE_INT = 0x45,
	OP2_KILLE_INT = 0x46,
	OP2_KILLGT_INT = 0x47,
	OP2_KILLGE_INT = 0x48,
	OP2_KILLNE_INT = 0x49,
	OP2_DOT4 = 0x50,
	OP2_DOT4_IEEE = 0x51,
	OP2_CUBE = 0x52,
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
static const uint32_t TEX_VTX_FETCH = 0x00;
static const uint32_t TEX_LD = 0x03;
static const uint32_t TEX_GET_RESINFO = 0x04;
static const uint32_t TEX_GET_LOD = 0x06;
static const uint32_t OP_GROUP_NON_UNIFORM_QUAD_BROADCAST = 365;
static const uint32_t SCOPE_SUBGROUP = 3;
static const uint32_t TEX_GET_GRADIENTS_H = 0x07;
static const uint32_t TEX_GET_GRADIENTS_V = 0x08;
static const uint32_t TEX_SET_GRADIENTS_H = 0x0B;
static const uint32_t TEX_SET_GRADIENTS_V = 0x0C;
static const uint32_t TEX_FETCH4 = 0x0F;
static const uint32_t TEX_SAMPLE = 0x10;
static const uint32_t TEX_SAMPLE_C_G_LZ = 0x1F;

// Resources (SQ_TEX_RESOURCE_WORD6 TYPE)
static const uint32_t RESOURCE_TEXTURE = 2;
static const uint32_t RESOURCE_BUFFER = 3;

static const uint32_t FLOAT_ONE = 0x3F800000;
static const uint32_t MAX_CF = 0x1000; // CF instructions of a program
static const uint32_t STACK_SIZE = 32;
static const uint32_t MAX_LOOPS = 8;
static const uint32_t MAX_INSTRUCTIONS = 0x100000; // CF instructions per invocation, as in GPUShader
static const uint32_t MAX_GPRS = 128;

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
	host_fma = false;
}

void GPUShaderTranslator::warn(uint32_t key, const char *message) {
	warnings->warn(key, message);
}

// The bits of a register in mask; the code may only depend on these
uint32_t GPUShaderTranslator::reg(uint32_t offset, uint32_t mask) {
	uint32_t value = regs[offset / 4];
	for (Register &dep : program->regs) {
		if (dep.offset != offset) continue;
		dep.mask |= mask;
		dep.value = value & dep.mask;
		return value & mask;
	}
	program->regs.push_back(Register{offset, mask, value & mask});
	return value & mask;
}

// Shader code is little endian, like in the interpreter
uint64_t GPUShaderTranslator::read64(uint32_t addr) {
	code_words.insert(addr);
	uint32_t lo = swap32(physmem->read<uint32_t>(addr));
	uint32_t hi = swap32(physmem->read<uint32_t>(addr + 4));
	return lo | ((uint64_t)hi << 32);
}

bool GPUShaderTranslator::matches(const Program &program, const uint32_t *regs) {
	for (const Register &dep : program.regs) {
		if ((regs[dep.offset / 4] & dep.mask) != dep.value) return false;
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

// Module setup: types, the draw data and the interpreter state as private
// variables
void GPUShaderTranslator::begin_module(bool pixel) {
	this->pixel = pixel;
	quad_derivatives = false;
	m->capability(1); // Shader
	m->capability(10); // Float64
	m->capability(11); // Int64

	t_void = m->type_void();
	t_bool = m->type_bool();
	t_uint = m->type_uint();
	t_int = m->type_int();
	t_float = m->type_float();
	t_uint64 = m->type_uint64();
	t_int64 = m->type_int64();
	t_double = m->type_double();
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
	p_uint_buffer = m->type_pointer(S::STORAGE_BUFFER, t_uint);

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
	v_pixel = private_var(m->type_array(t_uvec4, 8));
	v_pixel_mask = private_var(t_uint);
	v_depth = private_var(t_uint);
	v_depth_written = private_var(t_bool);
	v_loop_index = private_var(t_int);
	v_interpolated = private_var(m->type_array(t_uint, 4));
	v_gradients = private_var(m->type_array(t_uvec4, 2));
}

// Interpreter state at the start of an invocation
void GPUShaderTranslator::init_state() {
	store(v_gpr, m->const_null(m->type_array(t_uvec4, MAX_GPRS)));
	store(v_active, m->const_bool(true));
	store(v_predicate, m->const_bool(false));
	store(v_killed, m->const_bool(false));
	store(v_ar, m->const_null(m->type_array(t_int, 4)));
	store(v_loop_index, m->const_int(0));
	store(v_pv, m->const_null(m->type_array(t_uint, 4)));
	store(v_ps, c(0));
	store(v_pixel_mask, c(0));
	store(v_depth, c(0));
	store(v_depth_written, m->const_bool(false));
	// The first GPRs hold the interpolated inputs (GPUShader::run)
	for (uint32_t i = 0; i < 4; i++) {
		uint32_t inputs = config->ps_input_count;
		uint32_t bits = inputs >= (i + 1) * 32 ? 0xFFFFFFFF : inputs > i * 32 ? (1u << (inputs - i * 32)) - 1 : 0;
		store(m->op(S::OpAccessChain, p_uint_private, {v_interpolated, c(i)}), c(bits));
	}
	store(v_gradients, m->const_null(m->type_array(t_uvec4, 2)));
}

// The offset of relative addressing: AR.x-w (INDEX_MODE 0-3) or aL
uint32_t GPUShaderTranslator::index_offset(uint32_t index_mode) {
	if (index_mode < 4) return load(t_int, m->op(S::OpAccessChain, p_int_private, {v_ar, c(index_mode)}));
	return load(t_int, v_loop_index);
}

// A write to the GPR ends its interpolated value
void GPUShaderTranslator::clear_interpolated(uint32_t gpr, uint32_t write) {
	uint32_t pointer = m->op(S::OpAccessChain, p_uint_private, {v_interpolated, m->op(S::OpShiftRightLogical, t_uint, {gpr, c(5)})});
	uint32_t mask = m->op(S::OpShiftLeftLogical, t_uint, {c(1), m->op(S::OpBitwiseAnd, t_uint, {gpr, c(31)})});
	uint32_t old = load(t_uint, pointer);
	uint32_t value = m->op(S::OpBitwiseAnd, t_uint, {old, m->op(S::OpNot, t_uint, {mask})});
	if (write) value = select(write, value, old);
	store(pointer, value);
}

uint32_t GPUShaderTranslator::buffer_slot(uint32_t resource) {
	for (size_t i = 0; i < program->buffers.size(); i++) {
		if (program->buffers[i] == resource) return i;
	}
	if (program->buffers.size() >= MAX_BUFFERS) return MAX_BUFFERS;
	program->buffers.push_back(resource);
	return program->buffers.size() - 1;
}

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
		if (opcode == CF_JUMP || opcode == CF_ELSE || opcode == CF_CALL || opcode == CF_LOOP_START ||
			opcode == CF_LOOP_START_NO_AL || opcode == CF_LOOP_START_DX10 || opcode == CF_LOOP_BREAK ||
			opcode == CF_LOOP_CONTINUE)
		{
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
	flow.steps = m->local(p_uint_function);
	uint32_t p_loops = m->type_pointer(S::STORAGE_FUNCTION, m->type_array(t_uint, MAX_LOOPS));
	flow.loop_start = m->local(p_loops);
	flow.loop_stack = m->local(p_loops);
	flow.loop_count = m->local(p_loops);
	flow.loop_flags = m->local(p_loops);
	flow.loop_increment = m->local(p_loops);
	flow.loop_saved = m->local(p_loops);
	flow.lsp = m->local(p_uint_function);
	store(flow.pc, c(0));
	store(flow.running, m->const_bool(true));
	store(flow.sp, c(0));
	store(flow.csp, c(0));
	store(flow.steps, c(0));
	store(flow.lsp, c(0));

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
	// A killed pixel stops like in GPUShader::run, so does one that reached
	// the instruction limit
	m->label(cont);
	uint32_t steps = m->op(S::OpIAdd, t_uint, {load(t_uint, flow.steps), c(1)});
	store(flow.steps, steps);
	uint32_t again = land(land(load(t_bool, flow.running), lnot(load(t_bool, v_killed))),
		m->op(S::OpULessThan, t_bool, {steps, c(MAX_INSTRUCTIONS)}));
	m->op_void(S::OpBranchConditional, {again, header, exit});
	m->label(exit);
	m->op_void(S::OpReturn, {});
	m->end_function();
	return function;
}

// COND: 0 = active, 1 = never, 2 = bool constant, 3 = not bool constant
uint32_t GPUShaderTranslator::cf_condition(Flow &flow, uint32_t cond, uint32_t cf_const) {
	if (cond == 0) return m->const_bool(true);
	if (cond == 1) return m->const_bool(false);
	uint32_t bools = data(c(DD_BOOL_PS));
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

// One CF instruction, like GPUShader::exec_cf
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

		// JUMP and ELSE pop POP_COUNT entries only when they jump
		case CF_JUMP: {
			uint32_t active = load(t_bool, v_active);
			uint32_t condition = cf_condition(flow, cond, cf_const);
			begin_if(lor(lnot(active), lnot(condition)));
			pop_active(flow, pop_count);
			store(flow.pc, c(addr));
			end_if();
			break;
		}

		case CF_ELSE: {
			uint32_t active = load(t_bool, v_active);
			uint32_t now = land(lnot(active), stack_top(flow));
			store(v_active, now);
			begin_if(lnot(now));
			pop_active(flow, pop_count);
			store(flow.pc, c(addr));
			end_if();
			break;
		}

		// Loops like GPUShader::exec_cf
		case CF_LOOP_START:
		case CF_LOOP_START_NO_AL:
		case CF_LOOP_START_DX10: {
			bool dx10 = opcode == CF_LOOP_START_DX10;
			bool set_index = opcode == CF_LOOP_START;
			// SQ_LOOP_CONST: count 11-0, init 23-12, increment 31-24
			uint32_t value = reg(SQ_LOOP_CONST_0 + (flow.type == TYPE_PIXEL ? 0 : 32) * 4 + cf_const * 4);
			uint32_t loop_count = value & 0xFFF;
			int32_t increment = (int8_t)(value >> 24);
			uint32_t skip = lor(lnot(load(t_bool, v_active)), lnot(cf_condition(flow, cond, cf_const)));
			if (!dx10 && loop_count == 0) skip = m->const_bool(true);
			begin_if(skip);
			pop_active(flow, pop_count);
			store(flow.pc, c(addr));
			end_if();
			begin_if(lnot(skip));
			uint32_t saved = as_uint(load(t_int, v_loop_index));
			if (set_index) store(v_loop_index, m->const_int((value >> 12) & 0xFFF));
			uint32_t lsp = load(t_uint, flow.lsp);
			begin_if(m->op(S::OpULessThan, t_bool, {lsp, c(MAX_LOOPS)}));
			auto set = [&](uint32_t array, uint32_t v) { store(m->op(S::OpAccessChain, p_uint_function, {array, lsp}), v); };
			set(flow.loop_start, c(pc + 1));
			set(flow.loop_stack, load(t_uint, flow.sp));
			set(flow.loop_count, c(loop_count));
			set(flow.loop_flags, c((dx10 ? 1 : 0) | (set_index ? 2 : 0)));
			set(flow.loop_increment, c((uint32_t)increment));
			set(flow.loop_saved, saved);
			store(flow.lsp, m->op(S::OpIAdd, t_uint, {lsp, c(1)}));
			end_if();
			end_if();
			break;
		}

		case CF_LOOP_END: {
			uint32_t lsp = load(t_uint, flow.lsp);
			begin_if(m->op(S::OpUGreaterThan, t_bool, {lsp, c(0)}));
			uint32_t top = m->op(S::OpISub, t_uint, {lsp, c(1)});
			auto get = [&](uint32_t array) { return m->op(S::OpAccessChain, p_uint_function, {array, top}); };
			store(flow.sp, load(t_uint, get(flow.loop_stack)));
			uint32_t flags = load(t_uint, get(flow.loop_flags));
			uint32_t dx10 = bit(flags, c(0)), set_index = bit(flags, c(1));
			uint32_t count = m->op(S::OpISub, t_uint, {load(t_uint, get(flow.loop_count)), c(1)});
			count = select(dx10, load(t_uint, get(flow.loop_count)), count);
			store(get(flow.loop_count), count);
			uint32_t again = land(load(t_bool, v_active), lor(dx10, m->op(S::OpINotEqual, t_bool, {count, c(0)})));
			begin_if(again);
			uint32_t index = load(t_int, v_loop_index);
			uint32_t increment = m->op(S::OpBitcast, t_int, {load(t_uint, get(flow.loop_increment))});
			store(v_loop_index, select_type(t_int, set_index, m->op(S::OpIAdd, t_int, {index, increment}), index));
			store(flow.pc, load(t_uint, get(flow.loop_start)));
			end_if();
			begin_if(lnot(again));
			// Every pixel that entered the loop was active
			store(v_active, m->const_bool(true));
			store(v_loop_index, m->op(S::OpBitcast, t_int, {load(t_uint, get(flow.loop_saved))}));
			store(flow.lsp, top);
			pop_active(flow, pop_count);
			end_if();
			end_if();
			break;
		}

		case CF_LOOP_BREAK:
		case CF_LOOP_CONTINUE: {
			uint32_t lsp = load(t_uint, flow.lsp);
			uint32_t taken = land(land(load(t_bool, v_active), cf_condition(flow, cond, cf_const)),
				m->op(S::OpUGreaterThan, t_bool, {lsp, c(0)}));
			begin_if(taken);
			uint32_t top = m->op(S::OpISub, t_uint, {lsp, c(1)});
			store(flow.sp, load(t_uint, m->op(S::OpAccessChain, p_uint_function, {flow.loop_stack, top})));
			store(v_active, m->const_bool(opcode == CF_LOOP_CONTINUE));
			store(flow.pc, c(addr));
			end_if();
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

		// Only vertex shaders call the fetch shader
		case CF_CALL_FS:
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

		// Like GPUShader::exec_export of a pixel shader
		uint32_t index = base + i;
		if (type == 0 && index < 8) {
			store(m->op(S::OpAccessChain, p_uvec4_private, {v_pixel, c(index)}), value);
			store(v_pixel_mask, m->op(S::OpBitwiseOr, t_uint, {load(t_uint, v_pixel_mask), c(1 << index)}));
		}
		else if (type == 0 && index == 61) {
			store(v_depth, m->op(S::OpCompositeExtract, t_uint, {value, 0}));
			store(v_depth_written, m->const_bool(true));
		}
		else if (type == 0) {
			warn(0x04000000 | index, StringUtils::format("pixel export %i not implemented", index).c_str());
		}
		else if (type == 3) {
			warn(0x05000000 | type, StringUtils::format("export type %i not implemented", type).c_str());
		}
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
		while (!last) {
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
			// A group has at most 5 instructions (GPUShader::AluGroup)
			if (group.size() < 5) group.push_back(inst);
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
	uint32_t offset = rel ? as_uint(index_offset(index_mode)) : c(0);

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
		// As float operations of the host CPU: exact with denormals, a NaN
		// comes out quiet
		if (!inst.op3 && is_float) {
			uint32_t omod = (inst.word1 >> 5) & 3;
			if (omod) {
				uint32_t scaled = omod == 3 ? alu_halve(value) : alu_double(value);
				if (omod == 2) scaled = alu_double(scaled);
				value = select(is_nan_bits(value), m->op(S::OpBitwiseOr, t_uint, {value, c(0x400000)}), scaled);
			}
		}
		if ((inst.word1 >> 31) && is_float) {
			// On the bits: positive numbers up to infinity, not NaN
			uint32_t positive = m->op(S::OpULessThanEqual, t_bool, {value, c(0x7F800000)});
			value = select(positive, m->ext(S::GLSL_UMin, t_uint, {value, c(FLOAT_ONE)}), c(0));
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
			uint32_t offset = as_uint(index_offset((inst.word0 >> 26) & 7));
			result.gpr = m->op(S::OpBitwiseAnd, t_uint, {m->op(S::OpIAdd, t_uint, {c(gpr), offset}), c(0x7F)});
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
		clear_interpolated(result.gpr, result.write);
	}
	for (int i = 0; i < 4; i++) {
		if (pv[i]) store(m->op(S::OpAccessChain, p_uint_private, {v_pv, c(i)}), pv[i]);
	}
	if (ps) store(v_ps, ps);
}

uint32_t GPUShaderTranslator::alu_op2(const AluInst &inst, const uint32_t *src, const uint32_t (*vec)[2], bool *write) {
	uint32_t a = src[0], b = src[1];
	uint32_t fa = alu_input(a), fb = alu_input(b);
	uint32_t xa = alu_input_float(a), xb = alu_input_float(b); // the same as floats
	uint32_t ia = m->op(S::OpBitcast, t_int, {a}), ib = m->op(S::OpBitcast, t_int, {b});
	bool update_exec = (inst.word1 >> 2) & 1;
	bool update_pred = (inst.word1 >> 3) & 1;
	uint32_t one = c(FLOAT_ONE), zero = c(0), ones = c(0xFFFFFFFF);

	auto uop = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_uint, {x, y}); };
	auto cmp = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_bool, {x, y}); };
	auto dext = [&](uint32_t inst, uint32_t x) { return m->ext(inst, t_double, {x}); };
	auto dsel = [&](uint32_t cond, uint32_t x, uint32_t y) { return select_type(t_double, cond, x, y); };
	auto is_zero = [&](uint32_t x) { return cmp(S::OpFOrdEqual, x, cd(0)); };
	auto fsel = [&](uint32_t cond, uint32_t x, uint32_t y) { return select_type(t_float, cond, x, y); };
	// The rounding functions are exact in float; -0.5 gives -0
	auto round = [&](uint32_t inst) {
		uint32_t bits = uop(S::OpBitwiseAnd, alu_result_float(m->ext(inst, t_float, {xa})), c(0x7FFFFFFF));
		return select(is_nan_bits(a), a, uop(S::OpBitwiseOr, bits, uop(S::OpBitwiseAnd, a, c(0x80000000))));
	};
	auto mul_dx9 = [&](uint32_t x, uint32_t y) { return dsel(lor(is_zero(x), is_zero(y)), cd(0), dmul(x, y)); };
	// One float operand: a NaN is the result
	auto unary = [&](uint32_t value) { return select(is_nan_bits(a), a, alu_result(value)); };
	auto pred = [&](uint32_t cond) {
		if (update_exec) store(v_active, cond);
		if (update_pred) store(v_predicate, cond);
		return select(cond, one, zero);
	};
	auto kill = [&](uint32_t cond) {
		store(v_killed, lor(load(t_bool, v_killed), cond));
		store(v_active, land(load(t_bool, v_active), lnot(cond)));
		return select(cond, one, zero);
	};
	auto mova = [&](uint32_t value) { // uint bits of an int
		uint32_t i = m->op(S::OpBitcast, t_int, {value});
		i = m->ext(S::GLSL_SMax, t_int, {i, m->const_int(-256)});
		i = m->ext(S::GLSL_SMin, t_int, {i, m->const_int(255)});
		store(m->op(S::OpAccessChain, p_int_private, {v_ar, c((inst.word1 >> 29) & 3)}), i);
	};
	// less_dx10: denormals compare as zero, -0 < +0
	auto less_dx10 = [&](uint32_t x, uint32_t y) {
		auto flush = [&](uint32_t v) {
			return select(ieq(uop(S::OpBitwiseAnd, v, c(0x7F800000)), c(0)), uop(S::OpBitwiseAnd, v, c(0x80000000)), v);
		};
		x = flush(x);
		y = flush(y);
		uint32_t zeros = ieq(uop(S::OpBitwiseOr, x, y), c(0x80000000));
		uint32_t less = cmp(S::OpFOrdLessThan, as_float(x), as_float(y));
		return land(lnot(ieq(x, y)), select_type(t_bool, zeros, ieq(x, c(0x80000000)), less));
	};
	auto minmax_dx10 = [&](bool max) {
		uint32_t nan_a = is_nan_bits(a), nan_b = is_nan_bits(b);
		uint32_t less = less_dx10(a, b);
		uint32_t value = max ? select(less, b, a) : select(less, a, b);
		value = select(nan_b, a, value);
		return select(nan_a, select(nan_b, a, b), value);
	};
	// flt_to_int / flt_to_uint of gpushader.cpp (the operand is the float
	// of the flushed input)
	auto flt_to_int = [&]() {
		uint32_t f = xa;
		uint32_t value = float_to_int(f);
		value = select(cmp(S::OpFOrdLessThanEqual, f, cf(-2147483648.0f)), c(0x80000000), value);
		value = select(cmp(S::OpFOrdGreaterThanEqual, f, cf(2147483647.0f)), c(0x7FFFFFFF), value);
		return select(m->op(S::OpIsNan, t_bool, {f}), zero, value);
	};
	auto flt_to_uint = [&]() {
		uint32_t f = xa;
		uint32_t low = lor(m->op(S::OpIsNan, t_bool, {f}), cmp(S::OpFOrdLessThanEqual, f, cf(0)));
		uint32_t value = float_to_uint(f);
		value = select(cmp(S::OpFOrdGreaterThanEqual, f, cf(4294967295.0f)), ones, value);
		return select(low, zero, value);
	};
	auto recip = [&]() { return div_double(cd(1), fa); };
	auto recip_sqrt = [&]() { return div_double(cd(1), sqrt_double(fa)); };

	switch (inst.opcode) {
		case OP2_ADD: return alu_add(a, b);
		case OP2_MUL:
			return select(lor(cmp(S::OpFOrdEqual, xa, cf(0)), cmp(S::OpFOrdEqual, xb, cf(0))), zero, alu_mul(a, b));
		case OP2_MUL_IEEE: return alu_mul(a, b);
		case OP2_MAX: return alu_result_float(fsel(cmp(S::OpFOrdGreaterThanEqual, xa, xb), xa, xb));
		case OP2_MIN: return alu_result_float(fsel(cmp(S::OpFOrdLessThan, xa, xb), xa, xb));
		case OP2_MAX_DX10: return minmax_dx10(true);
		case OP2_MIN_DX10: return minmax_dx10(false);
		case OP2_SETE: return select(cmp(S::OpFOrdEqual, xa, xb), one, zero);
		case OP2_SETGT: return select(cmp(S::OpFOrdGreaterThan, xa, xb), one, zero);
		case OP2_SETGE: return select(cmp(S::OpFOrdGreaterThanEqual, xa, xb), one, zero);
		case OP2_SETNE: return select(cmp(S::OpFUnordNotEqual, xa, xb), one, zero);
		case OP2_SETE_DX10: return select(cmp(S::OpFOrdEqual, xa, xb), ones, zero);
		case OP2_SETGT_DX10: return select(cmp(S::OpFOrdGreaterThan, xa, xb), ones, zero);
		case OP2_SETGE_DX10: return select(cmp(S::OpFOrdGreaterThanEqual, xa, xb), ones, zero);
		case OP2_SETNE_DX10: return select(cmp(S::OpFUnordNotEqual, xa, xb), ones, zero);
		case OP2_FRACT: return select(is_nan_bits(a), a, alu_result_float(fsub(xa, m->ext(S::GLSL_Floor, t_float, {xa}))));
		case OP2_TRUNC: return round(S::GLSL_Trunc);
		case OP2_CEIL: return round(S::GLSL_Ceil);
		case OP2_RNDNE: return round(S::GLSL_RoundEven);
		case OP2_FLOOR: return round(S::GLSL_Floor);
		case OP2_MOVA: mova(double_to_int(dext(S::GLSL_Floor, dadd(fa, cd(0.5))))); return a;
		case OP2_MOVA_FLOOR: mova(double_to_int(dext(S::GLSL_Floor, fa))); return a;
		case OP2_MOVA_INT:
		case OP2_MOVA_GPR_INT:
			mova(a);
			return a;
		case OP2_MOV: return a;
		case OP2_NOP: *write = false; return zero;
		case OP2_PRED_SETGT_UINT: return pred(cmp(S::OpUGreaterThan, a, b));
		case OP2_PRED_SETGE_UINT: return pred(cmp(S::OpUGreaterThanEqual, a, b));
		case OP2_PRED_SETE: return pred(cmp(S::OpFOrdEqual, xa, xb));
		case OP2_PRED_SETGT: return pred(cmp(S::OpFOrdGreaterThan, xa, xb));
		case OP2_PRED_SETGE: return pred(cmp(S::OpFOrdGreaterThanEqual, xa, xb));
		case OP2_PRED_SETNE: return pred(cmp(S::OpFUnordNotEqual, xa, xb));
		case OP2_KILLE: return kill(cmp(S::OpFOrdEqual, xa, xb));
		case OP2_KILLGT: return kill(cmp(S::OpFOrdGreaterThan, xa, xb));
		case OP2_KILLGE: return kill(cmp(S::OpFOrdGreaterThanEqual, xa, xb));
		case OP2_KILLNE: return kill(cmp(S::OpFUnordNotEqual, xa, xb));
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
		case OP2_KILLGT_UINT: return kill(cmp(S::OpUGreaterThan, a, b));
		case OP2_KILLGE_UINT: return kill(cmp(S::OpUGreaterThanEqual, a, b));
		case OP2_KILLE_INT: return kill(cmp(S::OpIEqual, a, b));
		case OP2_KILLGT_INT: return kill(cmp(S::OpSGreaterThan, ia, ib));
		case OP2_KILLGE_INT: return kill(cmp(S::OpSGreaterThanEqual, ia, ib));
		case OP2_KILLNE_INT: return kill(cmp(S::OpINotEqual, a, b));
		case OP2_PRED_SETE_INT: return pred(cmp(S::OpIEqual, a, b));
		case OP2_PRED_SETGT_INT: return pred(cmp(S::OpSGreaterThan, ia, ib));
		case OP2_PRED_SETGE_INT: return pred(cmp(S::OpSGreaterThanEqual, ia, ib));
		case OP2_PRED_SETNE_INT: return pred(cmp(S::OpINotEqual, a, b));

		// DOT4_IEEE: one rounding of the sum, a NaN operand gives the
		// generated NaN
		case OP2_DOT4:
		case OP2_DOT4_IEEE: {
			uint32_t sum = cd(0), nan = m->const_bool(false);
			for (int i = 0; i < 4; i++) {
				nan = lor(nan, lor(is_nan_bits(vec[i][0]), is_nan_bits(vec[i][1])));
				uint32_t x = alu_input(vec[i][0]), y = alu_input(vec[i][1]);
				sum = dadd(sum, inst.opcode == OP2_DOT4 ? mul_dx9(x, y) : dmul(x, y));
			}
			return select(nan, c(GENERATED_NAN), alu_result(sum));
		}
		// CUBE like the interpreter: slot x T, y S, z twice the major axis,
		// w the face
		case OP2_CUBE: {
			uint32_t x = vec[2][0], y = vec[3][0], z = vec[0][0];
			auto neg = [&](uint32_t v) { return m->op(S::OpBitwiseXor, t_uint, {v, c(0x80000000)}); };
			auto mag = [&](uint32_t v) { return as_float(m->op(S::OpBitwiseAnd, t_uint, {v, c(0x7FFFFFFF)})); };
			auto ge = [&](uint32_t a, uint32_t b) { return m->op(S::OpFOrdGreaterThanEqual, t_bool, {mag(a), mag(b)}); };
			auto negative = [&](uint32_t v) { return m->op(S::OpFOrdLessThan, t_bool, {as_float(v), cf(0)}); };
			uint32_t z_major = land(ge(z, x), ge(z, y));
			uint32_t y_major = ge(y, x);
			uint32_t zv, yv, xv;
			switch (inst.slot & 3) {
				case 0: // T
					zv = neg(y);
					yv = select(negative(y), neg(z), z);
					xv = neg(y);
					break;
				case 1: // S
					zv = select(negative(z), neg(x), x);
					yv = x;
					xv = select(negative(x), z, neg(z));
					break;
				case 2: // 2 * major axis
					zv = as_uint(fmul(as_float(z), cf(2)));
					yv = as_uint(fmul(as_float(y), cf(2)));
					xv = as_uint(fmul(as_float(x), cf(2)));
					break;
				default: // face
					zv = select(negative(z), c(0x40A00000), c(0x40800000)); // 5, 4
					yv = select(negative(y), c(0x40400000), c(0x40000000)); // 3, 2
					xv = select(negative(x), c(0x3F800000), c(0)); // 1, 0
					break;
			}
			return select(z_major, zv, select(y_major, yv, xv));
		}
		case OP2_MAX4: {
			uint32_t max = alu_input(vec[0][0]);
			for (int i = 1; i < 4; i++) max = double_max(max, alu_input(vec[i][0]));
			return alu_result(max);
		}

		case OP2_EXP_IEEE: return unary(exp2_double(fa));
		case OP2_LOG_IEEE: return select(is_nan_bits(a), a, log2_result(log2_double(fa)));
		case OP2_LOG_CLAMPED: {
			uint32_t r = log2_double(fa);
			uint32_t minus_inf = land(m->op(S::OpIsInf, t_bool, {r}), cmp(S::OpFOrdLessThan, r, cd(0)));
			r = dsel(minus_inf, cd(-FLT_MAX), r);
			return select(is_nan_bits(a), a, log2_result(r));
		}
		case OP2_RECIP_IEEE: return unary(recip());
		case OP2_RECIP_CLAMPED:
		case OP2_RECIP_FF: {
			uint32_t r = recip();
			uint32_t big = cmp(S::OpFOrdGreaterThan, dext(S::GLSL_FAbs, r), cd(FLT_MAX));
			return unary(dsel(big, dsel(cmp(S::OpFOrdGreaterThan, r, cd(0)), cd(FLT_MAX), cd(-FLT_MAX)), r));
		}
		case OP2_RECIPSQRT_IEEE: return unary(recip_sqrt());
		case OP2_RECIPSQRT_CLAMPED:
		case OP2_RECIPSQRT_FF: {
			uint32_t r = recip_sqrt();
			return unary(dsel(cmp(S::OpFOrdGreaterThan, r, cd(FLT_MAX)), cd(FLT_MAX), r));
		}
		case OP2_SQRT_IEEE: return unary(sqrt_double(fa));
		case OP2_FLT_TO_INT: return flt_to_int();
		// (float)int: exact in double, rounded once
		case OP2_INT_TO_FLT: return as_uint(to_float(m->op(S::OpConvertSToF, t_double, {ia})));
		case OP2_UINT_TO_FLT: return as_uint(to_float(m->op(S::OpConvertUToF, t_double, {a})));
		// sin_cos: the angle in revolutions, cut to 24 fractional bits, the
		// result cut to 25 fractional bits, both towards zero
		case OP2_SIN:
		case OP2_COS: {
			uint32_t angle = dmul(dext(S::GLSL_Trunc, dmul(fa, cd(16777216.0))), cd(1.0 / 16777216.0));
			uint32_t value = sin_cos_double(angle, inst.opcode == OP2_COS);
			value = dmul(dext(S::GLSL_Trunc, dmul(value, cd(33554432.0))), cd(1.0 / 33554432.0));
			uint32_t result = select(cmp(S::OpFOrdEqual, value, cd(0)), zero, alu_result(value));
			return select(is_nan_bits(a), a, result);
		}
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
		case OP2_FLT_TO_UINT: return flt_to_uint();
	}

	warn(0x08000000 | inst.opcode, StringUtils::format("ALU OP2 instruction 0x%X not implemented", inst.opcode).c_str());
	*write = false;
	return zero;
}

uint32_t GPUShaderTranslator::alu_op3(const AluInst &inst, const uint32_t *src) {
	auto cmp = [&](uint32_t opcode, uint32_t x, uint32_t y) { return m->op(opcode, t_bool, {x, y}); };
	uint32_t ia = m->op(S::OpBitcast, t_int, {src[0]});
	uint32_t xa = alu_input_float(src[0]), xb = alu_input_float(src[1]);
	// muladd of gpushader.cpp: NaN operands in operand order; for
	// MULADD_IEEE the NaN of 0 * inf comes before a NaN in c
	auto muladd = [&](double scale) {
		uint32_t value = alu_muladd(src[0], src[1], src[2], scale);
		value = select(is_nan_bits(src[2]), src[2], value);
		// 0 * inf; a NaN operand replaces the value below
		uint32_t magnitude_a = m->op(S::OpBitwiseAnd, t_uint, {src[0], c(0x7FFFFFFF)});
		uint32_t magnitude_b = m->op(S::OpBitwiseAnd, t_uint, {src[1], c(0x7FFFFFFF)});
		uint32_t product_nan = lor(land(cmp(S::OpFOrdEqual, xa, cf(0)), ieq(magnitude_b, c(0x7F800000))),
			land(cmp(S::OpFOrdEqual, xb, cf(0)), ieq(magnitude_a, c(0x7F800000))));
		value = select(product_nan, c(GENERATED_NAN), value);
		value = select(is_nan_bits(src[1]), src[1], value);
		value = select(is_nan_bits(src[0]), src[0], value);
		if (inst.opcode != OP3_MULADD_IEEE) {
			uint32_t zero_product = lor(cmp(S::OpFOrdEqual, xa, cf(0)), cmp(S::OpFOrdEqual, xb, cf(0)));
			uint32_t dx9 = select(is_nan_bits(src[2]), src[2],
				scale == 1 ? alu_result_float(alu_input_float(src[2])) : alu_result(dmul(alu_input(src[2]), cd(scale))));
			value = select(zero_product, dx9, value);
		}
		return value;
	};
	switch (inst.opcode) {
		case OP3_MULADD: return muladd(1);
		case OP3_MULADD_M2: return muladd(2);
		case OP3_MULADD_M4: return muladd(4);
		case OP3_MULADD_D2: return muladd(0.5);
		case OP3_MULADD_IEEE: return muladd(1);
		case OP3_CNDE: return select(cmp(S::OpFOrdEqual, xa, cf(0)), src[1], src[2]);
		case OP3_CNDGT: return select(cmp(S::OpFOrdGreaterThan, xa, cf(0)), src[1], src[2]);
		case OP3_CNDGE: return select(cmp(S::OpFOrdGreaterThanEqual, xa, cf(0)), src[1], src[2]);
		case OP3_CNDE_INT: return select(ieq(src[0], c(0)), src[1], src[2]);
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
		emit_vtx_inst(flow, lo & 0xFFFFFFFF, lo >> 32, hi & 0xFFFFFFFF);
	}
}

// Like GPUShader::exec_vtx_fetch
void GPUShaderTranslator::emit_vtx_inst(Flow &flow, uint32_t word0, uint32_t word1, uint32_t word2) {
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
		if (!found) return;
	}
	else if (inst != 0) {
		warn(0x0A000000 | inst, StringUtils::format("VTX instruction %i not implemented", inst).c_str());
		return;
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
		return;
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
		return;
	}

	uint32_t index = load(t_uint, gpr_pointer(c(src_gpr), src_sel));
	uint32_t data[4];
	emit_vertex_fetch(slot, index, offset, format, num_format, format_signed, endian, data);
	if (!data[0]) {
		warn(0x0F000000 | format, StringUtils::format("vertex format 0x%X not implemented", format).c_str());
		return;
	}

	// SEL_1 is the integer 1 for integer data
	uint32_t one = num_format == GPUTextureUnit::NUM_INT ? 1 : FLOAT_ONE;
	uint32_t sel[4] = {(word1 >> 9) & 7, (word1 >> 12) & 7, (word1 >> 15) & 7, (word1 >> 18) & 7};
	for (int k = 0; k < 4; k++) {
		uint32_t value;
		if (sel[k] < 4) value = data[sel[k]];
		else if (sel[k] == 4) value = c(0);
		else if (sel[k] == 5) value = c(one);
		else continue;
		store(gpr_pointer(c(dst), k), value);
	}
	clear_interpolated(c(dst), 0);
}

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

// Texture instructions that take the derivatives of the quad, like
// GPUShader::uses_derivatives
static bool needs_derivatives(uint32_t inst) {
	return inst == 0x10 || inst == 0x12 || inst == 0x18 || inst == 0x1A || (inst >= 6 && inst <= 8);
}

bool GPUShaderTranslator::uses_derivatives(uint32_t program) {
	for (uint32_t pc = 0; pc < 4096; pc++) {
		uint64_t inst = read64(program + pc * 8);
		uint32_t word0 = inst & 0xFFFFFFFF;
		uint32_t word1 = inst >> 32;
		if (word1 & (1 << 29)) continue; // CF_ALU
		if (((word1 >> 23) & 0x7F) == CF_TEX) {
			uint32_t count = (((word1 >> 10) & 7) | (((word1 >> 19) & 1) << 3)) + 1;
			for (uint32_t i = 0; i < count; i++) {
				if (needs_derivatives(read64(program + word0 * 8 + i * 16) & 0x1F)) return true;
			}
		}
		if (word1 & (1 << 21)) return false; // END_OF_PROGRAM
	}
	return false;
}

// Texture clause: 16 bytes per instruction, like GPUShader::exec_tex_clause
// Fields of SQ_TEX_RESOURCE_WORD0-6 that the code of a texture fetch depends
// on (GPUTextureUnit::parse_resource). The rest describes where the texels are
// in memory, or is a size: read_texels and the draw data (TextureData) have it.
static const uint32_t TEX_RESOURCE_MASKS[7] = {
	0x00000007, // DIM
	0xFC000000, // DATA_FORMAT
	0, 0, // addresses
	0xFFFF0BFF, // FORMAT_COMP, NUM_FORMAT_ALL, FORCE_DEGAMMA, DST_SEL, BASE_LEVEL
	0x0000000F, // LAST_LEVEL
	0xC0000000 // TYPE
};

// Fields of SQ_TEX_SAMPLER_WORD0-1: clamp, filters and depth compare
// function; LOD range and bias. The border color is in the draw data.
static const uint32_t TEX_SAMPLER_MASKS[2] = {0x1C07FFFF, 0xFFFFFFFF};

void GPUShaderTranslator::emit_tex_clause(Flow &flow, uint32_t addr, uint32_t count) {
	for (uint32_t i = 0; i < count; i++) {
		uint32_t base = flow.program + addr * 8 + i * 16;
		uint64_t lo = read64(base);
		uint64_t hi = read64(base + 8);
		uint32_t word0 = lo & 0xFFFFFFFF;
		uint32_t word1 = lo >> 32;
		uint32_t word2 = hi & 0xFFFFFFFF;

		uint32_t inst = word0 & 0x1F;
		if (inst == TEX_VTX_FETCH) {
			emit_vtx_inst(flow, word0, word1, word2);
			continue;
		}
		uint32_t resource = (word0 >> 8) & 0xFF;
		uint32_t sampler = (word2 >> 15) & 0x1F;
		if (flow.type != TYPE_PIXEL) {
			resource += 160;
			sampler += 18;
		}

		TexFetch fetch;
		fetch.inst = inst;
		uint32_t src_gpr = (word0 >> 16) & 0x7F;
		uint32_t src_sel[4] = {(word2 >> 20) & 7, (word2 >> 23) & 7, (word2 >> 26) & 7, (word2 >> 29) & 7};
		uint32_t src = load(t_uvec4, gpr_pointer(c(src_gpr), -1));
		for (int k = 0; k < 4; k++) {
			uint32_t s = src_sel[k];
			fetch.coord_bits[k] = s < 4 ? m->op(S::OpCompositeExtract, t_uint, {src, s}) : c(s == 5 ? FLOAT_ONE : 0);
			fetch.coord[k] = as_float(fetch.coord_bits[k]);
			fetch.normalized[k] = (word1 >> (28 + k)) & 1; // COORD_TYPE: 1 = normalized
		}
		// coord_bits of SEL_1 is 0 in the interpreter
		for (int k = 0; k < 4; k++) {
			if (src_sel[k] == 5) fetch.coord_bits[k] = c(0);
		}
		fetch.offset[0] = ((int32_t)(word2 << 27)) >> 28;
		fetch.offset[1] = ((int32_t)(word2 << 22)) >> 28;
		fetch.offset[2] = ((int32_t)(word2 << 17)) >> 28;
		uint32_t interpolated_word = load(t_uint, m->op(S::OpAccessChain, p_uint_private, {v_interpolated, c(src_gpr / 32)}));
		fetch.interpolated = flow.type == TYPE_PIXEL ? bit(interpolated_word, c(src_gpr % 32)) : m->const_bool(false);

		if (inst == TEX_SET_GRADIENTS_H || inst == TEX_SET_GRADIENTS_V) {
			// The interpreter stores the floats (SEL_1: 1.0)
			uint32_t values[4];
			for (int k = 0; k < 4; k++) values[k] = src_sel[k] == 5 ? c(FLOAT_ONE) : fetch.coord_bits[k];
			uint32_t bits = m->op(S::OpCompositeConstruct, t_uvec4, {values[0], values[1], values[2], values[3]});
			store(m->op(S::OpAccessChain, p_uvec4_private, {v_gradients, c(inst - TEX_SET_GRADIENTS_H)}), bits);
			continue;
		}
		// Derivatives in the quad like GPUShader::exec_tex_clause: x pixel 1 -
		// pixel 0, y pixel 2 - pixel 0 (quad index of the subgroup quad
		// operations: 0 = x, y, 1 = x + 1, 2 = y + 1, 3 = both)
		fetch.quad = quad_derivatives && flow.type == TYPE_PIXEL && needs_derivatives(inst);
		for (int k = 0; k < 4; k++) {
			fetch.derivatives[0][k] = fetch.derivatives[1][k] = cf(0);
			if (!fetch.quad) continue;
			uint32_t q[3];
			for (uint32_t n = 0; n < 3; n++) {
				q[n] = m->op(OP_GROUP_NON_UNIFORM_QUAD_BROADCAST, t_float, {c(SCOPE_SUBGROUP), fetch.coord[k], c(n)});
			}
			fetch.derivatives[0][k] = fsub(q[1], q[0]);
			fetch.derivatives[1][k] = fsub(q[2], q[0]);
		}
		if (inst == TEX_GET_GRADIENTS_H || inst == TEX_GET_GRADIENTS_V) {
			uint32_t dst = word1 & 0x7F;
			uint32_t sel[4] = {(word1 >> 9) & 7, (word1 >> 12) & 7, (word1 >> 15) & 7, (word1 >> 18) & 7};
			for (int k = 0; k < 4; k++) {
				uint32_t value;
				if (sel[k] < 4) value = as_uint(fetch.derivatives[inst - TEX_GET_GRADIENTS_H][sel[k]]);
				else if (sel[k] == 4) value = c(0);
				else if (sel[k] == 5) value = c(FLOAT_ONE);
				else continue;
				store(gpr_pointer(c(dst), k), value);
			}
			clear_interpolated(c(dst), 0);
			continue;
		}
		if (inst != TEX_LD && inst != TEX_GET_RESINFO && inst != TEX_FETCH4 && inst != TEX_GET_LOD &&
			(inst < TEX_SAMPLE || inst > TEX_SAMPLE_C_G_LZ))
		{
			warn(0x0B000000 | inst, StringUtils::format("TEX instruction %i not implemented", inst).c_str());
			continue;
		}
		for (int g = 0; g < 2; g++) {
			uint32_t bits = load(t_uvec4, m->op(S::OpAccessChain, p_uvec4_private, {v_gradients, c(g)}));
			for (int k = 0; k < 4; k++) fetch.gradients[g][k] = as_float(m->op(S::OpCompositeExtract, t_uint, {bits, (uint32_t)k}));
		}

		// Only the fields that the code depends on, so that textures of
		// another size or layout use the same translation
		uint32_t res_words[7];
		const uint32_t res = SQ_TEX_RESOURCE_WORD0_0 + resource * 0x1C;
		for (int k = 0; k < 7; k++) res_words[k] = TEX_RESOURCE_MASKS[k] ? reg(res + k * 4, TEX_RESOURCE_MASKS[k]) : 0;
		uint32_t result[4] = {c(0), c(0), c(0), c(0)};
		if ((res_words[6] >> 30) != RESOURCE_TEXTURE) {
			warn(0x10000000 | resource, StringUtils::format("texture fetch from resource %i, which is not a texture", resource).c_str());
		}
		else if (!GPUTextureUnit::parse_resource(res_words, &fetch.texture)) {
			warn(0x16000000 | fetch.texture.element.format, StringUtils::format(
				"texture format 0x%X not implemented", fetch.texture.element.format).c_str());
		}
		else {
			fetch.slot = texture_slot(resource, sampler);
			if (fetch.slot == MAX_TEXTURES) warn(0x11000000, "too many textures");
			else {
				for (int k = 0; k < 2; k++) {
					fetch.sampler[k] = reg(SQ_TEX_SAMPLER_WORD0_0 + sampler * 12 + k * 4, TEX_SAMPLER_MASKS[k]);
				}
				emit_texture_fetch(fetch, result);
			}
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
		clear_interpolated(c(dst), 0);
	}
}


void GPUShaderTranslator::translate(const uint32_t *regs, const Config &config, Program *program) {
	this->regs = regs;
	this->config = &config;
	this->program = program;
	code_words.clear();
	program->kcache.clear();
	program->buffers.clear();
	program->textures.clear();
	program->regs.clear();
	program->code.clear();

	translate_pixel_shader(&program->ps);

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
