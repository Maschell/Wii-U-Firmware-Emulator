#pragma once

#include "hardware/gputexture.h"

#include <mutex>
#include <vector>

#include <cstdint>


class PhysicalMemory;


// One 128 bit shader register (x, y, z, w), raw bits
struct GPUVector {
	uint32_t v[4];
};


// Interpreter for the R7xx shader instruction set (control flow, ALU, vertex
// fetch and texture clauses), one vertex or pixel at a time.
//
// The instruction encodings and opcodes follow the public AMD "R700-Family
// Instruction Set Architecture" document [R]. Shader code is read from memory
// as little endian 64 bit words, like every GPU access without a swap mode:
// a .gsh file stores the CF word CALL_FS as bytes 00 00 80 09 = 0x09800000
// (CF_INST 19, wiiu-examples gx2_triangle). Instructions that are not
// implemented log a warning once and do nothing.
class GPUShader {
public:
	enum Type {
		TYPE_VERTEX,
		TYPE_PIXEL,
		TYPE_FETCH
	};

	// A dword of a MEM_STREAM export (stream out): buffer 0-3 and the dword
	// offset in the vertex of that buffer
	struct StreamWrite {
		uint32_t buffer;
		uint32_t dword;
		uint32_t value;
	};

	// The output of one invocation
	struct Exports {
		GPUVector pos[4];
		GPUVector param[32];
		GPUVector pixel[8];
		uint32_t depth; // PIXEL 61, x
		bool depth_written;
		uint32_t pos_mask;
		uint32_t param_mask;
		uint32_t pixel_mask;
		bool killed;
		std::vector<StreamWrite> *stream; // MEM_STREAM exports; nullptr: ignored
	};

	// Register file and memory of the current draw
	struct Context {
		const uint32_t *regs; // GPU register file, indexed by byte offset / 4
		uint32_t fetch_program; // SQ_PGM_START_FS << 8
	};

	enum CFInst {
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
		CF_PUSH_ELSE = 12,
		CF_ELSE = 13,
		CF_POP = 14,
		CF_POP_JUMP = 15,
		CF_POP_PUSH = 16,
		CF_POP_PUSH_ELSE = 17,
		CF_CALL = 18,
		CF_CALL_FS = 19,
		CF_RETURN = 20,
		CF_EMIT_VERTEX = 21,
		CF_EMIT_CUT_VERTEX = 22,
		CF_CUT_VERTEX = 23,
		CF_KILL = 24,

		CF_MEM_STREAM0 = 32, // to 35: stream out buffer 0-3
		CF_MEM_STREAM3 = 35,

		CF_EXPORT = 39,
		CF_EXPORT_DONE = 40
	};

	enum CFAluInst {
		CF_ALU = 8,
		CF_ALU_PUSH_BEFORE = 9,
		CF_ALU_POP_AFTER = 10,
		CF_ALU_POP2_AFTER = 11,
		CF_ALU_CONTINUE = 13,
		CF_ALU_BREAK = 14,
		CF_ALU_ELSE_AFTER = 15
	};

	// TEX_INST of a texture clause (the others: GPUTextureUnit::fetch_texture)
	enum TexInst {
		TEX_VTX_FETCH = 0,
		TEX_GET_LOD = 6,
		TEX_GET_GRADIENTS_H = 7,
		TEX_GET_GRADIENTS_V = 8,
		TEX_SET_GRADIENTS_H = 11,
		TEX_SET_GRADIENTS_V = 12
	};

	enum Op2 {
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
		OP2_RECIP_INT = 0x77,
		OP2_RECIP_UINT = 0x78,
		OP2_FLT_TO_UINT = 0x79
	};

	enum Op3 {
		OP3_MUL_LIT = 0x0C,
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

	struct AluInst {
		uint32_t word0;
		uint32_t word1;
		bool op3;
		uint32_t opcode;
		int slot; // 0-3 = x-w, 4 = t
	};

	GPUShader(PhysicalMemory *physmem, GPUTextureUnit *textures);

	void reset();

	// Runs the program at the given address. gpr holds the input registers
	// and is changed by the program. interpolated: the first registers that
	// hold interpolated pixel shader inputs (see TextureFetch::interpolated).
	void run(const Context &context, Type type, uint32_t program, GPUVector *gpr, Exports *exports,
		uint32_t interpolated = 0);

	// Runs the pixel shader for the four pixels of a 2x2 quad (0 = x, y,
	// 1 = x + 1, 2 = y + 1, 3 = both), which execute their texture clauses
	// together: the texture unit takes the derivatives of the coordinates
	// from the quad (LOD of SAMPLE, GET_GRADIENTS).
	void run_quad(const Context &context, uint32_t program, GPUVector *const *gpr, Exports *const *exports,
		uint32_t interpolated);

	// True if the pixel shader at the given address uses derivatives, so it
	// must run per quad
	bool uses_derivatives(uint32_t program);

	// Parts of the interpreter that GPUVertexShader shares

	// OMOD and CLAMP apply to the result
	static bool is_float_result(const AluInst &inst);
	static uint32_t modify_result(const AluInst &inst, uint32_t value);
	static bool is_trans_only(const AluInst &inst);
	static void decode_fetch(uint32_t word0, uint32_t word1, uint32_t word2, Type type, GPUTextureUnit::VertexFetch *fetch);

private:
	friend class GPUVertexShader; // alu_op2, alu_op3

	// Fixed size stack, no allocation per invocation. The hardware stack is
	// limited as well; overflows are dropped.
	template <class T, int N>
	struct Stack {
		T items[N];
		int count = 0;

		bool empty() const { return count == 0; }
		size_t size() const { return count; }
		T &back() { return items[count - 1]; }
		T &operator[](size_t i) { return items[i]; }
		void push_back(const T &value) { if (count < N) items[count++] = value; }
		void pop_back() { if (count) count--; }
		void clear() { count = 0; }
	};

	typedef Stack<AluInst, 5> AluGroup;

	// One level of LOOP_START* / LOOP_END
	struct Loop {
		uint32_t start; // first instruction of the body
		size_t stack; // depth of the branch stack at the loop start
		uint32_t count; // iterations left (loop constant), not used by DX10 loops
		bool dx10;
		bool set_index; // LOOP_START: aL = init, aL += increment per iteration
		int32_t increment;
		int32_t saved_index;
	};

	struct State {
		const Context *context;
		Type type;
		uint32_t program;
		GPUVector *gpr;
		Exports *exports;

		bool active;
		bool predicate;
		Stack<bool, 32> stack;
		Stack<uint32_t, 32> calls;
		Stack<Loop, 8> loops;
		int32_t ar[4]; // address register
		int32_t loop_index;
		GPUVector pv;
		uint32_t ps;
		uint64_t interpolated[2]; // GPRs that still hold an interpolated input
		float gradients[2][4]; // SET_GRADIENTS_H, SET_GRADIENTS_V
	};

	void init_state(State &state, const Context &context, Type type, uint32_t program, GPUVector *gpr,
		Exports *exports, uint32_t interpolated);
	bool tex_clause_at(State &state, uint32_t pc, uint32_t *addr, uint32_t *count, bool *end);

	uint64_t read64(uint32_t addr);

	bool exec_cf(State &state, uint32_t &pc);
	void exec_alu_clause(State &state, uint32_t addr, uint32_t count, uint32_t word0, uint32_t word1);
	void exec_alu_group(State &state, AluGroup &group, const uint32_t *literals, const uint32_t *kcache);
	void exec_vtx_clause(State &state, uint32_t addr, uint32_t count);
	void exec_vtx_fetch(State &state, uint32_t word0, uint32_t word1, uint32_t word2);
	void exec_tex_clause(State *const *lanes, uint32_t count_lanes, const int *lane_index, uint32_t addr, uint32_t count);
	void exec_export(State &state, uint32_t word0, uint32_t word1);
	void exec_mem_stream(State &state, uint32_t buffer, uint32_t word0, uint32_t word1);

	uint32_t read_src(State &state, uint32_t sel, uint32_t chan, bool rel, bool neg, bool abs,
		const uint32_t *literals, const uint32_t *kcache, uint32_t index_mode);
	uint32_t alu_op2(State &state, const AluInst &inst, const uint32_t *src, const uint32_t (*vec)[2], bool *write);
	uint32_t alu_op3(const AluInst &inst, const uint32_t *src);

	void warn_once(uint32_t key, const char *message);

	PhysicalMemory *physmem;
	GPUTextureUnit *textures;

	std::mutex warn_mutex; // draws are shaded by several threads
	std::vector<uint32_t> warned;
};
