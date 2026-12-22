#pragma once

#include "hardware/gpushader.h"
#include "hardware/gputexture.h"

#include <map>
#include <memory>
#include <unordered_map>
#include <vector>

#include <cstdint>


class PhysicalMemory;


// Fast path for vertex shaders: runs the program for several vertices at once
// from a list of decoded operations, with the results of GPUShader bit by bit
// (GPU_VERTEX_CHECK in config.h compares both).
//
// A program without branches, predicates and relative writes is decoded once
// (Program); prepare() resolves the constants and vertex buffers of a draw.
// The frequent float operations are computed with SSE for operands and results
// in the normal range, everything else (NaN, infinity, results at the edge of
// the denormals, all other operations) by the functions of the interpreter.
// Programs or resources that are not supported stay with the interpreter:
// prepare() returns false.
class GPUVertexShader {
public:
	static const uint32_t LANES = 8; // vertices per run

	// One channel of a register or constant for every vertex
	struct alignas(16) Lanes {
		uint32_t v[LANES];
	};

	// Registers of one thread
	struct Worker {
		std::vector<Lanes> file;
	};

	// The output of one vertex; only the exports in the mask are written
	struct Output {
		GPUVector pos; // export 60
		GPUVector *param; // 32
		uint32_t param_mask;
	};

	GPUVertexShader(PhysicalMemory *physmem, GPUShader *shader);

	void reset();

	// Looks at the shader and the resources of a draw. False: use GPUShader.
	bool prepare(const uint32_t *regs);

	// Runs the program for count (1 to LANES) vertices; inputs is R0 of each.
	// Several threads can run it at the same time, with a worker each.
	void run(Worker &worker, const GPUVector *inputs, uint32_t count, Output *outputs) const;

private:
	// Slots of Worker::file: the registers (register * 4 + channel), the values
	// that PV and PS refer to, the address register. Source indices behind
	// them are constants.
	static const uint32_t SLOT_VALUES = 128 * 4;
	static const uint32_t VALUE_COUNT = 16;
	static const uint32_t SLOT_AR = SLOT_VALUES + VALUE_COUNT;
	static const uint32_t SLOT_COUNT = SLOT_AR + 4;

	enum SourceType {
		SOURCE_SLOT,
		SOURCE_GPR_REL,
		SOURCE_KCACHE_REL,
		SOURCE_CFILE_REL
	};

	struct Source {
		SourceType type;
		uint32_t index;
		uint32_t chan; // relative sources
		uint32_t ar; // relative sources: address register channel
		uint32_t table; // SOURCE_KCACHE_REL
		uint32_t and_mask, xor_mask; // ABS, NEG
	};

	struct Op {
		GPUShader::AluInst inst;
		Source src[3];
		int vec[4][2]; // reductions: sources of the vector slots, index in Program::sources or -1
		uint32_t value; // slot of the result
		int copy_of; // DOT4: an earlier operation of the group with the same result, or -1
		bool is_float;
		int write; // register slot or -1
	};

	struct Constant {
		int bank; // kcache; -1: a value, -2: register file
		uint32_t value; // value, offset in the buffer or register offset
	};

	// Constant cache windows of a clause
	struct KcacheTable {
		uint32_t bank[2], mode[2], addr[2];
	};

	struct Clause {
		KcacheTable windows;
		int table; // index in Program::tables, -1: no relative source so far
	};

	struct Fetch {
		uint32_t word0, word1, word2;
	};

	struct Export {
		bool position;
		uint32_t index;
		uint32_t gpr;
		uint32_t sel[4];
	};

	enum StepType {
		STEP_ALU_GROUP,
		STEP_FETCH,
		STEP_EXPORT
	};

	struct Step {
		StepType type;
		uint32_t first, count; // in ops, fetches or exports
	};

	struct Program {
		bool supported;
		std::vector<Step> steps;
		std::vector<Op> ops;
		std::vector<Source> sources;
		std::vector<Fetch> fetches;
		std::vector<Export> exports;
		std::vector<Constant> constants;
		std::vector<KcacheTable> tables;
		std::vector<uint32_t> cleared; // register slots that may be read before they are written
		bool clear_all; // relative reads
		std::vector<std::pair<uint32_t, std::vector<uint8_t>>> code; // address, bytes
	};

	// The values of all components of an element format by their code
	struct FormatTable {
		uint32_t bits[4], position[4], base[4];
		std::vector<uint32_t> values;
	};

	enum FetchKind {
		FETCH_WORDS, // 32 bit components
		FETCH_TABLE,
		FETCH_DECODE
	};

	// A vertex fetch with the resource of the draw
	struct DrawFetch {
		FetchKind kind;
		GPUTextureUnit::VertexElement element;
		const FormatTable *table;
		uint32_t defaults[4]; // of the components that are not in the format
		uint32_t source; // slot of the index
		uint32_t index_offset;
		uint32_t offset;
		int dst; // register, -1: no input with the semantic
		uint32_t sel[4];
		uint32_t one;
	};

	const Program *find(uint32_t vs, uint32_t fs);
	bool matches(const Program &program);
	uint64_t read64(Program &program, uint32_t addr);
	void compile(Program &program, uint32_t vs, uint32_t fs);
	bool compile_cf(Program &program, uint32_t start, uint32_t fs, bool fetch_shader);
	bool compile_alu(Program &program, uint32_t start, uint32_t word0, uint32_t word1);
	bool compile_source(Program &program, Clause &clause, Source *source, uint32_t sel, uint32_t chan, bool rel,
		bool neg, bool abs, uint32_t index_mode, const uint32_t *literals);
	static bool supported_op(const GPUShader::AluInst &inst);
	static uint32_t constant(Program &program, int bank, uint32_t value);

	bool prepare_fetch(const Fetch &fetch, DrawFetch *out);
	const FormatTable *format_table(const GPUTextureUnit::Element &element);

	const uint32_t *load(const Worker &worker, const Source &source, Lanes *buffer) const;
	void run_group(Worker &worker, const Op *ops, uint32_t count) const;
	void run_scalar(Worker &worker, const Op &op, const uint32_t *const *src, const uint32_t *const (*vec)[2],
		uint32_t lane, uint32_t *value) const;
	void run_fetch(Worker &worker, const DrawFetch &fetch) const;

	PhysicalMemory *physmem;
	GPUShader *shader;
	bool host_support; // AVX2 and FMA

	std::unordered_map<uint64_t, std::unique_ptr<Program>> programs; // by VS and FS address
	std::map<uint32_t, std::unique_ptr<FormatTable>> format_tables; // by format, number format, signs

	// Compilation
	uint32_t value_of[5]; // slot of PV.x-w and PS
	std::vector<bool> written; // register slots

	// The current draw
	const uint32_t *regs;
	const Program *program;
	std::vector<Lanes> constants;
	std::vector<uint32_t> kcache; // 64 constants for each of Program::tables
	std::vector<DrawFetch> fetches;
};
