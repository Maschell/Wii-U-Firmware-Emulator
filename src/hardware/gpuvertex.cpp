#include "hardware/gpuvertex.h"
#include "hardware/gpuregs.h"

#include "physicalmemory.h"

#include <algorithm>

#include <cstring>

#if defined(__x86_64__) && defined(__GNUC__)
#include <immintrin.h>
#define VERTEX_SIMD 1
// Vectors of 128 bits only: GCC for Windows does not align the stack for more
#define TARGET __attribute__((target("avx2,fma")))
#else
#define VERTEX_SIMD 0
#endif


static const uint32_t LANES = GPUVertexShader::LANES;
static const uint32_t FLOAT_ONE = 0x3F800000;
static const uint32_t SRC_LITERAL = 253;
static const uint32_t MAX_CF = 0x1000; // instructions of a program
static const uint32_t TABLE_BITS = 11; // widest component of a FormatTable
static const size_t MAX_PROGRAMS = 4096;


static uint32_t swap32(uint32_t value) {
	return (value >> 24) | ((value >> 8) & 0xFF00) | ((value << 8) & 0xFF0000) | (value << 24);
}


GPUVertexShader::GPUVertexShader(PhysicalMemory *physmem, GPUShader *shader) {
	this->physmem = physmem;
	this->shader = shader;
	regs = nullptr;
	program = nullptr;
#if VERTEX_SIMD
	host_support = __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
#else
	host_support = false;
#endif
}

void GPUVertexShader::reset() {
	programs.clear();
	program = nullptr;
}


// Compilation

uint64_t GPUVertexShader::read64(Program &p, uint32_t addr) {
	uint8_t bytes[8];
	physmem->read(addr, bytes, 8);
	if (!p.code.empty() && p.code.back().first + p.code.back().second.size() == addr) {
		std::vector<uint8_t> &range = p.code.back().second;
		range.insert(range.end(), bytes, bytes + 8);
	}
	else {
		p.code.emplace_back(addr, std::vector<uint8_t>(bytes, bytes + 8));
	}
	uint64_t value = 0;
	for (int i = 7; i >= 0; i--) value = (value << 8) | bytes[i];
	return value;
}

bool GPUVertexShader::matches(const Program &p) {
	for (auto &range : p.code) {
		if (memcmp(physmem->hostPointer(range.first), range.second.data(), range.second.size()) != 0) return false;
	}
	return true;
}

const GPUVertexShader::Program *GPUVertexShader::find(uint32_t vs, uint32_t fs) {
	uint64_t key = ((uint64_t)vs << 32) | fs;
	auto it = programs.find(key);
	if (it != programs.end() && matches(*it->second)) return it->second.get();
	if (programs.size() >= MAX_PROGRAMS) programs.clear();
	std::unique_ptr<Program> &entry = programs[key];
	entry.reset(new Program());
	compile(*entry, vs, fs);
	return entry.get();
}

void GPUVertexShader::compile(Program &p, uint32_t vs, uint32_t fs) {
	p.clear_all = false;
	written.assign(SLOT_VALUES, false);
	for (int c = 0; c < 4; c++) written[c] = true; // R0
	uint32_t zero = SLOT_COUNT + constant(p, -1, 0);
	for (uint32_t &value : value_of) value = zero;
	p.supported = compile_cf(p, vs, fs, false);

	// The interpreter warns about a program without position
	bool position = false;
	for (const Export &e : p.exports) position |= e.position;
	if (!position) p.supported = false;
}

// Only what runs the same way for every vertex: ALU, fetch and export
// instructions one after the other
bool GPUVertexShader::compile_cf(Program &p, uint32_t start, uint32_t fs, bool fetch_shader) {
	for (uint32_t pc = 0; pc < MAX_CF; pc++) {
		uint32_t addr = start + pc * 8;
		if (isHardware(addr)) return false;
		uint64_t inst = read64(p, addr);
		uint32_t word0 = inst & 0xFFFFFFFF;
		uint32_t word1 = inst >> 32;

		if (word1 & (1 << 29)) { // CF_ALU
			if (fetch_shader || ((word1 >> 26) & 0xF) != GPUShader::CF_ALU) return false;
			if (!compile_alu(p, start, word0, word1)) return false;
			continue;
		}

		uint32_t opcode = (word1 >> 23) & 0x7F;
		if (opcode == GPUShader::CF_EXPORT || opcode == GPUShader::CF_EXPORT_DONE) {
			uint32_t type = (word0 >> 13) & 3;
			uint32_t burst = ((word1 >> 17) & 0xF) + 1;
			if (type != 1 && type != 2) return false; // position, parameter
			Step step = {STEP_EXPORT, (uint32_t)p.exports.size(), 0};
			for (uint32_t i = 0; i < burst; i++) {
				Export e;
				e.position = type == 1;
				e.index = (word0 & 0x1FFF) + i;
				e.gpr = (((word0 >> 15) & 0x7F) + i) & 0x7F;
				for (int c = 0; c < 4; c++) {
					e.sel[c] = (word1 >> (c * 3)) & 7;
					if (e.sel[c] < 4 && !written[e.gpr * 4 + e.sel[c]]) p.cleared.push_back(e.gpr * 4 + e.sel[c]);
				}
				// Of the position vectors only the first one is used (the
				// others: point size, clip distances)
				if (e.position ? e.index == 60 : e.index < 32) p.exports.push_back(e);
			}
			step.count = p.exports.size() - step.first;
			p.steps.push_back(step);
		}
		else if (opcode >= GPUShader::CF_MEM_STREAM0 && opcode <= GPUShader::CF_MEM_STREAM3) {
			// Stream out has its own pass (GPUStreamOut)
		}
		else if (opcode == GPUShader::CF_VTX || opcode == GPUShader::CF_VTX_TC) {
			uint32_t count = (((word1 >> 10) & 7) | (((word1 >> 19) & 1) << 3)) + 1;
			Step step = {STEP_FETCH, (uint32_t)p.fetches.size(), count};
			for (uint32_t i = 0; i < count; i++) {
				uint32_t fetch_addr = start + word0 * 8 + i * 16;
				uint64_t lo = read64(p, fetch_addr);
				uint64_t hi = read64(p, fetch_addr + 8);
				Fetch fetch = {(uint32_t)lo, (uint32_t)(lo >> 32), (uint32_t)hi};
				if ((fetch.word0 & 0x1F) > 1) return false; // FETCH, SEMANTIC
				uint32_t source = ((fetch.word0 >> 16) & 0x7F) * 4 + ((fetch.word0 >> 24) & 3);
				if (!written[source]) p.cleared.push_back(source);
				p.fetches.push_back(fetch);
			}
			// The registers are not marked as written: which ones are depends on
			// the semantics of the draw
			p.steps.push_back(step);
		}
		else if (opcode == GPUShader::CF_CALL_FS) {
			// A fetch shader does not call another one
			if (!fetch_shader && !compile_cf(p, fs, 0, true)) return false;
		}
		else if (opcode == GPUShader::CF_RETURN) return true;
		else if (opcode != GPUShader::CF_NOP) return false;
		if (word1 & (1 << 21)) return true; // END_OF_PROGRAM
	}
	return false;
}

uint32_t GPUVertexShader::constant(Program &p, int bank, uint32_t value) {
	for (size_t i = 0; i < p.constants.size(); i++) {
		if (p.constants[i].bank == bank && p.constants[i].value == value) return i;
	}
	p.constants.push_back(Constant{bank, value});
	return p.constants.size() - 1;
}

// Like GPUShader::read_src
bool GPUVertexShader::compile_source(Program &p, Clause &clause, Source *source, uint32_t sel, uint32_t chan, bool rel,
	bool neg, bool abs, uint32_t index_mode, const uint32_t *literals)
{
	source->type = SOURCE_SLOT;
	source->index = 0;
	source->chan = chan;
	source->ar = index_mode & 3;
	source->table = 0;
	source->and_mask = abs ? 0x7FFFFFFF : 0xFFFFFFFF;
	source->xor_mask = neg ? 0x80000000 : 0;
	if (index_mode >= 4) rel = false; // the loop index is 0 outside of loops

	auto value = [&](uint32_t bits) {
		source->index = SLOT_COUNT + constant(p, -1, bits);
		return true;
	};
	if (sel < 128) {
		if (rel) {
			source->type = SOURCE_GPR_REL;
			source->index = sel;
			p.clear_all = true;
			return true;
		}
		source->index = sel * 4 + chan;
		if (!written[source->index]) p.cleared.push_back(source->index);
		return true;
	}
	if (sel < 192) {
		const KcacheTable &w = clause.windows;
		if (rel) {
			if (clause.table < 0) {
				clause.table = p.tables.size();
				p.tables.push_back(w);
			}
			source->type = SOURCE_KCACHE_REL;
			source->index = sel - 128;
			source->table = clause.table;
			return true;
		}
		uint32_t window = (sel - 128) / 32, index = (sel - 128) % 32;
		if (!w.mode[window] || index >= (w.mode[window] == 2 ? 32u : 16u)) return false; // not locked
		uint32_t offset = ((w.addr[window] * 16 + index) * 4 + chan) * 4;
		source->index = SLOT_COUNT + constant(p, w.bank[window], offset);
		return true;
	}
	if (sel >= 256) { // the vertex shader uses constants 256 to 511
		if (rel) {
			source->type = SOURCE_CFILE_REL;
			source->index = sel;
			return true;
		}
		source->index = SLOT_COUNT + constant(p, -2, SQ_ALU_CONSTANT0_0 + sel * 16 + chan * 4);
		return true;
	}
	switch (sel) {
		case 248: return value(0);
		case 249: return value(FLOAT_ONE);
		case 250: return value(1);
		case 251: return value(0xFFFFFFFF);
		case 252: return value(0x3F000000);
		case SRC_LITERAL: return value(literals[chan]);
		case 254: source->index = value_of[chan]; return true;
		case 255: source->index = value_of[4]; return true;
	}
	return false;
}

// Operations that change neither the execution mask nor the predicate, and
// that the interpreter knows
bool GPUVertexShader::supported_op(const GPUShader::AluInst &inst) {
	typedef GPUShader S;
	uint32_t op = inst.opcode;
	if (inst.op3) {
		return (op >= S::OP3_MULADD && op <= S::OP3_MULADD_IEEE) || (op >= S::OP3_CNDE && op <= S::OP3_CNDGE) ||
			(op >= S::OP3_CNDE_INT && op <= S::OP3_CNDGE_INT);
	}
	return op <= S::OP2_MIN_DX10 || (op >= S::OP2_SETE && op <= S::OP2_MOVA_FLOOR) ||
		(op >= S::OP2_MOVA_INT && op <= S::OP2_NOP) || (op >= S::OP2_AND_INT && op <= S::OP2_SETGE_UINT) ||
		(op >= S::OP2_DOT4 && op <= S::OP2_MAX4) || (op >= S::OP2_MOVA_GPR_INT && op <= S::OP2_MULHI_UINT) ||
		op == S::OP2_FLT_TO_UINT;
}

// Like GPUShader::exec_alu_clause and exec_alu_group
bool GPUVertexShader::compile_alu(Program &p, uint32_t start, uint32_t word0, uint32_t word1) {
	typedef GPUShader S;
	Clause clause;
	clause.table = -1;
	KcacheTable &w = clause.windows;
	w.bank[0] = (word0 >> 22) & 0xF;
	w.bank[1] = (word0 >> 26) & 0xF;
	w.mode[0] = word0 >> 30;
	w.mode[1] = word1 & 3;
	w.addr[0] = (word1 >> 2) & 0xFF;
	w.addr[1] = (word1 >> 10) & 0xFF;
	if (w.mode[0] == 3 || w.mode[1] == 3) return false;

	uint32_t pos = word0 & 0x3FFFFF;
	uint32_t end = pos + ((word1 >> 18) & 0x7F) + 1;
	while (pos < end) {
		std::vector<S::AluInst> group;
		uint32_t literal_chans = 0;
		bool last = false;
		while (!last) {
			if (group.size() == 5) return false;
			uint64_t raw = read64(p, start + pos * 8);
			pos++;
			S::AluInst inst;
			inst.word0 = raw & 0xFFFFFFFF;
			inst.word1 = raw >> 32;
			inst.op3 = ((inst.word1 >> 15) & 7) != 0;
			inst.opcode = inst.op3 ? (inst.word1 >> 13) & 0x1F : (inst.word1 >> 7) & 0x7FF;
			inst.slot = 0;
			last = inst.word0 >> 31;
			if ((inst.word0 & 0x1FF) == SRC_LITERAL) literal_chans |= 1 << ((inst.word0 >> 10) & 3);
			if (((inst.word0 >> 13) & 0x1FF) == SRC_LITERAL) literal_chans |= 1 << ((inst.word0 >> 23) & 3);
			if (inst.op3 && (inst.word1 & 0x1FF) == SRC_LITERAL) literal_chans |= 1 << ((inst.word1 >> 10) & 3);
			group.push_back(inst);
		}

		bool used[5] = {false};
		bool mova = false, relative = false;
		for (S::AluInst &inst : group) {
			uint32_t chan = (inst.word1 >> 29) & 3;
			inst.slot = !S::is_trans_only(inst) && !used[chan] ? chan : 4;
			if (used[inst.slot] || !supported_op(inst)) return false;
			used[inst.slot] = true;
			mova |= !inst.op3 && (inst.opcode == S::OP2_MOVA || inst.opcode == S::OP2_MOVA_FLOOR ||
				inst.opcode == S::OP2_MOVA_INT || inst.opcode == S::OP2_MOVA_GPR_INT);
		}

		uint32_t literals[4] = {0};
		if (literal_chans) {
			uint64_t literal = read64(p, start + pos * 8);
			literals[0] = literal & 0xFFFFFFFF;
			literals[1] = literal >> 32;
			pos++;
			if (literal_chans & 0xC) {
				literal = read64(p, start + pos * 8);
				literals[2] = literal & 0xFFFFFFFF;
				literals[3] = literal >> 32;
				pos++;
			}
		}

		// The results go to value slots that PV and PS do not refer to
		bool busy[VALUE_COUNT] = {false};
		for (uint32_t slot : value_of) {
			if (slot >= SLOT_VALUES && slot < SLOT_VALUES + VALUE_COUNT) busy[slot - SLOT_VALUES] = true;
		}
		uint32_t free = 0;
		uint32_t values[5];
		std::copy(value_of, value_of + 5, values);

		Step step = {STEP_ALU_GROUP, (uint32_t)p.ops.size(), (uint32_t)group.size()};
		int vec[4][2] = {{-1, -1}, {-1, -1}, {-1, -1}, {-1, -1}};
		for (const S::AluInst &inst : group) {
			Op op;
			op.inst = inst;
			uint32_t mode = (inst.word0 >> 26) & 7;
			if (!compile_source(p, clause, &op.src[0], inst.word0 & 0x1FF, (inst.word0 >> 10) & 3,
				(inst.word0 >> 9) & 1, (inst.word0 >> 12) & 1, !inst.op3 && (inst.word1 & 1), mode, literals)) return false;
			if (!compile_source(p, clause, &op.src[1], (inst.word0 >> 13) & 0x1FF, (inst.word0 >> 23) & 3,
				(inst.word0 >> 22) & 1, (inst.word0 >> 25) & 1, !inst.op3 && (inst.word1 & 2), mode, literals)) return false;
			op.src[2] = op.src[0];
			if (inst.op3 && !compile_source(p, clause, &op.src[2], inst.word1 & 0x1FF, (inst.word1 >> 10) & 3,
				(inst.word1 >> 9) & 1, (inst.word1 >> 12) & 1, false, mode, literals)) return false;
			for (const Source &source : op.src) relative |= source.type != SOURCE_SLOT;
			if (inst.slot < 4) {
				for (int i = 0; i < 2; i++) {
					vec[inst.slot][i] = p.sources.size();
					p.sources.push_back(op.src[i]);
				}
			}

			op.is_float = S::is_float_result(inst);
			bool write = ((inst.word0 >> 29) & 3) != 3; // PRED_SEL: the predicate is false
			if (!inst.op3 && (!(inst.word1 & 0x10) || inst.opcode == S::OP2_NOP)) write = false;
			if (write && ((inst.word1 >> 28) & 1) && mode < 4) return false; // relative destination
			op.write = write ? (int)(((inst.word1 >> 21) & 0x7F) * 4 + ((inst.word1 >> 29) & 3)) : -1;

			while (busy[free]) free++;
			op.value = SLOT_VALUES + free++;
			values[inst.slot] = op.value;
			op.copy_of = -1;
			p.ops.push_back(op);
		}
		if (mova && relative) return false; // the order inside of the group counts

		Op *ops = &p.ops[step.first];
		for (size_t i = 0; i < group.size(); i++) {
			memcpy(ops[i].vec, vec, sizeof(vec));
			if (ops[i].write >= 0) written[ops[i].write] = true;
			const S::AluInst &inst = ops[i].inst;
			if (inst.op3 || (inst.opcode != S::OP2_DOT4 && inst.opcode != S::OP2_DOT4_IEEE)) continue;
			for (size_t k = 0; k < i && ops[i].copy_of < 0; k++) {
				const S::AluInst &other = ops[k].inst;
				// The same OMOD (6-5) and CLAMP (31)
				if (!other.op3 && other.opcode == inst.opcode && !((other.word1 ^ inst.word1) & 0x80000060)) ops[i].copy_of = k;
			}
		}
		std::copy(values, values + 5, value_of);
		p.steps.push_back(step);
	}
	return true;
}


// Draw state

bool GPUVertexShader::prepare(const uint32_t *regs) {
	if (!host_support) return false;
	this->regs = regs;
	program = find(regs[SQ_PGM_START_VS / 4] << 8, regs[SQ_PGM_START_FS / 4] << 8);
	if (!program->supported) return false;

	uint32_t buffers[16];
	for (int i = 0; i < 16; i++) buffers[i] = regs[SQ_ALU_CONST_CACHE_VS_0 / 4 + i] << 8;
	constants.resize(program->constants.size());
	for (size_t i = 0; i < constants.size(); i++) {
		const Constant &c = program->constants[i];
		uint32_t value = c.value;
		if (c.bank == -2) value = regs[c.value / 4];
		else if (c.bank >= 0) value = swap32(physmem->read<uint32_t>(buffers[c.bank] + c.value));
		std::fill(constants[i].v, constants[i].v + LANES, value);
	}
	kcache.assign(program->tables.size() * 64 * 4, 0);
	for (size_t t = 0; t < program->tables.size(); t++) {
		const KcacheTable &table = program->tables[t];
		for (int k = 0; k < 2; k++) {
			uint32_t count = table.mode[k] == 0 ? 0 : table.mode[k] == 2 ? 32 : 16;
			for (uint32_t i = 0; i < count * 4; i++) {
				uint32_t offset = (table.addr[k] * 16 * 4 + i) * 4;
				kcache[(t * 64 + k * 32) * 4 + i] = swap32(physmem->read<uint32_t>(buffers[table.bank[k]] + offset));
			}
		}
	}
	fetches.resize(program->fetches.size());
	for (size_t i = 0; i < fetches.size(); i++) {
		if (!prepare_fetch(program->fetches[i], &fetches[i])) return false;
	}
	return true;
}

// Like GPUShader::exec_vtx_fetch and GPUTextureUnit::fetch_vertex
bool GPUVertexShader::prepare_fetch(const Fetch &f, DrawFetch *out) {
	out->dst = f.word1 & 0x7F;
	if ((f.word0 & 0x1F) == 1) {
		out->dst = -1;
		for (uint32_t n = 0; n < 32 && out->dst < 0; n++) {
			if ((regs[SQ_VTX_SEMANTIC_0 / 4 + n] & 0xFF) == (f.word1 & 0xFF)) out->dst = n + 1;
		}
		if (out->dst < 0) return true;
	}

	GPUTextureUnit::VertexFetch fetch;
	GPUShader::decode_fetch(f.word0, f.word1, f.word2, GPUShader::TYPE_VERTEX, &fetch);
	uint32_t fetch_type = (f.word0 >> 5) & 3;
	out->index_offset = fetch_type == 0 ? regs[SQ_VTX_BASE_VTX_LOC / 4] :
		fetch_type == 1 ? regs[SQ_VTX_START_INST_LOC / 4] : 0;
	out->source = ((f.word0 >> 16) & 0x7F) * 4 + ((f.word0 >> 24) & 3);
	out->offset = fetch.offset;
	out->one = fetch.num_format == GPUTextureUnit::NUM_INT ? 1 : FLOAT_ONE;
	for (int c = 0; c < 4; c++) out->sel[c] = (f.word1 >> (9 + c * 3)) & 7;

	// Not a buffer or an unknown format: the interpreter warns
	GPUTextureUnit::VertexElement &e = out->element;
	if (!GPUTextureUnit::vertex_element(regs, fetch, &e)) return false;
	uint64_t end = (uint64_t)e.base + e.size + 8;
	if (end > 0xFFFFFFFF) return false;
	for (uint64_t addr = e.base & ~0xFFFFF; addr < end; addr += 0x100000) {
		if (isHardware((uint32_t)addr)) return false;
	}

	uint8_t zero[16] = {0};
	if (!GPUTextureUnit::decode_vertex(e, zero, out->defaults)) return false;
	out->table = nullptr;
	if (e.bits[0] == 32 && !(e.base & 3) && (e.endian == 0 || e.endian == 2)) out->kind = FETCH_WORDS;
	else if (*std::max_element(e.bits, e.bits + 4) <= TABLE_BITS) {
		out->kind = FETCH_TABLE;
		out->table = format_table(e.element);
	}
	else out->kind = FETCH_DECODE;
	return true;
}

const GPUVertexShader::FormatTable *GPUVertexShader::format_table(const GPUTextureUnit::Element &element) {
	uint32_t key = element.format | (element.num_format << 8);
	for (int c = 0; c < 4; c++) key |= (uint32_t)element.format_signed[c] << (16 + c);
	std::unique_ptr<FormatTable> &entry = format_tables[key];
	if (entry) return entry.get();

	entry.reset(new FormatTable());
	bool is_float;
	GPUTextureUnit::format_components(element.format, entry->bits, &is_float);
	uint32_t pos = 0;
	for (int c = 0; c < 4; c++) {
		entry->position[c] = pos;
		entry->base[c] = entry->values.size();
		for (uint32_t code = 0; entry->bits[c] && code < 1u << entry->bits[c]; code++) {
			uint64_t raw = (uint64_t)code << pos;
			uint8_t data[16] = {0};
			for (int b = 0; b < 8; b++) data[b] = raw >> (b * 8);
			uint32_t values[4];
			GPUTextureUnit::decode(element, data, values);
			entry->values.push_back(values[c]);
		}
		pos += entry->bits[c];
	}
	return entry.get();
}


// Execution

#if VERTEX_SIMD

TARGET static inline __m128i load4(const uint32_t *p) {
	return _mm_loadu_si128((const __m128i *)p);
}

TARGET static inline void store4(uint32_t *p, __m128 value) {
	_mm_storeu_ps((float *)p, value);
}

TARGET static inline __m128 floats(__m128i value) {
	return _mm_castsi128_ps(value);
}

TARGET static inline __m128 select4(__m128 mask, __m128 yes, __m128 no) {
	return _mm_blendv_ps(no, yes, mask);
}

// Like flush() of the interpreter: denormals become zero with their sign
TARGET static inline __m128 flush4(__m128i value) {
	__m128i small = _mm_cmpeq_epi32(_mm_and_si128(value, _mm_set1_epi32(0x7F800000)), _mm_setzero_si128());
	return floats(_mm_andnot_si128(_mm_and_si128(small, _mm_set1_epi32(0x7FFFFFFF)), value));
}

// NaN or infinity
TARGET static inline __m128 special4(__m128 value) {
	__m128i exponent = _mm_set1_epi32(0x7F800000);
	return floats(_mm_cmpeq_epi32(_mm_and_si128(_mm_castps_si128(value), exponent), exponent));
}

// Results of a float operation that the interpreter may round in another way,
// because it computes in double: up to the smallest normal number it decides
// on the exact value. A zero is right: either exact, or the sign of a much
// smaller result.
TARGET static inline __m128 critical4(__m128 value) {
	__m128i magnitude = _mm_and_si128(_mm_castps_si128(value), _mm_set1_epi32(0x7FFFFFFF));
	__m128i zero = _mm_cmpeq_epi32(magnitude, _mm_setzero_si128());
	__m128i small = _mm_cmpgt_epi32(_mm_set1_epi32(0x00800001), magnitude);
	return _mm_or_ps(floats(_mm_andnot_si128(zero, small)), special4(value));
}

TARGET static inline __m128d low2(__m128 value) {
	return _mm_cvtps_pd(value);
}

TARGET static inline __m128d high2(__m128 value) {
	return _mm_cvtps_pd(_mm_movehl_ps(value, value));
}

// Like result() of the interpreter; a NaN stays one
TARGET static inline __m128 result4(__m128d low, __m128d high) {
	const __m128d sign = _mm_set1_pd(-0.0), smallest = _mm_set1_pd(1.17549435082228750797e-38); // FLT_MIN
	__m128 value = _mm_movelh_ps(_mm_cvtpd_ps(low), _mm_cvtpd_ps(high));
	__m128 small = _mm_shuffle_ps(_mm_castpd_ps(_mm_cmplt_pd(_mm_andnot_pd(sign, low), smallest)),
		_mm_castpd_ps(_mm_cmplt_pd(_mm_andnot_pd(sign, high), smallest)), _MM_SHUFFLE(2, 0, 2, 0));
	return select4(small, _mm_and_ps(value, _mm_set1_ps(-0.0f)), value);
}

// Computes an operation for all lanes. Returns the lanes that the interpreter
// has to compute (a bit for each), all for an operation that is not here.
TARGET static uint32_t run_simd(const GPUShader::AluInst &inst, const uint32_t *const *src,
	const uint32_t *const (*vec)[2], uint32_t *value)
{
	typedef GPUShader S;
	const uint32_t all = (1 << LANES) - 1;
	const __m128 zero = _mm_setzero_ps(), one = _mm_set1_ps(1.0f);
	uint32_t todo = 0;
	for (uint32_t l = 0; l < LANES; l += 4) {
		__m128i ia = load4(src[0] + l), ib = load4(src[1] + l);
		__m128 a = flush4(ia), b = flush4(ib);
		__m128 r, slow = zero;
		if (inst.op3) {
			__m128i ic = load4(src[2] + l);
			__m128 yes = floats(ib), no = floats(ic);
			switch (inst.opcode) {
				case S::OP3_MULADD:
				case S::OP3_MULADD_IEEE: {
					// Rounded once, like add_once()
					__m128 c = flush4(ic);
					r = _mm_fmadd_ps(a, b, c);
					if (inst.opcode == S::OP3_MULADD) {
						r = select4(_mm_or_ps(_mm_cmpeq_ps(a, zero), _mm_cmpeq_ps(b, zero)), c, r);
					}
					slow = _mm_or_ps(_mm_or_ps(critical4(r), special4(a)), _mm_or_ps(special4(b), special4(c)));
					break;
				}
				case S::OP3_CNDE: r = select4(_mm_cmpeq_ps(a, zero), yes, no); break;
				case S::OP3_CNDGT: r = select4(_mm_cmpgt_ps(a, zero), yes, no); break;
				case S::OP3_CNDGE: r = select4(_mm_cmpge_ps(a, zero), yes, no); break;
				case S::OP3_CNDE_INT: r = select4(floats(_mm_cmpeq_epi32(ia, _mm_setzero_si128())), yes, no); break;
				case S::OP3_CNDGT_INT: r = select4(floats(_mm_cmpgt_epi32(ia, _mm_setzero_si128())), yes, no); break;
				case S::OP3_CNDGE_INT: r = select4(floats(ia), no, yes); break; // the sign bit
				default: return all;
			}
			store4(value + l, r);
			todo |= (uint32_t)_mm_movemask_ps(slow) << l;
			continue;
		}
		switch (inst.opcode) {
			case S::OP2_ADD:
			case S::OP2_MUL:
			case S::OP2_MUL_IEEE:
				r = inst.opcode == S::OP2_ADD ? _mm_add_ps(a, b) : _mm_mul_ps(a, b);
				if (inst.opcode == S::OP2_MUL) {
					r = _mm_andnot_ps(_mm_or_ps(_mm_cmpeq_ps(a, zero), _mm_cmpeq_ps(b, zero)), r);
				}
				slow = _mm_or_ps(critical4(r), _mm_or_ps(special4(a), special4(b)));
				break;
			case S::OP2_MAX:
				r = select4(_mm_cmpge_ps(a, b), a, b);
				slow = special4(r);
				break;
			case S::OP2_MIN:
				r = select4(_mm_cmplt_ps(a, b), a, b);
				slow = special4(r);
				break;
			case S::OP2_SETE: r = _mm_and_ps(_mm_cmpeq_ps(a, b), one); break;
			case S::OP2_SETGT: r = _mm_and_ps(_mm_cmpgt_ps(a, b), one); break;
			case S::OP2_SETGE: r = _mm_and_ps(_mm_cmpge_ps(a, b), one); break;
			case S::OP2_SETNE: r = _mm_and_ps(_mm_cmpneq_ps(a, b), one); break;
			case S::OP2_SETE_DX10: r = _mm_cmpeq_ps(a, b); break;
			case S::OP2_SETGT_DX10: r = _mm_cmpgt_ps(a, b); break;
			case S::OP2_SETGE_DX10: r = _mm_cmpge_ps(a, b); break;
			case S::OP2_SETNE_DX10: r = _mm_cmpneq_ps(a, b); break;
			case S::OP2_MOV: r = floats(ia); break;
			case S::OP2_AND_INT: r = floats(_mm_and_si128(ia, ib)); break;
			case S::OP2_OR_INT: r = floats(_mm_or_si128(ia, ib)); break;
			case S::OP2_XOR_INT: r = floats(_mm_xor_si128(ia, ib)); break;
			case S::OP2_ADD_INT: r = floats(_mm_add_epi32(ia, ib)); break;
			case S::OP2_SUB_INT: r = floats(_mm_sub_epi32(ia, ib)); break;

			// The double operations of the interpreter
			case S::OP2_FRACT:
			case S::OP2_TRUNC:
			case S::OP2_FLOOR:
			case S::OP2_RECIP_IEEE:
			case S::OP2_RECIPSQRT_IEEE:
			case S::OP2_SQRT_IEEE: {
				__m128d d[2] = {low2(a), high2(a)};
				for (int i = 0; i < 2; i++) {
					if (inst.opcode == S::OP2_FRACT) d[i] = _mm_sub_pd(d[i], _mm_floor_pd(d[i]));
					else if (inst.opcode == S::OP2_TRUNC) d[i] = _mm_round_pd(d[i], _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC);
					else if (inst.opcode == S::OP2_FLOOR) d[i] = _mm_floor_pd(d[i]);
					else {
						if (inst.opcode != S::OP2_RECIP_IEEE) d[i] = _mm_sqrt_pd(d[i]);
						if (inst.opcode != S::OP2_SQRT_IEEE) d[i] = _mm_div_pd(_mm_set1_pd(1.0), d[i]);
					}
				}
				r = result4(d[0], d[1]);
				slow = special4(r);
				break;
			}

			case S::OP2_DOT4:
			case S::OP2_DOT4_IEEE: {
				// The sum starts with +0, so the sign of a product that is zero
				// does not matter (DOT4: 0 * x = +0)
				__m128d low = _mm_setzero_pd(), high = _mm_setzero_pd();
				for (int i = 0; i < 4; i++) {
					if (!vec[i][0]) continue; // no instruction in the slot: 0 * 0
					__m128 x = flush4(load4(vec[i][0] + l)), y = flush4(load4(vec[i][1] + l));
					slow = _mm_or_ps(slow, _mm_or_ps(special4(x), special4(y)));
					low = _mm_add_pd(low, _mm_mul_pd(low2(x), low2(y)));
					high = _mm_add_pd(high, _mm_mul_pd(high2(x), high2(y)));
				}
				r = result4(low, high);
				slow = _mm_or_ps(slow, special4(r));
				break;
			}
			default: return all;
		}
		store4(value + l, r);
		todo |= (uint32_t)_mm_movemask_ps(slow) << l;
	}
	return todo;
}

#else

static uint32_t run_simd(const GPUShader::AluInst &, const uint32_t *const *, const uint32_t *const (*)[2], uint32_t *) {
	return (1 << LANES) - 1;
}

#endif

// The values of a source for all lanes, in buffer if they are not stored
const uint32_t *GPUVertexShader::load(const Worker &worker, const Source &source, Lanes *buffer) const {
	const uint32_t *data = buffer->v;
	if (source.type == SOURCE_SLOT) {
		data = source.index < SLOT_COUNT ? worker.file[source.index].v : constants[source.index - SLOT_COUNT].v;
		if (source.and_mask == 0xFFFFFFFF && !source.xor_mask) return data;
	}
	else {
		const uint32_t *ar = worker.file[SLOT_AR + source.ar].v;
		for (uint32_t l = 0; l < LANES; l++) {
			uint32_t index = source.index + ar[l];
			if (source.type == SOURCE_GPR_REL) {
				buffer->v[l] = worker.file[(index & 0x7F) * 4 + source.chan].v[l];
			}
			else if (source.type == SOURCE_KCACHE_REL) {
				buffer->v[l] = kcache[(source.table * 64 + (index & 63)) * 4 + source.chan];
			}
			else buffer->v[l] = regs[SQ_ALU_CONSTANT0_0 / 4 + (index & 0x1FF) * 4 + source.chan];
		}
	}
	for (uint32_t l = 0; l < LANES; l++) buffer->v[l] = (data[l] & source.and_mask) ^ source.xor_mask;
	return buffer->v;
}

// One lane with the functions of the interpreter
void GPUVertexShader::run_scalar(Worker &worker, const Op &op, const uint32_t *const *src,
	const uint32_t *const (*vec)[2], uint32_t lane, uint32_t *value) const
{
	uint32_t operands[3] = {src[0][lane], src[1][lane], src[2][lane]};
	if (op.inst.op3) {
		value[lane] = shader->alu_op3(op.inst, operands);
		return;
	}
	uint32_t vec_operands[4][2];
	for (int i = 0; i < 4; i++) {
		for (int k = 0; k < 2; k++) vec_operands[i][k] = vec[i][k] ? vec[i][k][lane] : 0;
	}
	// The supported operations use nothing of the state but the address register
	GPUShader::State state;
	uint32_t chan = (op.inst.word1 >> 29) & 3;
	uint32_t &ar = worker.file[SLOT_AR + chan].v[lane];
	state.ar[chan] = ar;
	bool write;
	value[lane] = shader->alu_op2(state, op.inst, operands, vec_operands, &write);
	ar = state.ar[chan];
}

void GPUVertexShader::run_group(Worker &worker, const Op *ops, uint32_t count) const {
	for (uint32_t i = 0; i < count; i++) {
		const Op &op = ops[i];
		const GPUShader::AluInst &inst = op.inst;
		if (op.copy_of >= 0) {
			worker.file[op.value] = worker.file[ops[op.copy_of].value];
			continue;
		}
		Lanes buffers[3], vec_buffers[4][2];
		const uint32_t *src[3];
		src[0] = load(worker, op.src[0], &buffers[0]);
		src[1] = load(worker, op.src[1], &buffers[1]);
		src[2] = inst.op3 ? load(worker, op.src[2], &buffers[2]) : src[0];
		const uint32_t *vec[4][2] = {{nullptr}};
		if (!inst.op3 && inst.opcode >= GPUShader::OP2_DOT4 && inst.opcode <= GPUShader::OP2_MAX4) {
			for (int s = 0; s < 4; s++) {
				for (int k = 0; k < 2 && op.vec[s][k] >= 0; k++) {
					vec[s][k] = load(worker, program->sources[op.vec[s][k]], &vec_buffers[s][k]);
				}
			}
		}
		uint32_t *value = worker.file[op.value].v;
		uint32_t todo = run_simd(inst, src, vec, value);
		for (uint32_t l = 0; todo >> l; l++) {
			if ((todo >> l) & 1) run_scalar(worker, op, src, vec, l, value);
		}
		if (op.is_float) {
			for (uint32_t l = 0; l < LANES; l++) value[l] = GPUShader::modify_result(inst, value[l]);
		}
	}
	// The registers change after all sources of the group are read
	for (uint32_t i = 0; i < count; i++) {
		if (ops[i].write >= 0) worker.file[ops[i].write] = worker.file[ops[i].value];
	}
}

void GPUVertexShader::run_fetch(Worker &worker, const DrawFetch &f) const {
	if (f.dst < 0) return;
	const GPUTextureUnit::VertexElement &e = f.element;
	const uint32_t *index = worker.file[f.source].v;
	uint32_t data[LANES][4];
	for (uint32_t l = 0; l < LANES; l++) {
		uint32_t offset;
		if (!GPUTextureUnit::vertex_offset(e, index[l] + f.index_offset, f.offset, &offset)) {
			std::fill(data[l], data[l] + 4, 0);
			continue;
		}
		if (f.kind == FETCH_WORDS) {
			std::copy(f.defaults, f.defaults + 4, data[l]);
			memcpy(data[l], physmem->hostPointer(e.base + offset), e.bytes);
			for (uint32_t c = 0; e.endian && c < e.bytes / 4; c++) data[l][c] = swap32(data[l][c]);
			continue;
		}
		uint8_t bytes[16] = {0};
		GPUTextureUnit::read_vertex(physmem, e, offset, bytes);
		if (f.kind == FETCH_DECODE) {
			GPUTextureUnit::decode_vertex(e, bytes, data[l]);
			continue;
		}
		const FormatTable &t = *f.table;
		uint32_t raw = bytes[0] | (bytes[1] << 8) | (bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
		for (int c = 0; c < 4; c++) {
			if (!t.bits[c]) data[l][c] = f.defaults[c];
			else data[l][c] = t.values[t.base[c] + ((raw >> t.position[c]) & ((1u << t.bits[c]) - 1))];
		}
	}
	for (int c = 0; c < 4; c++) {
		uint32_t *out = worker.file[f.dst * 4 + c].v;
		for (uint32_t l = 0; l < LANES; l++) {
			if (f.sel[c] < 4) out[l] = data[l][f.sel[c]];
			else if (f.sel[c] == 4) out[l] = 0;
			else if (f.sel[c] == 5) out[l] = f.one;
		}
	}
}

void GPUVertexShader::run(Worker &worker, const GPUVector *inputs, uint32_t count, Output *outputs) const {
	if (worker.file.empty()) worker.file.resize(SLOT_COUNT);
	if (program->clear_all) memset(&worker.file[0], 0, SLOT_VALUES * sizeof(Lanes));
	for (uint32_t slot : program->cleared) memset(&worker.file[slot], 0, sizeof(Lanes));
	memset(&worker.file[SLOT_AR], 0, 4 * sizeof(Lanes));
	// Lanes that are not used compute what the last vertex does
	for (int c = 0; c < 4; c++) {
		for (uint32_t l = 0; l < LANES; l++) worker.file[c].v[l] = inputs[std::min(l, count - 1)].v[c];
	}
	for (uint32_t l = 0; l < count; l++) outputs[l].param_mask = 0;

	for (const Step &step : program->steps) {
		if (step.type == STEP_ALU_GROUP) run_group(worker, &program->ops[step.first], step.count);
		else if (step.type == STEP_FETCH) {
			for (uint32_t i = 0; i < step.count; i++) run_fetch(worker, fetches[step.first + i]);
		}
		else {
			for (uint32_t i = 0; i < step.count; i++) {
				const Export &e = program->exports[step.first + i];
				for (uint32_t l = 0; l < count; l++) {
					GPUVector &out = e.position ? outputs[l].pos : outputs[l].param[e.index];
					for (int c = 0; c < 4; c++) {
						// SEL: 0-3 = x-w, 4 = 0, 5 = 1, 7 = masked
						out.v[c] = e.sel[c] < 4 ? worker.file[e.gpr * 4 + e.sel[c]].v[l] : e.sel[c] == 5 ? FLOAT_ONE : 0;
					}
					if (!e.position) outputs[l].param_mask |= 1u << e.index;
				}
			}
		}
	}
}
