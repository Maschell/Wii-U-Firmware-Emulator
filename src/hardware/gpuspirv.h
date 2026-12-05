#pragma once

#include <set>
#include <utility>
#include <vector>

#include <cstdint>


class PhysicalMemory;
class SPIRVModule;
class GPUWarnings;
struct GPURenderState;


// Translates the R7xx shaders of a draw (vertex shader with its fetch
// shader, pixel shader) into a pair of SPIR-V shaders for the Vulkan
// renderer.
//
// The translation follows the interpreter (GPUShader) instruction by
// instruction, so that both renderers give the same results: the control
// flow program becomes a loop around a switch on the CF program counter,
// with the active mask stack of the interpreter in shader variables; ALU
// groups read all their sources before any result is written; the GPRs are
// an array of 128 vectors of raw bits. Vertex fetches read the vertex
// buffers from a storage buffer and convert the element format in the
// shader; textures are bound as float images (the renderer converts the
// texels).
//
// Everything that changes from draw to draw without changing the code
// (constants, viewport, buffer addresses) is read from one storage buffer,
// the draw data (layout below). What the code depends on (shader code,
// registers) is recorded, so that the renderer can reuse a translation.
class GPUShaderTranslator {
public:
	// Draw data, in dwords
	enum DrawData {
		DD_VIEWPORT = 0, // x scale, x offset, y scale, y offset, z scale, z offset (1 and 0 if disabled)
		DD_VTE = 6, // PA_CL_VTE_CNTL
		DD_NDC_SCALE = 7, // 2 / width, 2 / height of the render area
		DD_PIXEL_SHIFT = 9, // 0.5 - pixel center: window coordinates to Vulkan
		DD_INDICES = 10, // first dword of the vertex index list
		DD_ALPHA_REF = 11,
		DD_DEPTH_CLEAR = 12,
		DD_BOOL_PS = 13, // SQ_BOOL_CONST
		DD_BOOL_VS = 14,
		DD_INDEX_OFFSET = 15, // VGT_INDX_OFFSET
		DD_SUBPIXELS = 16, // PA_SU_VTX_CNTL.QUANT_MODE as GPURenderState::subpixels
		DD_BUFFERS = 32, // per vertex buffer: byte offset in the draw data, size, stride, unused
		DD_TEXTURES = 96, // per texture: width, height, depth, mip levels
		DD_CFILE = 256, // SQ_ALU_CONSTANT, 512 vectors
		DD_KCACHE = 2304, // per kcache window pair: 2 * 32 vectors
		DD_HEADER_SIZE = 2304
	};

	static const uint32_t MAX_BUFFERS = 16;
	static const uint32_t MAX_TEXTURES = 16;
	static const uint32_t KCACHE_DWORDS = 256;

	// Kind of the color output n
	enum TargetType {
		TARGET_NONE,
		TARGET_FLOAT,
		TARGET_UINT,
		TARGET_SINT
	};

	// What the renderer derives from the render state and that changes the
	// code
	struct Config {
		uint8_t targets[8]; // TargetType
		uint8_t rect; // RECTLIST: 6 vertices per 3 indices
		uint8_t depth_clear; // the pixel shader writes the depth clear value
		uint8_t alpha_test; // SX_ALPHA_TEST_CONTROL: enable
		uint8_t alpha_func;
		uint8_t round_mode; // PA_SU_VTX_CNTL.ROUND_MODE
	};

	// Two constant cache windows of an ALU clause
	struct KcacheWindows {
		bool pixel;
		uint32_t bank[2];
		uint32_t mode[2]; // 0 = unused, 1 = 16 constants, 2 = 32 constants
		uint32_t addr[2];

		bool operator==(const KcacheWindows &other) const;
	};

	struct TextureSlot {
		uint32_t resource;
		uint32_t sampler;
	};

	struct Program {
		std::vector<uint32_t> vs; // SPIR-V
		std::vector<uint32_t> ps;
		std::vector<KcacheWindows> kcache;
		std::vector<uint32_t> buffers; // vertex buffer resource of each slot
		std::vector<TextureSlot> textures;

		// What the translation depends on
		std::vector<std::pair<uint32_t, uint32_t>> regs; // offset, value
		std::vector<std::pair<uint32_t, std::vector<uint8_t>>> code; // address, bytes
	};

	GPUShaderTranslator(PhysicalMemory *physmem, GPUWarnings *warnings);

	void translate(const uint32_t *regs, const GPURenderState &state, const Config &config, Program *program);

	// The registers and shader code are still the ones of the translation
	bool matches(const Program &program, const uint32_t *regs);

private:
	enum Type {
		TYPE_VERTEX,
		TYPE_PIXEL,
		TYPE_FETCH
	};

	struct AluInst {
		uint32_t word0;
		uint32_t word1;
		bool op3;
		uint32_t opcode;
		int slot; // 0-3 = x-w, 4 = t
	};

	// Variables of one CF program (the active mask stack of the interpreter)
	struct Flow {
		Type type;
		uint32_t program;
		uint32_t pc;
		uint32_t running;
		uint32_t stack;
		uint32_t sp;
		uint32_t calls;
		uint32_t csp;
	};

	struct Result {
		uint32_t value;
		uint32_t write; // bool, or 0 = always
		uint32_t gpr; // index
		uint32_t chan;
	};

	uint32_t reg(uint32_t offset);
	uint64_t read64(uint32_t addr);

	// Module setup
	void begin_module(bool pixel);
	void declare_textures();

	// Helpers
	uint32_t c(uint32_t value);
	uint32_t cf(float value);
	uint32_t load(uint32_t type, uint32_t pointer);
	void store(uint32_t pointer, uint32_t value);
	uint32_t as_float(uint32_t value);
	uint32_t as_uint(uint32_t value);
	uint32_t select(uint32_t cond, uint32_t a, uint32_t b);
	uint32_t data(uint32_t index); // uint of the draw data
	uint32_t data_float(uint32_t index);
	uint32_t gpr_pointer(uint32_t index, int chan); // index is an id, chan -1 = the vector
	uint32_t private_var(uint32_t type);
	void begin_if(uint32_t cond);
	void end_if();
	void kill_if(uint32_t cond);

	// CF programs
	uint32_t translate_program(uint32_t program, Type type);
	void scan_program(uint32_t program, std::set<uint32_t> &reachable);
	void emit_cf(Flow &flow, uint32_t pc);
	uint32_t cf_condition(Flow &flow, uint32_t cond, uint32_t cf_const);
	void push_active(Flow &flow);
	void pop_active(Flow &flow, uint32_t count);
	uint32_t stack_top(Flow &flow); // the interpreter's "stack empty or top"
	void emit_export(uint32_t word0, uint32_t word1);
	void emit_alu_clause(Flow &flow, uint32_t addr, uint32_t count, uint32_t word0, uint32_t word1);
	void emit_alu_group(Flow &flow, std::vector<AluInst> &group, const uint32_t *literals, uint32_t kcache);
	uint32_t read_src(Flow &flow, uint32_t sel, uint32_t chan, bool rel, bool neg, bool abs,
		const uint32_t *literals, uint32_t kcache, uint32_t index_mode);
	uint32_t alu_op2(const AluInst &inst, const uint32_t *src, const uint32_t (*vec)[2], bool *write);
	uint32_t alu_op3(const AluInst &inst, const uint32_t *src);
	bool is_trans_only(const AluInst &inst);
	void emit_vtx_clause(Flow &flow, uint32_t addr, uint32_t count);
	void emit_vertex_fetch(uint32_t slot, uint32_t index, uint32_t offset, uint32_t format, uint32_t num_format,
		bool format_signed, uint32_t endian, uint32_t *result);
	void emit_tex_clause(Flow &flow, uint32_t addr, uint32_t count);
	uint32_t buffer_slot(uint32_t resource);
	uint32_t texture_slot(uint32_t resource, uint32_t sampler);

	// Entry points
	void translate_vertex_shader(const GPURenderState &state, const Config &config, std::vector<uint32_t> *spirv);
	void translate_pixel_shader(const GPURenderState &state, const Config &config, std::vector<uint32_t> *spirv);
	void init_state();
	void window_position(const Config &config, uint32_t *x, uint32_t *y, uint32_t *z, uint32_t *inv_w);

	void warn(uint32_t key, const char *message);

	PhysicalMemory *physmem;
	GPUWarnings *warnings;

	// Current translation
	const uint32_t *regs;
	Program *program;
	std::set<uint32_t> code_words; // addresses of the shader words that were read
	uint32_t vs_params; // parameter exports of the vertex shader
	uint32_t fetch_program;
	int ps_input_param[32]; // vertex shader parameter of each pixel shader input, or -1

	// Current module
	SPIRVModule *m;
	bool pixel;
	uint32_t t_void, t_bool, t_uint, t_int, t_float, t_uvec4, t_vec4, t_vec3, t_ivec3;
	uint32_t t_fn_void;
	uint32_t p_uint_private, p_uvec4_private, p_bool_private, p_int_private;
	uint32_t p_uint_function, p_bool_function;
	uint32_t v_data; // draw data
	uint32_t v_gpr; // uvec4[128]
	uint32_t v_active, v_predicate, v_killed;
	uint32_t v_ar; // int[4]
	uint32_t v_pv; // uint[4]
	uint32_t v_ps;
	uint32_t v_pos, v_param, v_pixel; // exports
	uint32_t v_pos_mask, v_param_mask, v_pixel_mask;
	uint32_t v_textures[MAX_TEXTURES];
	uint32_t fetch_function; // 0 = not translated yet
	std::vector<uint32_t> merges; // of begin_if
};
