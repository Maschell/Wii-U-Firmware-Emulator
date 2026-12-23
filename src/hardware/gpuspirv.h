#pragma once

#include "hardware/gputexture.h"

#include <set>
#include <utility>
#include <vector>

#include <cstdint>


class PhysicalMemory;
class SPIRVModule;
class GPUWarnings;


// Translates the pixel stage of a draw into SPIR-V shaders for the Vulkan
// renderer. The front end (vertex shader, primitive assembly, clipping,
// triangle setup) runs on the CPU in GPUPrimitiveAssembler, like for the
// software renderer; the host GPU does the per pixel work:
//
// - a fixed vertex shader draws the bounding box of each guest triangle,
// - the fragment shader tests the coverage of the pixel (and of its MSAA
//   samples) with the integer edge functions of the setup, interpolates the
//   parameters like GPURenderer::rasterize_triangle and runs the guest
//   pixel shader,
// - then, inside a fragment shader interlock (ordered: in primitive order per
//   pixel), the shader does what the color and depth blocks do: depth and
//   stencil test, blending, logic operations and write masks, on the bytes
//   of the surfaces in emulated memory layout (storage buffers with the
//   address of every element).
//
// The arithmetic follows the software renderer operation by operation
// (float operations are not contracted; divisions are corrected to the
// rounded result, see div_double), so that both renderers give the same
// bytes.
//
// The guest pixel shader is translated instruction by instruction like the
// interpreter (GPUShader) runs it: the control flow program becomes a loop
// around a switch on the CF program counter, with the active mask stack of
// the interpreter in shader variables; ALU groups read all their sources
// before any result is written; the GPRs are an array of 128 vectors of raw
// bits.
//
// Textures are sampled by the shader like GPUTextureUnit::fetch_texture
// does it, from the texels that GPUTextureUnit::read_texels decoded on the
// CPU (in the draw data), not by the texture units of the host GPU: their
// filters do not round like the console's.
//
// Everything that changes from draw to draw without changing the code
// (constants, reference values, triangles, texels) is read from one storage
// buffer, the draw data (layout below). What the code depends on (shader
// code, registers, Config) is recorded, so that the renderer can reuse a
// translation.
class GPUShaderTranslator {
public:
	// Draw data, in dwords
	enum DrawData {
		DD_PIXEL_CENTER = 0, // float
		DD_ALPHA_REF = 1,
		DD_DEPTH_CLEAR = 2,
		DD_BOOL_PS = 3, // SQ_BOOL_CONST
		DD_ZMIN = 4,
		DD_ZMAX = 5,
		DD_STENCIL_CLEAR = 6,
		DD_A2M_OFFSETS = 7, // DB_ALPHA_TO_MASK.ALPHA_TO_MASK_OFFSET0-3
		DD_STENCIL = 8, // front, back: ref, mask, write mask
		DD_AA_MASK = 14, // 4 quad pixels
		DD_SAMPLE_D = 18, // per sample: dx, dy on the grid of the setup (int)
		DD_BLEND_CONSTANT = 34, // 4 floats, clamped per target by the shader
		DD_TRIANGLES = 38, // dword of the first triangle record
		DD_RECORD_SIZE = 39, // dwords per triangle record
		DD_TARGETS = 40, // per color target: pitch, height, samples (>= 1), unused
		DD_DEPTH_INFO = 72, // pitch, height, samples (>= 1), unused
		DD_BUFFERS = 80, // per vertex buffer: byte offset in the draw data, size, stride, unused
		DD_SRGB_DECODE = 256, // 8 bit sRGB value -> linear float
		DD_SRGB_ENCODE = 512, // smallest linear float of each 8 bit sRGB value
		DD_CFILE = 768, // SQ_ALU_CONSTANT, 512 vectors
		DD_TEXTURES = 2816, // per texture slot: TextureData
		DD_KCACHE = 2816 + 16 * 76, // per kcache window pair: 2 * 32 vectors
		DD_HEADER_SIZE = 2816 + 16 * 76
	};

	// Draw data of a texture slot, in dwords
	enum TextureData {
		TD_BORDER = 0, // border color values (GPUTextureUnit::sampler_border)
		TD_BORDER_CODES = 4,
		TD_LEVELS = 8, // per level of the view: width, height, slices, dword of the texels in the slot buffer
		TD_WIDTH = 72, // of level 0, which may be outside of the view
		TD_HEIGHT = 73,
		TD_DEPTH = 74, // slices of an array
		TD_SIZE = 76
	};

	// Triangle record, in dwords
	enum Record {
		TR_EDGES = 0, // edge i: a, b, c as int64 (low, high)
		TR_FLAGS = 18, // inclusive (bits 0-2), front (3), affine (4)
		TR_AREA = 19, // int64
		TR_Z_OFFSET = 21,
		TR_BOX = 22, // x0, y0, x1, y1 (exclusive)
		TR_DEFAULT = 26, // pixel shader inputs that get their default value
		TR_SCALE = 27, // grid points per pixel
		TR_CENTER = 28, // pixel center on the grid
		TR_VERTICES = 32, // v0, v1, v2, provoking: z, inv_w, 0, 0, 4 dwords per input
		TR_VERTEX_HEADER = 4
	};

	// Storage buffer bindings
	enum Binding {
		BINDING_DATA = 0,
		BINDING_COLOR = 1, // 8 color targets: bytes
		BINDING_DEPTH = 9,
		BINDING_COLOR_OFFSETS = 10, // byte offset of each element and sample
		BINDING_DEPTH_OFFSETS = 18, // byte offsets of depth and stencil (0xFFFFFFFF: none)
		BINDING_TEXELS = 19, // 16 texture slots: the texels of GPUTextureUnit::read_texels
		BINDING_COUNTERS = 35, // the occlusion count of the draw (dword 0, Config::zpass)
		BINDING_COUNT = 36
	};

	static const uint32_t MAX_BUFFERS = 16;
	static const uint32_t MAX_TEXTURES = 16;
	static const uint32_t MAX_TEXTURE_LEVELS = 16;
	static const uint32_t KCACHE_DWORDS = 256;
	static const uint32_t NO_STENCIL = 0xFFFFFFFF;

	// What the code depends on besides the shader program, from the render
	// state (GPURenderState); zero filled, compared as bytes
	struct TargetConfig {
		uint32_t format;
		uint32_t number_type;
		uint32_t comp_swap;
		uint32_t endian;
		uint32_t bpp;
		uint32_t mask;
		uint32_t blend_control;
		uint32_t rop3;
		uint8_t enabled;
		uint8_t srgb;
		uint8_t blend;
		uint8_t unused;
	};

	struct Config {
		TargetConfig targets[8];
		uint32_t depth_format;
		uint8_t depth_enabled;
		uint8_t depth_test;
		uint8_t depth_write;
		uint8_t depth_func;
		uint8_t depth_clear;
		uint8_t depth_clamp;
		uint8_t depth_copy;
		uint8_t shader_z;
		uint8_t stencil;
		uint8_t stencil_clear;
		uint8_t backface;
		uint8_t samples;
		uint8_t stencil_func[2];
		uint8_t stencil_fail[2];
		uint8_t stencil_zpass[2];
		uint8_t stencil_zfail[2];
		uint8_t special_op;
		uint8_t alpha_test;
		uint8_t alpha_func;
		uint8_t alpha_to_mask;
		uint8_t alpha_to_mask_round;
		uint8_t ps_position;
		uint8_t ps_position_gpr;
		uint8_t ps_face;
		uint8_t ps_face_gpr;
		uint8_t ps_face_chan;
		uint8_t ps_face_all_bits;
		uint8_t zpass; // count the samples that pass the depth and stencil tests
		uint8_t ps_input_count;
		uint32_t ps_input_cntl[32];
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

	// Bits of a register that the code depends on
	struct Register {
		uint32_t offset;
		uint32_t mask;
		uint32_t value; // masked
	};

	struct Program {
		std::vector<uint32_t> ps; // SPIR-V
		std::vector<KcacheWindows> kcache;
		std::vector<uint32_t> buffers; // vertex buffer resource of each slot
		std::vector<TextureSlot> textures;

		// What the translation depends on
		std::vector<Register> regs;
		std::vector<std::pair<uint32_t, std::vector<uint8_t>>> code; // address, bytes
	};

	GPUShaderTranslator(PhysicalMemory *physmem, GPUWarnings *warnings);

	void translate(const uint32_t *regs, const Config &config, Program *program);

	// The registers and shader code are still the ones of the translation
	bool matches(const Program &program, const uint32_t *regs);

	// The vertex shader that draws the bounding box of every triangle record
	void raster_vertex_shader(std::vector<uint32_t> *spirv);

	// The host GPU rounds Fma() of floats and doubles once, like std::fma.
	// GLSL.std.450 allows a multiplication and an addition instead, so the
	// renderer tests it (GPUVulkanRenderer::test_fma).
	bool host_fma;

	// Dwords of a triangle record with n pixel shader inputs
	static uint32_t record_size(uint32_t inputs);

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
		uint32_t steps; // CF instructions run (GPUShader::run limit)
		// Loops (GPUShader::Loop), MAX_LOOPS levels: first instruction of the
		// body, stack depth, iterations left, flags (1 = DX10, 2 = set aL),
		// increment, saved aL
		uint32_t loop_start, loop_stack, loop_count, loop_flags, loop_increment, loop_saved;
		uint32_t lsp;
	};

	struct Result {
		uint32_t value;
		uint32_t write; // bool, or 0 = always
		uint32_t gpr; // index
		uint32_t chan;
	};

	// A memory element (color or depth) as the byte values of SPIR-V ids
	typedef std::vector<uint32_t> Bytes;

	// A texture fetch: what is known at translation time, and the ids of the
	// operands
	struct TexFetch {
		uint32_t inst;
		uint32_t slot;
		GPUTextureUnit::Texture texture; // only the fields of TEX_RESOURCE_MASKS, the sizes are in the draw data
		uint32_t sampler[2]; // SQ_TEX_SAMPLER_WORD0-1, bits of TEX_SAMPLER_MASKS
		uint32_t coord[4]; // float
		uint32_t coord_bits[4]; // uint
		bool normalized[4];
		int32_t offset[3];
		uint32_t interpolated; // bool
		uint32_t gradients[2][4]; // float
		uint32_t derivatives[2][4]; // float, in the quad (quad_derivatives)
		bool quad; // derivatives are valid
	};

	// Values of one pixel during the ROP
	struct Pixel {
		uint32_t x, y; // uint
		uint32_t front; // bool
	};

	uint32_t reg(uint32_t offset, uint32_t mask = 0xFFFFFFFF);
	uint64_t read64(uint32_t addr);

	// Module setup
	void begin_module(bool pixel);
	void declare_surfaces();

	// Helpers
	uint32_t c(uint32_t value);
	uint32_t cf(float value);
	uint32_t cd(double value);
	uint32_t load(uint32_t type, uint32_t pointer);
	void store(uint32_t pointer, uint32_t value);
	uint32_t as_float(uint32_t value);
	uint32_t as_uint(uint32_t value);
	uint32_t select(uint32_t cond, uint32_t a, uint32_t b);
	uint32_t select_type(uint32_t type, uint32_t cond, uint32_t a, uint32_t b);
	uint32_t data(uint32_t index); // uint of the draw data
	uint32_t data_float(uint32_t index);
	uint32_t data_int64(uint32_t index);
	uint32_t gpr_pointer(uint32_t index, int chan); // index is an id, chan -1 = the vector
	uint32_t private_var(uint32_t type);
	void begin_if(uint32_t cond);
	void end_if();
	uint32_t land(uint32_t a, uint32_t b);
	uint32_t lor(uint32_t a, uint32_t b);
	uint32_t lnot(uint32_t a);
	uint32_t ieq(uint32_t a, uint32_t b);
	uint32_t bit(uint32_t value, uint32_t index); // bool of bit index (id) of value

	// Arithmetic like the C++ code of the software renderer
	uint32_t fadd(uint32_t a, uint32_t b);
	uint32_t fsub(uint32_t a, uint32_t b);
	uint32_t fmul(uint32_t a, uint32_t b);
	uint32_t div_double(uint32_t a, uint32_t b); // rounded like IEEE
	uint32_t div_double(uint32_t a, uint32_t b, uint32_t reciprocal); // the same with 1 / b of the host GPU
	uint32_t div_const(uint32_t a, double b); // a / b as float, see div_float
	uint32_t div_small(uint32_t a, float b);
	uint32_t div_float(uint32_t a, uint32_t b);
	uint32_t to_double(uint32_t f);
	uint32_t to_float(uint32_t d);
	uint32_t float_min(uint32_t a, uint32_t b); // std::min
	uint32_t float_max(uint32_t a, uint32_t b); // std::max
	uint32_t float_to_int(uint32_t f); // x86 (int32_t)
	uint32_t float_to_uint(uint32_t f); // x86 (uint32_t) through a 64 bit conversion
	uint32_t float_compare(uint32_t func, uint32_t value, uint32_t reference);

	// Surface memory
	Bytes load_bytes(uint32_t buffer, uint32_t offset, uint32_t count);
	void store_bytes(uint32_t buffer, uint32_t offset, const Bytes &old_bytes, const Bytes &new_bytes);
	Bytes swap_bytes(const Bytes &bytes, uint32_t endian);
	uint32_t field(const Bytes &bytes, uint32_t pos, uint32_t bits);
	void set_field(Bytes &bytes, uint32_t pos, uint32_t bits, uint32_t value);
	uint32_t surface_index(uint32_t info, const Pixel &pixel, uint32_t sample);
	uint32_t inside(uint32_t info, const Pixel &pixel);

	// Elements of the color formats, like GPUTextureUnit::decode / encode
	bool decode_element(const TargetConfig &target, const Bytes &bytes, uint32_t *values);
	bool encode_element(const TargetConfig &target, const uint32_t *values, bool blended, Bytes &bytes);
	uint32_t small_float_bits(uint32_t value, uint32_t mant_bits, bool has_sign);
	uint32_t float_to_small(uint32_t bits, uint32_t mant_bits, bool has_sign);

	// The color and depth blocks, like GPURenderer
	uint32_t depth_decode(uint32_t format, const Bytes &bytes);
	Bytes depth_encode(uint32_t format, uint32_t z);
	uint32_t depth_test(const Pixel &pixel, uint32_t sample, uint32_t z);
	uint32_t stencil_op(uint32_t op, uint32_t value, uint32_t ref);
	void read_target(uint32_t index, const Pixel &pixel, uint32_t sample, uint32_t *rgba);
	void write_target(uint32_t index, const Pixel &pixel, uint32_t sample, const uint32_t *rgba);
	void copy_depth(const Pixel &pixel);
	void resolve_pixel(const Pixel &pixel);
	uint32_t alpha_to_mask(const Pixel &pixel, uint32_t alpha);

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
	uint32_t index_offset(uint32_t index_mode); // int: AR.x-w or aL

	// The float semantics of GPUShader (gpushader.cpp): operations in
	// double on the raw bits
	uint32_t is_nan_bits(uint32_t value); // bool
	uint32_t alu_input(uint32_t value); // double, denormals flushed
	uint32_t alu_input_float(uint32_t value); // the same as float
	uint32_t alu_result(uint32_t value); // double -> bits
	uint32_t alu_result2(uint32_t a, uint32_t b, uint32_t value);
	uint32_t alu_result_float(uint32_t value); // float -> bits
	uint32_t alu_add(uint32_t a, uint32_t b);
	uint32_t alu_mul(uint32_t a, uint32_t b); // MUL_IEEE
	uint32_t alu_muladd(uint32_t a, uint32_t b, uint32_t c, double scale);
	uint32_t alu_double(uint32_t value);
	uint32_t alu_halve(uint32_t value);
	uint32_t bits_to_double(uint32_t value); // exact, also denormals and NaN
	uint32_t double_to_bits(uint32_t value); // rounded to nearest even, also denormals
	uint32_t sqrt_double(uint32_t value); // rounded like IEEE
	uint32_t double_to_int(uint32_t value); // x86 (int32_t)
	uint32_t exp2_double(uint32_t value);
	uint32_t log2_double(uint32_t value);
	uint32_t sin_cos_double(uint32_t value, bool cosine); // of value * 2 pi
	uint32_t log2_result(uint32_t value);
	bool is_trans_only(const AluInst &inst);
	void emit_vtx_clause(Flow &flow, uint32_t addr, uint32_t count);
	void emit_vertex_fetch(uint32_t slot, uint32_t index, uint32_t offset, uint32_t format, uint32_t num_format,
		bool format_signed, uint32_t endian, uint32_t *result);
	void emit_vtx_inst(Flow &flow, uint32_t word0, uint32_t word1, uint32_t word2);
	void emit_tex_clause(Flow &flow, uint32_t addr, uint32_t count);
	uint32_t buffer_slot(uint32_t resource);
	uint32_t texture_slot(uint32_t resource, uint32_t sampler);
	void clear_interpolated(uint32_t gpr, uint32_t write); // gpr: id, write: bool id or 0 = always

	// Texture fetches, like GPUTextureUnit::fetch_texture
	void emit_texture_fetch(const TexFetch &fetch, uint32_t *result);
	uint32_t tex_level(const TexFetch &fetch, uint32_t level, uint32_t field);
	void tex_read(const TexFetch &fetch, uint32_t level, uint32_t x, uint32_t y, uint32_t slice, uint32_t sample,
		bool codes, uint32_t *raw);
	uint32_t tex_clamp(uint32_t coord, uint32_t size, uint32_t mode, bool bilinear);
	uint32_t tex_compare(const TexFetch &fetch, uint32_t texel);
	void tex_sample_level(const TexFetch &fetch, uint32_t level, uint32_t u, uint32_t v, uint32_t slice,
		bool bilinear, uint32_t *raw);
	void tex_sample_filter(const TexFetch &fetch, uint32_t level, uint32_t u, uint32_t v, uint32_t slice,
		uint32_t magnify, uint32_t *raw);
	void tex_blend(const TexFetch &fetch, const uint32_t *a, const uint32_t *b, uint32_t fraction,
		bool blended, uint32_t *result);
	uint32_t lod_log2(uint32_t length);
	bool uses_derivatives(uint32_t program);
	uint32_t dadd(uint32_t a, uint32_t b);
	uint32_t dsub(uint32_t a, uint32_t b);
	uint32_t dmul(uint32_t a, uint32_t b);
	uint32_t double_min(uint32_t a, uint32_t b); // std::min
	uint32_t double_max(uint32_t a, uint32_t b); // std::max

	// Entry point
	void translate_pixel_shader(std::vector<uint32_t> *spirv);
	void init_state();

	void warn(uint32_t key, const char *message);

	PhysicalMemory *physmem;
	GPUWarnings *warnings;

	// Current translation
	const uint32_t *regs;
	const Config *config;
	Program *program;
	std::set<uint32_t> code_words; // addresses of the shader words that were read

	// Current module
	SPIRVModule *m;
	bool pixel;
	bool quad_derivatives; // the pixel shader takes derivatives from the quad (subgroup quad operations)
	uint32_t t_void, t_bool, t_uint, t_int, t_float, t_uvec4, t_vec4, t_vec3, t_ivec3;
	uint32_t t_uint64, t_int64, t_double;
	uint32_t t_fn_void;
	uint32_t p_uint_private, p_uvec4_private, p_bool_private, p_int_private;
	uint32_t p_uint_function, p_bool_function, p_uint_buffer;
	uint32_t v_data; // draw data
	uint32_t v_gpr; // uvec4[128]
	uint32_t v_active, v_predicate, v_killed;
	uint32_t v_ar; // int[4]
	uint32_t v_pv; // uint[4]
	uint32_t v_ps;
	uint32_t v_pixel; // exports
	uint32_t v_pixel_mask;
	uint32_t v_depth, v_depth_written; // depth export
	uint32_t v_loop_index; // int, aL
	uint32_t v_interpolated; // uint[4]: bit per GPR that holds an unchanged interpolated input
	uint32_t v_gradients; // uvec4[2]: SET_GRADIENTS_H/V
	uint32_t v_color[8], v_color_offsets[8], v_depth_data, v_depth_offsets;
	uint32_t v_counters; // BINDING_COUNTERS (Config::zpass)
	uint32_t t_readonly_block; // a NonWritable storage buffer of dwords
	uint32_t v_texels[16]; // created at the first fetch from a slot
	std::vector<uint32_t> merges; // of begin_if
};
