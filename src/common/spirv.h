#pragma once

#include <initializer_list>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <cstdint>


// Writer for SPIR-V modules (Vulkan shaders) without a library. Types and
// constants are created once and then reused; instructions are appended to
// the current function. The caller is responsible for valid code; the
// result can be checked with spirv-val.
//
// [R] Khronos "SPIR-V Specification" 1.3 and "GLSL.std.450" for the opcodes
// and enumerants below.
class SPIRVModule {
public:
	enum Op {
		OpName = 5,
		OpExtension = 10,
		OpExtInstImport = 11,
		OpExtInst = 12,
		OpMemoryModel = 14,
		OpEntryPoint = 15,
		OpExecutionMode = 16,
		OpCapability = 17,
		OpTypeVoid = 19,
		OpTypeBool = 20,
		OpTypeInt = 21,
		OpTypeFloat = 22,
		OpTypeVector = 23,
		OpTypeImage = 25,
		OpTypeSampledImage = 27,
		OpTypeArray = 28,
		OpTypeRuntimeArray = 29,
		OpTypeStruct = 30,
		OpTypePointer = 32,
		OpTypeFunction = 33,
		OpConstantTrue = 41,
		OpConstantFalse = 42,
		OpConstant = 43,
		OpConstantComposite = 44,
		OpConstantNull = 46,
		OpFunction = 54,
		OpFunctionEnd = 56,
		OpFunctionCall = 57,
		OpVariable = 59,
		OpLoad = 61,
		OpStore = 62,
		OpAccessChain = 65,
		OpDecorate = 71,
		OpMemberDecorate = 72,
		OpCompositeConstruct = 80,
		OpCompositeExtract = 81,
		OpImageSampleExplicitLod = 88,
		OpImageFetch = 95,
		OpImage = 100,
		OpConvertFToU = 109,
		OpConvertFToS = 110,
		OpConvertSToF = 111,
		OpConvertUToF = 112,
		OpUConvert = 113,
		OpSConvert = 114,
		OpFConvert = 115,
		OpBitcast = 124,
		OpSNegate = 126,
		OpFNegate = 127,
		OpIAdd = 128,
		OpFAdd = 129,
		OpISub = 130,
		OpFSub = 131,
		OpIMul = 132,
		OpFMul = 133,
		OpUDiv = 134,
		OpSDiv = 135,
		OpFDiv = 136,
		OpUMod = 137,
		OpSRem = 138,
		OpUMulExtended = 151,
		OpSMulExtended = 152,
		OpIsNan = 156,
		OpIsInf = 157,
		OpLogicalEqual = 164,
		OpLogicalNotEqual = 165,
		OpLogicalOr = 166,
		OpLogicalAnd = 167,
		OpLogicalNot = 168,
		OpSelect = 169,
		OpIEqual = 170,
		OpINotEqual = 171,
		OpUGreaterThan = 172,
		OpSGreaterThan = 173,
		OpUGreaterThanEqual = 174,
		OpSGreaterThanEqual = 175,
		OpULessThan = 176,
		OpSLessThan = 177,
		OpULessThanEqual = 178,
		OpSLessThanEqual = 179,
		OpFOrdEqual = 180,
		OpFOrdNotEqual = 182,
		OpFUnordNotEqual = 183,
		OpFOrdLessThan = 184,
		OpFUnordLessThan = 185,
		OpFOrdGreaterThan = 186,
		OpFOrdLessThanEqual = 188,
		OpFOrdGreaterThanEqual = 190,
		OpShiftRightLogical = 194,
		OpShiftRightArithmetic = 195,
		OpShiftLeftLogical = 196,
		OpBitwiseOr = 197,
		OpBitwiseXor = 198,
		OpBitwiseAnd = 199,
		OpNot = 200,
		OpBitFieldInsert = 201,
		OpBitFieldSExtract = 202,
		OpBitFieldUExtract = 203,
		OpAtomicIAdd = 234,
		OpAtomicAnd = 240,
		OpAtomicOr = 241,
		OpAtomicXor = 242,
		OpLoopMerge = 246,
		OpSelectionMerge = 247,
		OpLabel = 248,
		OpBranch = 249,
		OpBranchConditional = 250,
		OpSwitch = 251,
		OpKill = 252,
		OpReturn = 253,
		OpBeginInvocationInterlockEXT = 5364,
		OpEndInvocationInterlockEXT = 5365
	};

	enum GLSLstd450 {
		GLSL_RoundEven = 2,
		GLSL_Trunc = 3,
		GLSL_FAbs = 4,
		GLSL_Floor = 8,
		GLSL_Ceil = 9,
		GLSL_Sin = 13,
		GLSL_Cos = 14,
		GLSL_Pow = 26,
		GLSL_Exp2 = 29,
		GLSL_Log2 = 30,
		GLSL_Sqrt = 31,
		GLSL_UMin = 38,
		GLSL_SMin = 39,
		GLSL_UMax = 41,
		GLSL_SMax = 42,
		GLSL_FMin = 37,
		GLSL_FMax = 40,
		GLSL_Fma = 50,
		GLSL_Ldexp = 53,
		GLSL_UnpackHalf2x16 = 62,
		GLSL_NMin = 79,
		GLSL_NMax = 80
	};

	enum StorageClass {
		STORAGE_UNIFORM_CONSTANT = 0,
		STORAGE_INPUT = 1,
		STORAGE_OUTPUT = 3,
		STORAGE_PRIVATE = 6,
		STORAGE_FUNCTION = 7,
		STORAGE_PUSH_CONSTANT = 9,
		STORAGE_BUFFER = 12
	};

	enum Decoration {
		DECORATION_BLOCK = 2,
		DECORATION_ARRAY_STRIDE = 6,
		DECORATION_BUILTIN = 11,
		DECORATION_NO_PERSPECTIVE = 13,
		DECORATION_FLAT = 14,
		DECORATION_COHERENT = 23,
		DECORATION_NON_WRITABLE = 24,
		DECORATION_LOCATION = 30,
		DECORATION_BINDING = 33,
		DECORATION_DESCRIPTOR_SET = 34,
		DECORATION_OFFSET = 35,
		DECORATION_NO_CONTRACTION = 42
	};

	enum BuiltIn {
		BUILTIN_POSITION = 0,
		BUILTIN_FRAG_COORD = 15,
		BUILTIN_FRONT_FACING = 17,
		BUILTIN_FRAG_DEPTH = 22,
		BUILTIN_GLOBAL_INVOCATION_ID = 28,
		BUILTIN_VERTEX_INDEX = 42,
		BUILTIN_INSTANCE_INDEX = 43
	};

	enum ExecutionModel {
		MODEL_VERTEX = 0,
		MODEL_FRAGMENT = 4,
		MODEL_GLCOMPUTE = 5
	};

	enum ExecutionMode {
		MODE_ORIGIN_UPPER_LEFT = 7,
		MODE_DEPTH_REPLACING = 12,
		MODE_LOCAL_SIZE = 17,
		MODE_SIGNED_ZERO_INF_NAN_PRESERVE = 4461,
		MODE_PIXEL_INTERLOCK_ORDERED = 5366
	};

	SPIRVModule();

	uint32_t id(); // a new result id

	// Module level
	void capability(uint32_t capability);
	void extension(const char *name);
	uint32_t glsl(); // id of the GLSL.std.450 instruction set
	void entry_point(uint32_t model, uint32_t function, const char *name, const std::vector<uint32_t> &interface);
	void execution_mode(uint32_t function, uint32_t mode, std::initializer_list<uint32_t> args = {});
	void name(uint32_t target, const std::string &name);
	void decorate(uint32_t target, uint32_t decoration, std::initializer_list<uint32_t> args = {});
	void member_decorate(uint32_t type, uint32_t member, uint32_t decoration, std::initializer_list<uint32_t> args = {});

	// Types, created once per signature
	uint32_t type_void();
	uint32_t type_bool();
	uint32_t type_uint();
	uint32_t type_int();
	uint32_t type_float();
	uint32_t type_uint64();
	uint32_t type_int64();
	uint32_t type_double();
	uint32_t type_vector(uint32_t component, uint32_t count);
	uint32_t type_array(uint32_t element, uint32_t length);
	uint32_t type_runtime_array(uint32_t element);
	uint32_t type_struct(const std::vector<uint32_t> &members);
	uint32_t type_struct_new(const std::vector<uint32_t> &members); // a distinct type, for its own decorations
	uint32_t type_pointer(uint32_t storage, uint32_t type);
	uint32_t type_function(uint32_t result, const std::vector<uint32_t> &params = {});
	uint32_t type_image_2d_array(uint32_t sampled_type); // sampled, not multisampled
	uint32_t type_sampled_image(uint32_t image);

	// Constants, created once per value
	uint32_t const_uint(uint32_t value);
	uint32_t const_int(int32_t value);
	uint32_t const_float(float value);
	uint32_t const_uint64(uint64_t value);
	uint32_t const_int64(int64_t value);
	uint32_t const_double(double value);
	uint32_t const_bool(bool value);
	uint32_t const_null(uint32_t type);
	uint32_t const_composite(uint32_t type, const std::vector<uint32_t> &values);

	uint32_t variable(uint32_t pointer_type, uint32_t storage); // module scope

	// Functions. Function variables are placed at the start of the entry
	// block, wherever they are created.
	uint32_t begin_function(uint32_t result_type, uint32_t function_type, uint32_t function = 0);
	void end_function();
	uint32_t local(uint32_t pointer_type);

	// Instructions of the current function. The results of float arithmetic
	// are decorated NoContraction: the host compiler must not fuse a
	// multiplication and an addition, which would round differently than the
	// software renderer.
	void label(uint32_t label);
	uint32_t op(uint32_t opcode, uint32_t type, std::initializer_list<uint32_t> operands);
	uint32_t op(uint32_t opcode, uint32_t type, const std::vector<uint32_t> &operands);
	void op_void(uint32_t opcode, std::initializer_list<uint32_t> operands);
	void op_void(uint32_t opcode, const std::vector<uint32_t> &operands);
	uint32_t ext(uint32_t instruction, uint32_t type, std::initializer_list<uint32_t> operands);

	// The words of the module
	std::vector<uint32_t> finish();

private:
	static void emit(std::vector<uint32_t> &section, uint32_t opcode, const std::vector<uint32_t> &words);
	static void emit_string(std::vector<uint32_t> &words, const std::string &text);
	uint32_t declare(uint32_t opcode, const std::vector<uint32_t> &operands); // type or constant

	uint32_t next_id;
	uint32_t glsl_id;

	std::vector<uint32_t> capabilities;
	std::vector<uint32_t> extensions;
	std::vector<uint32_t> imports;
	std::vector<uint32_t> entry_points;
	std::vector<uint32_t> modes;
	std::vector<uint32_t> names;
	std::vector<uint32_t> decorations;
	std::vector<uint32_t> declarations; // types, constants, module variables
	std::vector<uint32_t> functions;

	// Current function
	std::vector<uint32_t> function_head;
	std::vector<uint32_t> function_locals;
	std::vector<uint32_t> function_body;
	uint32_t entry_label;

	std::map<std::vector<uint32_t>, uint32_t> declared; // opcode + operands -> id
	std::set<std::vector<uint32_t>> decorated; // operands of OpDecorate
};
