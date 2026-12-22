#include "common/spirv.h"

#include <cstring>


static const uint32_t SPIRV_MAGIC = 0x07230203;
static const uint32_t SPIRV_VERSION = 0x00010300; // 1.3, Vulkan 1.1 and newer
static const uint32_t SPIRV_GENERATOR = 0; // not registered

static const uint32_t ADDRESSING_LOGICAL = 0;
static const uint32_t MEMORY_GLSL450 = 1;

// Placeholder opcode for the keys of constants (the type is part of the key)
static const uint32_t KEY_CONSTANT = 0x10000;


SPIRVModule::SPIRVModule() {
	next_id = 1;
	glsl_id = 0;
	entry_label = 0;
}

uint32_t SPIRVModule::id() {
	return next_id++;
}

void SPIRVModule::emit(std::vector<uint32_t> &section, uint32_t opcode, const std::vector<uint32_t> &words) {
	section.push_back(((uint32_t)(words.size() + 1) << 16) | opcode);
	section.insert(section.end(), words.begin(), words.end());
}

// Literal string: UTF-8, null terminated, padded to words
void SPIRVModule::emit_string(std::vector<uint32_t> &words, const std::string &text) {
	size_t count = text.size() / 4 + 1;
	size_t start = words.size();
	words.resize(start + count, 0);
	memcpy(&words[start], text.data(), text.size());
}

void SPIRVModule::capability(uint32_t capability) {
	emit(capabilities, OpCapability, {capability});
}

void SPIRVModule::extension(const char *name) {
	std::vector<uint32_t> words;
	emit_string(words, name);
	emit(extensions, OpExtension, words);
}

uint32_t SPIRVModule::glsl() {
	if (!glsl_id) {
		glsl_id = id();
		std::vector<uint32_t> words = {glsl_id};
		emit_string(words, "GLSL.std.450");
		emit(imports, OpExtInstImport, words);
	}
	return glsl_id;
}

void SPIRVModule::entry_point(uint32_t model, uint32_t function, const char *name, const std::vector<uint32_t> &interface) {
	std::vector<uint32_t> words = {model, function};
	emit_string(words, name);
	words.insert(words.end(), interface.begin(), interface.end());
	emit(entry_points, OpEntryPoint, words);
}

void SPIRVModule::execution_mode(uint32_t function, uint32_t mode, std::initializer_list<uint32_t> args) {
	std::vector<uint32_t> words = {function, mode};
	words.insert(words.end(), args.begin(), args.end());
	emit(modes, OpExecutionMode, words);
}

void SPIRVModule::name(uint32_t target, const std::string &name) {
	std::vector<uint32_t> words = {target};
	emit_string(words, name);
	emit(names, OpName, words);
}

void SPIRVModule::decorate(uint32_t target, uint32_t decoration, std::initializer_list<uint32_t> args) {
	std::vector<uint32_t> words = {target, decoration};
	words.insert(words.end(), args.begin(), args.end());
	// Types are created once per kind, so their users may decorate them again
	if (!decorated.insert(words).second) return;
	emit(decorations, OpDecorate, words);
}

void SPIRVModule::member_decorate(uint32_t type, uint32_t member, uint32_t decoration, std::initializer_list<uint32_t> args) {
	std::vector<uint32_t> words = {type, member, decoration};
	words.insert(words.end(), args.begin(), args.end());
	emit(decorations, OpMemberDecorate, words);
}

uint32_t SPIRVModule::declare(uint32_t opcode, const std::vector<uint32_t> &operands) {
	std::vector<uint32_t> key = {opcode};
	key.insert(key.end(), operands.begin(), operands.end());
	auto it = declared.find(key);
	if (it != declared.end()) return it->second;

	uint32_t result = id();
	std::vector<uint32_t> words;
	if (opcode & KEY_CONSTANT) {
		// type, result, values
		words.push_back(operands[0]);
		words.push_back(result);
		words.insert(words.end(), operands.begin() + 1, operands.end());
		emit(declarations, opcode & ~KEY_CONSTANT, words);
	}
	else {
		words.push_back(result);
		words.insert(words.end(), operands.begin(), operands.end());
		emit(declarations, opcode, words);
	}
	declared[key] = result;
	return result;
}

uint32_t SPIRVModule::type_void() { return declare(OpTypeVoid, {}); }
uint32_t SPIRVModule::type_bool() { return declare(OpTypeBool, {}); }
uint32_t SPIRVModule::type_uint() { return declare(OpTypeInt, {32, 0}); }
uint32_t SPIRVModule::type_int() { return declare(OpTypeInt, {32, 1}); }
uint32_t SPIRVModule::type_float() { return declare(OpTypeFloat, {32}); }
uint32_t SPIRVModule::type_uint64() { return declare(OpTypeInt, {64, 0}); }
uint32_t SPIRVModule::type_int64() { return declare(OpTypeInt, {64, 1}); }
uint32_t SPIRVModule::type_double() { return declare(OpTypeFloat, {64}); }

uint32_t SPIRVModule::type_vector(uint32_t component, uint32_t count) {
	return declare(OpTypeVector, {component, count});
}

uint32_t SPIRVModule::type_array(uint32_t element, uint32_t length) {
	return declare(OpTypeArray, {element, const_uint(length)});
}

uint32_t SPIRVModule::type_runtime_array(uint32_t element) {
	return declare(OpTypeRuntimeArray, {element});
}

uint32_t SPIRVModule::type_struct(const std::vector<uint32_t> &members) {
	return declare(OpTypeStruct, members);
}

uint32_t SPIRVModule::type_struct_new(const std::vector<uint32_t> &members) {
	uint32_t result = id();
	std::vector<uint32_t> words = {result};
	words.insert(words.end(), members.begin(), members.end());
	emit(declarations, OpTypeStruct, words);
	return result;
}

uint32_t SPIRVModule::type_pointer(uint32_t storage, uint32_t type) {
	return declare(OpTypePointer, {storage, type});
}

uint32_t SPIRVModule::type_function(uint32_t result, const std::vector<uint32_t> &params) {
	std::vector<uint32_t> operands = {result};
	operands.insert(operands.end(), params.begin(), params.end());
	return declare(OpTypeFunction, operands);
}

// Dim 2D (1), depth 0, arrayed 1, multisampled 0, sampled 1, format Unknown
uint32_t SPIRVModule::type_image_2d_array(uint32_t sampled_type) {
	return declare(OpTypeImage, {sampled_type, 1, 0, 1, 0, 1, 0});
}

uint32_t SPIRVModule::type_sampled_image(uint32_t image) {
	return declare(OpTypeSampledImage, {image});
}

uint32_t SPIRVModule::const_uint(uint32_t value) {
	return declare(KEY_CONSTANT | OpConstant, {type_uint(), value});
}

uint32_t SPIRVModule::const_int(int32_t value) {
	return declare(KEY_CONSTANT | OpConstant, {type_int(), (uint32_t)value});
}

uint32_t SPIRVModule::const_float(float value) {
	uint32_t bits;
	memcpy(&bits, &value, 4);
	return declare(KEY_CONSTANT | OpConstant, {type_float(), bits});
}

uint32_t SPIRVModule::const_uint64(uint64_t value) {
	return declare(KEY_CONSTANT | OpConstant, {type_uint64(), (uint32_t)value, (uint32_t)(value >> 32)});
}

uint32_t SPIRVModule::const_int64(int64_t value) {
	return declare(KEY_CONSTANT | OpConstant, {type_int64(), (uint32_t)value, (uint32_t)((uint64_t)value >> 32)});
}

uint32_t SPIRVModule::const_double(double value) {
	uint64_t bits;
	memcpy(&bits, &value, 8);
	return declare(KEY_CONSTANT | OpConstant, {type_double(), (uint32_t)bits, (uint32_t)(bits >> 32)});
}

uint32_t SPIRVModule::const_bool(bool value) {
	return declare(KEY_CONSTANT | (value ? OpConstantTrue : OpConstantFalse), {type_bool()});
}

uint32_t SPIRVModule::const_null(uint32_t type) {
	return declare(KEY_CONSTANT | OpConstantNull, {type});
}

uint32_t SPIRVModule::const_composite(uint32_t type, const std::vector<uint32_t> &values) {
	std::vector<uint32_t> operands = {type};
	operands.insert(operands.end(), values.begin(), values.end());
	return declare(KEY_CONSTANT | OpConstantComposite, operands);
}

uint32_t SPIRVModule::variable(uint32_t pointer_type, uint32_t storage) {
	uint32_t result = id();
	emit(declarations, OpVariable, {pointer_type, result, storage});
	return result;
}

uint32_t SPIRVModule::begin_function(uint32_t result_type, uint32_t function_type, uint32_t function) {
	if (!function) function = id();
	function_head.clear();
	function_locals.clear();
	function_body.clear();
	emit(function_head, OpFunction, {result_type, function, 0, function_type});
	entry_label = id();
	return function;
}

void SPIRVModule::end_function() {
	functions.insert(functions.end(), function_head.begin(), function_head.end());
	emit(functions, OpLabel, {entry_label});
	functions.insert(functions.end(), function_locals.begin(), function_locals.end());
	functions.insert(functions.end(), function_body.begin(), function_body.end());
	emit(functions, OpFunctionEnd, {});
}

uint32_t SPIRVModule::local(uint32_t pointer_type) {
	uint32_t result = id();
	emit(function_locals, OpVariable, {pointer_type, result, STORAGE_FUNCTION});
	return result;
}

void SPIRVModule::label(uint32_t label) {
	emit(function_body, OpLabel, {label});
}

uint32_t SPIRVModule::op(uint32_t opcode, uint32_t type, std::initializer_list<uint32_t> operands) {
	return op(opcode, type, std::vector<uint32_t>(operands));
}

uint32_t SPIRVModule::op(uint32_t opcode, uint32_t type, const std::vector<uint32_t> &operands) {
	uint32_t result = id();
	std::vector<uint32_t> words = {type, result};
	words.insert(words.end(), operands.begin(), operands.end());
	emit(function_body, opcode, words);
	if (opcode == OpFAdd || opcode == OpFSub || opcode == OpFMul || opcode == OpFDiv) {
		decorate(result, DECORATION_NO_CONTRACTION);
	}
	return result;
}

void SPIRVModule::op_void(uint32_t opcode, std::initializer_list<uint32_t> operands) {
	emit(function_body, opcode, std::vector<uint32_t>(operands));
}

void SPIRVModule::op_void(uint32_t opcode, const std::vector<uint32_t> &operands) {
	emit(function_body, opcode, operands);
}

uint32_t SPIRVModule::ext(uint32_t instruction, uint32_t type, std::initializer_list<uint32_t> operands) {
	std::vector<uint32_t> words = {glsl(), instruction};
	words.insert(words.end(), operands.begin(), operands.end());
	return op(OpExtInst, type, words);
}

std::vector<uint32_t> SPIRVModule::finish() {
	std::vector<uint32_t> words = {SPIRV_MAGIC, SPIRV_VERSION, SPIRV_GENERATOR, next_id, 0};
	words.insert(words.end(), capabilities.begin(), capabilities.end());
	words.insert(words.end(), extensions.begin(), extensions.end());
	words.insert(words.end(), imports.begin(), imports.end());
	emit(words, OpMemoryModel, {ADDRESSING_LOGICAL, MEMORY_GLSL450});
	words.insert(words.end(), entry_points.begin(), entry_points.end());
	words.insert(words.end(), modes.begin(), modes.end());
	words.insert(words.end(), names.begin(), names.end());
	words.insert(words.end(), decorations.begin(), decorations.end());
	words.insert(words.end(), declarations.begin(), declarations.end());
	words.insert(words.end(), functions.begin(), functions.end());
	return words;
}
