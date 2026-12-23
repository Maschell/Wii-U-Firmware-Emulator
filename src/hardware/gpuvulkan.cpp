#include "hardware/gpuvulkan.h"
#include "hardware/gpuregs.h"

#include "common/exceptions.h"
#include "common/fileutils.h"
#include "common/logger.h"
#include "common/spirv.h"
#include "common/stringutils.h"

#include "physicalmemory.h"
#include "config.h"

#include <algorithm>
#include <atomic>
#include <chrono>

#include <cmath>
#include <cstring>


typedef GPUShaderTranslator Translator;

// Threads that run the vertex shader, including the GPU thread
static const int VERTEX_THREADS = 8;
// Commands go to the host GPU after this many draws or pixels (of their
// bounding boxes), so that it has work while the CPU prepares the next draws
static const uint32_t SUBMIT_DRAWS = 8;
static const uint64_t SUBMIT_PIXELS = 256 * 1024;
// A flush compares the results with memory in blocks of this size, on several
// threads
static const uint32_t READBACK_BLOCK = 256 * 1024;
// Largest memory range that is copied before a texture is decoded
static const uint64_t SNAPSHOT_LIMIT = 64 * 1024 * 1024;
static const VkDeviceSize HOST_BUFFER_SIZE = 16 << 20; // every batch has its own
static const VkDeviceSize ALIGNMENT = 256; // >= minStorageBufferOffsetAlignment of every device
static const size_t MAX_BATCHES = 4; // recorded and running
#if GPU_VULKAN_STRESS
static const uint32_t MAX_SETS = 40;
#else
static const uint32_t MAX_SETS = 1024; // descriptor sets per batch
#endif
static const uint32_t MAX_DRAW_SETS = 17; // of one draw: its own and one per texture to decode
static const uint32_t DECODE_GROUP = 64; // texels per workgroup of a decoder
static const uint32_t MAX_VERTEX_BUFFER = 64 << 20; // bytes per vertex buffer and draw
static const uint32_t PROGRAM_RANGE = 64 * 1024; // [V] no larger program seen
static const uint32_t CONSTANT_RANGE = 0x10100; // the last kcache window: line 255 * 256 bytes, 32 constants
static const uint32_t DRAW_LOG_LIMIT = 64;
static const uint32_t COMPARE_LOG_LIMIT = 100;
static const uint64_t SURFACE_LIFETIME = 256; // flushes without a use
static const uint32_t VIEWPORT_SIZE = 16384; // of the raster vertex shader
static const uint64_t TEXTURE_CACHE_LIMIT = 1024ull << 20; // bytes of decoded texels and snapshots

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

static void swap_bytes(uint8_t *data, uint32_t size, uint32_t endian) {
	uint32_t unit = endian == 1 ? 2 : endian == 2 ? 4 : endian == 3 ? 8 : 1;
	for (uint32_t i = 0; i + unit <= size; i += unit) {
		std::reverse(data + i, data + i + unit);
	}
}

// Bytes of level 0 of a texture. [V] The memory range of the mip levels is
// taken as large as level 0.
static uint32_t texture_size(const GPUTextureUnit::Texture &t) {
	bool compressed = GPUTextureUnit::is_compressed(t.element.format);
	uint32_t rows = compressed ? (t.height + 3) / 4 : t.height;
	uint32_t pitch = compressed ? std::max(t.pitch / 4, 1u) : t.pitch;
	uint32_t slices = t.dim == 2 || t.dim >= 4 ? t.depth : 1;
	return pitch * ((rows + 127) / 128 * 128) * GPUTextureUnit::format_bits(t.element.format) / 8 * slices * t.samples;
}

static bool touches_device(uint64_t start, uint64_t end) {
	for (uint64_t addr = start & ~(uint64_t)0xFFFFF; addr < end; addr += 0x100000) {
		if (addr > 0xFFFFFFFF || isHardware((uint32_t)addr)) return true;
	}
	return false;
}

static double seconds_since(std::chrono::steady_clock::time_point start) {
	return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

static uint64_t hash_words(const uint32_t *words, size_t count) {
	uint64_t hash = 0xCBF29CE484222325ull;
	for (size_t i = 0; i < count; i++) {
		hash = (hash ^ words[i]) * 0x100000001B3ull;
	}
	return hash;
}


GPUVulkanRenderer::GPUVulkanRenderer(PhysicalMemory *physmem, const GPUTiling *tiling, bool compare) :
	warnings("GPU Vulkan renderer"),
	textures(physmem, tiling),
	shader(physmem, &textures),
	pool(ThreadPool::renderer_threads(VERTEX_THREADS)),
	assembler(physmem, &shader, &warnings, &pool),
	translator(physmem, &warnings)
{
	this->physmem = physmem;
	this->tiling = tiling;
	this->compare_mode = compare;
	command_buffer = VK_NULL_HANDLE;
	set_layout = VK_NULL_HANDLE;
	pipeline_layout = VK_NULL_HANDLE;
	raster_vs = VK_NULL_HANDLE;
	dummy = DeviceBuffer{VK_NULL_HANDLE, VK_NULL_HANDLE, 0};
	recording = false;
	watch_stop = false;
	unsubmitted_draws = 0;
	unsubmitted_pixels = 0;
	init();
	reset();
}

GPUVulkanRenderer::~GPUVulkanRenderer() {
	destroy();
}

void GPUVulkanRenderer::init() {
	vk.init("Wii U Firmware Emulator");
	VkDevice device = vk.device;

	// Draw data and surfaces (GPUShaderTranslator::Binding)
	VkDescriptorSetLayoutBinding bindings[Translator::BINDING_COUNT] = {};
	for (uint32_t i = 0; i < Translator::BINDING_COUNT; i++) {
		bindings[i].binding = i;
		bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
		bindings[i].descriptorCount = 1;
		bindings[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
		if (i == Translator::BINDING_DATA) bindings[i].stageFlags |= VK_SHADER_STAGE_VERTEX_BIT;
	}
	VkDescriptorSetLayoutCreateInfo layout_info = {};
	layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
	layout_info.bindingCount = Translator::BINDING_COUNT;
	layout_info.pBindings = bindings;
	VulkanDevice::check(vk.vkCreateDescriptorSetLayout(device, &layout_info, nullptr, &set_layout), "vkCreateDescriptorSetLayout");

	VkPipelineLayoutCreateInfo pipeline_layout_info = {};
	pipeline_layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
	pipeline_layout_info.setLayoutCount = 1;
	pipeline_layout_info.pSetLayouts = &set_layout;
	VkPushConstantRange constants = {VK_SHADER_STAGE_COMPUTE_BIT, 0, 4}; // decoder: the start of the region
	pipeline_layout_info.pushConstantRangeCount = 1;
	pipeline_layout_info.pPushConstantRanges = &constants;
	VulkanDevice::check(vk.vkCreatePipelineLayout(device, &pipeline_layout_info, nullptr, &pipeline_layout), "vkCreatePipelineLayout");

	for (size_t i = 0; i < MAX_BATCHES; i++) {
		std::unique_ptr<Batch> created(new Batch());
		create_batch(created.get());
		free_batches.push_back(std::move(created));
	}
	batch = std::move(free_batches.back());
	free_batches.pop_back();
	watcher = std::thread(&GPUVulkanRenderer::watch, this);

	std::vector<uint32_t> code;
	translator.raster_vertex_shader(&code);
	VkShaderModuleCreateInfo module_info = {};
	module_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
	module_info.codeSize = code.size() * 4;
	module_info.pCode = code.data();
	VulkanDevice::check(vk.vkCreateShaderModule(device, &module_info, nullptr, &raster_vs), "vkCreateShaderModule");

	create_buffer(&dummy, 256);

	init_srgb_tables();
	translator.host_fma = test_fma();
	if (!translator.host_fma) Logger::warning("GPU Vulkan renderer: the host GPU does not fuse Fma(), using slower code");
}

void GPUVulkanRenderer::create_batch(Batch *b) {
	VkDevice device = vk.device;
	VkCommandPoolCreateInfo pool_info = {};
	pool_info.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
	pool_info.queueFamilyIndex = vk.queue_family;
	VulkanDevice::check(vk.vkCreateCommandPool(device, &pool_info, nullptr, &b->command_pool), "vkCreateCommandPool");

	VkFenceCreateInfo fence_info = {};
	fence_info.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
	VulkanDevice::check(vk.vkCreateFence(device, &fence_info, nullptr, &b->fence), "vkCreateFence");

	VkDescriptorPoolSize sizes[1] = {};
	sizes[0].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
	sizes[0].descriptorCount = MAX_SETS * Translator::BINDING_COUNT;
	VkDescriptorPoolCreateInfo descriptor_pool_info = {};
	descriptor_pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
	descriptor_pool_info.maxSets = MAX_SETS;
	descriptor_pool_info.poolSizeCount = 1;
	descriptor_pool_info.pPoolSizes = sizes;
	VulkanDevice::check(vk.vkCreateDescriptorPool(device, &descriptor_pool_info, nullptr, &b->descriptor_pool), "vkCreateDescriptorPool");

	b->query_pool = VK_NULL_HANDLE;
#if GPU_VULKAN_PROFILE
	VkQueryPoolCreateInfo query_info = {};
	query_info.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
	query_info.queryType = VK_QUERY_TYPE_TIMESTAMP;
	query_info.queryCount = MAX_SETS * 2;
	VulkanDevice::check(vk.vkCreateQueryPool(device, &query_info, nullptr, &b->query_pool), "vkCreateQueryPool");
#endif
	b->submitted = 0;
	b->descriptor_sets = 0;
	b->done = false;
}

void GPUVulkanRenderer::destroy_batch(Batch *b) {
	VkDevice device = vk.device;
	for (std::vector<HostBuffer> *buffers : {&b->uploads, &b->readbacks}) {
		for (HostBuffer &buffer : *buffers) {
			vk.vkDestroyBuffer(device, buffer.buffer, nullptr);
			vk.vkFreeMemory(device, buffer.memory, nullptr);
		}
	}
	for (DeviceBuffer &buffer : b->retired) destroy_buffer(&buffer);
	if (b->query_pool) vk.vkDestroyQueryPool(device, b->query_pool, nullptr);
	vk.vkDestroyDescriptorPool(device, b->descriptor_pool, nullptr);
	vk.vkDestroyFence(device, b->fence, nullptr);
	vk.vkDestroyCommandPool(device, b->command_pool, nullptr);
}

void GPUVulkanRenderer::destroy() {
	VkDevice device = vk.device;
	if (!device) return;
	{
		std::lock_guard<std::mutex> guard(watch_lock);
		watch_stop = true;
	}
	watch_wake.notify_all();
	if (watcher.joinable()) watcher.join();
	vk.vkDeviceWaitIdle(device);
	for (auto &surface : surfaces) destroy_surface(surface.get());
	surfaces.clear();
	clear_regions();
	for (auto &it : decoders) {
		if (!it.second.supported) continue;
		vk.vkDestroyPipeline(device, it.second.pipeline, nullptr);
		vk.vkDestroyShaderModule(device, it.second.module, nullptr);
		destroy_buffer(&it.second.table);
	}
	for (auto &it : programs) {
		vk.vkDestroyPipeline(device, it.second->pipeline, nullptr);
		vk.vkDestroyShaderModule(device, it.second->ps, nullptr);
	}
	vk.vkDestroyShaderModule(device, raster_vs, nullptr);
	if (batch) destroy_batch(batch.get());
	for (auto &b : free_batches) destroy_batch(b.get());
	for (auto &b : running) destroy_batch(b.get());
	destroy_buffer(&dummy);
	vk.vkDestroyPipelineLayout(device, pipeline_layout, nullptr);
	vk.vkDestroyDescriptorSetLayout(device, set_layout, nullptr);
}

void GPUVulkanRenderer::reset() {
	// The results of the current batch are lost, the fences before it retire
	end_batch();
	finish_all();
	for (auto &surface : surfaces) destroy_surface(surface.get());
	surfaces.clear();
	clear_regions();
	region_serial = 0;
	warnings.reset();
	textures.reset();
	shader.reset();
	for (auto &entry : texture_cache) destroy_buffer(&entry.second.buffer);
	texture_cache.clear();
	texture_cache_bytes = 0;
	texture_hits = 0;
	texture_misses = 0;
	draw_count = 0;
	log_budget = DRAW_LOG_LIMIT;
	flush_count = 0;
	compared = 0;
	zpass_total[0] = zpass_total[1] = 0;
	mismatched = 0;
	upload_time = 0;
	upload_count = 0;
	download_time = 0;
	profile_totals.clear();
	profile_wait = profile_write = profile_front = profile_texture = profile_draw = profile_compile = 0;
	profile_shade = 0;
	profile_vertices = profile_triangles = 0;
	profile_programs = 0;
	profile_bytes = 0;
	flush_cause = "command processor";
	profile_start = std::chrono::steady_clock::now();
}

void GPUVulkanRenderer::warn_once(uint32_t key, const std::string &message) {
	warnings.warn(key, message);
}

void GPUVulkanRenderer::log_draws(uint32_t count) {
	log_budget = count;
}

// The sRGB conversions of GPUTextureUnit for 8 bit components as tables for
// the shader: the decoded value of each code, and the smallest float that
// encodes to each code (found by bisection over the float bits; the curve
// rises monotonically)
void GPUVulkanRenderer::init_srgb_tables() {
	GPUTextureUnit::Element element;
	element.format = GPUTextureUnit::FMT_8;
	element.num_format = GPUTextureUnit::NUM_NORM;
	element.srgb = true;
	for (int i = 0; i < 4; i++) element.format_signed[i] = false;
	for (uint32_t v = 0; v < 256; v++) {
		uint8_t byte = v;
		uint32_t values[4];
		GPUTextureUnit::decode(element, &byte, values);
		srgb_decode[v] = values[0];
	}
	auto code = [&](uint32_t bits) {
		uint32_t values[4] = {bits, 0, 0, FLOAT_ONE};
		uint8_t data[4] = {0};
		GPUTextureUnit::encode(element, values, data);
		return (uint32_t)data[0];
	};
	srgb_encode[0] = 0;
	for (uint32_t k = 1; k < 256; k++) {
		uint32_t low = 0, high = FLOAT_ONE; // code(high) = 255
		while (low < high) {
			uint32_t mid = low + (high - low) / 2;
			if (code(mid) >= k) high = mid;
			else low = mid + 1;
		}
		srgb_encode[k] = low;
		if (k > 1 && srgb_encode[k] <= srgb_encode[k - 1]) {
			Logger::warning("GPU Vulkan renderer: sRGB encode table not monotonic at %i", k);
		}
	}
}


// Command buffer and memory

// GPUShaderTranslator::host_fma: with x from a buffer, so that nothing is
// computed at compile time, (1 + x)^2 - (1 + 2x) is x^2 if the operation
// rounds once, else 0
bool GPUVulkanRenderer::test_fma() {
	typedef SPIRVModule S;
	const float x[2] = {std::ldexp(1.0f, -12), std::ldexp(1.0f, -30)}; // for float and double

	SPIRVModule m;
	m.capability(1); // Shader
	m.capability(10); // Float64
	uint32_t t_void = m.type_void(), t_float = m.type_float(), t_double = m.type_double();
	uint32_t t_words = m.type_runtime_array(t_float);
	m.decorate(t_words, S::DECORATION_ARRAY_STRIDE, {4});
	uint32_t t_block = m.type_struct({t_words});
	m.decorate(t_block, S::DECORATION_BLOCK);
	m.member_decorate(t_block, 0, S::DECORATION_OFFSET, {0});
	uint32_t buffer = m.variable(m.type_pointer(S::STORAGE_BUFFER, t_block), S::STORAGE_BUFFER);
	m.decorate(buffer, S::DECORATION_DESCRIPTOR_SET, {0});
	m.decorate(buffer, S::DECORATION_BINDING, {0});
	uint32_t main = m.begin_function(t_void, m.type_function(t_void));
	for (uint32_t i = 0; i < 2; i++) {
		uint32_t type = i ? t_double : t_float;
		uint32_t one = i ? m.const_double(1) : m.const_float(1);
		uint32_t pointer = m.op(S::OpAccessChain, m.type_pointer(S::STORAGE_BUFFER, t_float),
			{buffer, m.const_uint(0), m.const_uint(i)});
		uint32_t value = m.op(S::OpLoad, t_float, {pointer});
		if (i) value = m.op(S::OpFConvert, type, {value});
		uint32_t a = m.op(S::OpFAdd, type, {one, value});
		uint32_t c = m.op(S::OpFNegate, type, {m.op(S::OpFAdd, type, {a, value})});
		uint32_t result = m.ext(S::GLSL_Fma, type, {a, a, c});
		if (i) result = m.op(S::OpFConvert, t_float, {result});
		m.op_void(S::OpStore, {pointer, result});
	}
	m.op_void(S::OpReturn, {});
	m.end_function();
	m.entry_point(S::MODEL_GLCOMPUTE, main, "main", {});
	m.execution_mode(main, S::MODE_LOCAL_SIZE, {1, 1, 1});
	std::vector<uint32_t> code = m.finish();

	VkShaderModuleCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
	info.codeSize = code.size() * 4;
	info.pCode = code.data();
	VkShaderModule module;
	VulkanDevice::check(vk.vkCreateShaderModule(vk.device, &info, nullptr, &module), "vkCreateShaderModule");
	VkComputePipelineCreateInfo pipeline_info = {};
	pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
	pipeline_info.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	pipeline_info.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
	pipeline_info.stage.module = module;
	pipeline_info.stage.pName = "main";
	pipeline_info.layout = pipeline_layout;
	VkPipeline pipeline;
	VulkanDevice::check(vk.vkCreateComputePipelines(vk.device, VK_NULL_HANDLE, 1, &pipeline_info, nullptr, &pipeline),
		"vkCreateComputePipelines");

	begin_batch();
	Allocation memory = allocate_upload(sizeof(x));
	memcpy(memory.data, x, sizeof(x));
	VkDescriptorSet set = allocate_set();
	VkDescriptorBufferInfo buffer_info = {memory.buffer, memory.offset, sizeof(x)};
	VkWriteDescriptorSet write = {};
	write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
	write.dstSet = set;
	write.descriptorCount = 1;
	write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
	write.pBufferInfo = &buffer_info;
	vk.vkUpdateDescriptorSets(vk.device, 1, &write, 0, nullptr);
	vk.vkCmdBindPipeline(command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
	vk.vkCmdBindDescriptorSets(command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_layout, 0, 1, &set, 0, nullptr);
	vk.vkCmdDispatch(command_buffer, 1, 1, 1);
	end_batch();
	finish_all();
	float result[2];
	memcpy(result, memory.data, sizeof(result));
	vk.vkDestroyPipeline(vk.device, pipeline, nullptr);
	vk.vkDestroyShaderModule(vk.device, module, nullptr);
	return result[0] == x[0] * x[0] && result[1] == x[1] * x[1];
}

void GPUVulkanRenderer::begin_batch() {
	if (recording) return;
	begin_commands();
	recording = true;
#if GPU_VULKAN_PROFILE
	vk.vkCmdResetQueryPool(command_buffer, batch->query_pool, 0, MAX_SETS * 2);
#endif
}

void GPUVulkanRenderer::begin_commands() {
	if (batch->submitted == batch->command_buffers.size()) {
		VkCommandBufferAllocateInfo info = {};
		info.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
		info.commandPool = batch->command_pool;
		info.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
		info.commandBufferCount = 1;
		VkCommandBuffer buffer;
		VulkanDevice::check(vk.vkAllocateCommandBuffers(vk.device, &info, &buffer), "vkAllocateCommandBuffers");
		batch->command_buffers.push_back(buffer);
	}
	command_buffer = batch->command_buffers[batch->submitted];
	VkCommandBufferBeginInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	info.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	VulkanDevice::check(vk.vkBeginCommandBuffer(command_buffer, &info), "vkBeginCommandBuffer");
	unsubmitted_draws = 0;
	unsubmitted_pixels = 0;
}

void GPUVulkanRenderer::submit(VkFence signal) {
	VulkanDevice::check(vk.vkEndCommandBuffer(command_buffer), "vkEndCommandBuffer");
	VkSubmitInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	info.commandBufferCount = 1;
	info.pCommandBuffers = &command_buffer;
	VulkanDevice::check(vk.vkQueueSubmit(vk.queue, 1, &info, signal), "vkQueueSubmit");
	batch->submitted++;
}

// The host GPU starts with the draws of the batch while the front end works
// on the next ones. The barriers before every command also order the command
// buffers, and the memory of the batch stays in use until finish_batch().
void GPUVulkanRenderer::submit_early(uint64_t pixels) {
	unsubmitted_draws++;
	unsubmitted_pixels += pixels;
	if (unsubmitted_draws < SUBMIT_DRAWS && unsubmitted_pixels < SUBMIT_PIXELS) return;
	submit(VK_NULL_HANDLE);
	begin_commands();
}

// Submits the rest of the batch. The next one is recorded at once, unless all
// others are still running.
void GPUVulkanRenderer::end_batch() {
	if (!recording) return;
	// The fence alone does not make the results visible to the CPU
	VkMemoryBarrier barrier = {};
	barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
	barrier.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT;
	barrier.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
	vk.vkCmdPipelineBarrier(command_buffer, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_HOST_BIT,
		0, 1, &barrier, 0, nullptr, 0, nullptr);
	submit(batch->fence);
	recording = false;
	{
		std::lock_guard<std::mutex> guard(watch_lock);
		watching.push_back(batch.get());
	}
	watch_wake.notify_one();
	running.push_back(std::move(batch));
	if (free_batches.empty()) finish_batch();
	batch = std::move(free_batches.back());
	free_batches.pop_back();
}

// Thread that waits for the running batches
void GPUVulkanRenderer::watch() {
	std::unique_lock<std::mutex> guard(watch_lock);
	while (true) {
		watch_wake.wait(guard, [this] { return watch_stop || !watching.empty(); });
		if (watch_stop) return;
		Batch *b = watching.front();
		watching.pop_front();
		guard.unlock();
		VulkanDevice::check(vk.vkWaitForFences(vk.device, 1, &b->fence, VK_TRUE, UINT64_MAX), "vkWaitForFences");
#if GPU_VULKAN_STRESS
		std::this_thread::sleep_for(std::chrono::milliseconds(++stress_count % 8));
#endif
		guard.lock();
		b->done = true;
		watch_done.notify_all();
		if (draws_done) {
			guard.unlock();
			draws_done();
			guard.lock();
		}
	}
}

bool GPUVulkanRenderer::batch_done(const Batch *b) {
	std::lock_guard<std::mutex> guard(watch_lock);
	return b->done;
}

// Waits for the oldest running batch, writes its results to memory and
// retires its fences
void GPUVulkanRenderer::finish_batch() {
	std::unique_ptr<Batch> b = std::move(running.front());
	auto wait_start = std::chrono::steady_clock::now();
	{
		std::unique_lock<std::mutex> guard(watch_lock);
		watch_done.wait(guard, [&b] { return b->done; });
		b->done = false;
	}
	running.pop_front();
	profile_wait += seconds_since(wait_start);
#if GPU_VULKAN_PROFILE
	profile_collect(b.get());
#endif
	// The occlusion counts of the draws, before their memory is used again
	for (const uint32_t *counter : b->zpass) {
		zpass_total[0] += counter[0];
		zpass_total[1] += counter[1];
	}
	b->zpass.clear();
	auto write_start = std::chrono::steady_clock::now();
	write_results(b.get());
	download_time += seconds_since(write_start);
	profile_write += seconds_since(write_start);
	b->results.clear();
	for (auto &retire : b->fences) retire();
	b->fences.clear();

	vk.vkResetFences(vk.device, 1, &b->fence);
	vk.vkResetCommandPool(vk.device, b->command_pool, 0);
	vk.vkResetDescriptorPool(vk.device, b->descriptor_pool, 0);
	b->submitted = 0;
	b->descriptor_sets = 0;
	for (HostBuffer &buffer : b->uploads) buffer.used = 0;
	for (HostBuffer &buffer : b->readbacks) buffer.used = 0;
	for (DeviceBuffer &buffer : b->retired) destroy_buffer(&buffer);
	b->retired.clear();
	free_batches.push_back(std::move(b));
}

void GPUVulkanRenderer::finish_all() {
	while (!running.empty()) finish_batch();
}

void GPUVulkanRenderer::poll() {
	while (!running.empty() && batch_done(running.front().get())) finish_batch();
}

// GPU_VULKAN_PROFILE: the commands between begin and end count for a shader
void GPUVulkanRenderer::profile_begin(uint32_t shader, uint64_t pixels) {
	if (!batch->query_pool) return;
	vk.vkCmdWriteTimestamp(command_buffer, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, batch->query_pool, batch->profile_entries.size() * 2);
	batch->profile_entries.push_back(ProfileEntry{shader, pixels});
}

void GPUVulkanRenderer::profile_end() {
	if (!batch->query_pool) return;
	vk.vkCmdWriteTimestamp(command_buffer, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, batch->query_pool, batch->profile_entries.size() * 2 - 1);
}

void GPUVulkanRenderer::profile_collect(Batch *b) {
	if (b->profile_entries.empty()) return;
	std::vector<uint64_t> times(b->profile_entries.size() * 2);
	VulkanDevice::check(vk.vkGetQueryPoolResults(vk.device, b->query_pool, 0, times.size(), times.size() * 8, times.data(), 8,
		VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT), "vkGetQueryPoolResults");
	for (size_t i = 0; i < b->profile_entries.size(); i++) {
		ProfileTotal &total = profile_totals[b->profile_entries[i].shader];
		total.time += (times[i * 2 + 1] - times[i * 2]) * (double)vk.properties.limits.timestampPeriod * 1e-9;
		total.pixels += b->profile_entries[i].pixels;
		total.draws++;
	}
	b->profile_entries.clear();
}

// The times since the last call, the most expensive shaders first
void GPUVulkanRenderer::profile_log() {
	std::vector<std::pair<uint32_t, ProfileTotal>> sorted(profile_totals.begin(), profile_totals.end());
	std::sort(sorted.begin(), sorted.end(), [](const std::pair<uint32_t, ProfileTotal> &a, const std::pair<uint32_t, ProfileTotal> &b) {
		return a.second.time > b.second.time;
	});
	double gpu = 0;
	for (auto &it : sorted) gpu += it.second.time;
	Logger::info("GPU profile: %i ms since the last, host GPU %i ms, CPU: wait %i ms, write back %i ms, front end %i ms, textures %i ms, draws %i ms",
		(int)(seconds_since(profile_start) * 1000), (int)(gpu * 1000), (int)(profile_wait * 1000), (int)(profile_write * 1000),
		(int)(profile_front * 1000), (int)(profile_texture * 1000), (int)(profile_draw * 1000));
	Logger::info("GPU profile: %i ms vertex shader, %i vertices, %i triangles", (int)(profile_shade * 1000),
		(int)profile_vertices, (int)profile_triangles);
	profile_shade = 0;
	profile_vertices = profile_triangles = 0;
	Logger::info("GPU profile: %i programs compiled in %i ms, %i MB read back", (int)profile_programs,
		(int)(profile_compile * 1000), (int)(profile_bytes >> 20));
	for (auto &it : profile_causes) Logger::info("GPU profile:   %i flushes: %s", (int)it.second, it.first.c_str());
	profile_causes.clear();
	profile_programs = 0;
	profile_bytes = 0;
	profile_compile = 0;
	for (size_t i = 0; i < sorted.size() && i < 12; i++) {
		const ProfileTotal &total = sorted[i].second;
		Logger::info("GPU profile:   ps 0x%08X: %i ms, %i draws, %i kpixels, %i ns per pixel", sorted[i].first,
			(int)(total.time * 1000), (int)total.draws, (int)(total.pixels / 1000),
			(int)(total.time * 1e9 / std::max<uint64_t>(total.pixels, 1)));
	}
	profile_totals.clear();
	profile_wait = profile_write = profile_front = profile_texture = profile_draw = 0;
	profile_start = std::chrono::steady_clock::now();
}

// Every command waits for all earlier ones (correct, not fast)
void GPUVulkanRenderer::barrier() {
	VkMemoryBarrier barrier = {};
	barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
	barrier.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT;
	barrier.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
	vk.vkCmdPipelineBarrier(command_buffer, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
		0, 1, &barrier, 0, nullptr, 0, nullptr);
}

GPUVulkanRenderer::Allocation GPUVulkanRenderer::allocate(std::vector<HostBuffer> &buffers, VkDeviceSize size, bool readback) {
	size = (size + ALIGNMENT - 1) & ~(ALIGNMENT - 1);
	for (HostBuffer &buffer : buffers) {
		if (buffer.used + size <= buffer.size) {
			Allocation allocation = {buffer.buffer, buffer.used, buffer.data + buffer.used};
			buffer.used += size;
			return allocation;
		}
	}

	HostBuffer buffer;
	buffer.size = std::max(size, HOST_BUFFER_SIZE);
	buffer.used = 0;
	VkBufferCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	info.size = buffer.size;
	info.usage = readback ? VK_BUFFER_USAGE_TRANSFER_DST_BIT :
		VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
	info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	VulkanDevice::check(vk.vkCreateBuffer(vk.device, &info, nullptr, &buffer.buffer), "vkCreateBuffer");

	VkMemoryRequirements requirements;
	vk.vkGetBufferMemoryRequirements(vk.device, buffer.buffer, &requirements);
	VkMemoryPropertyFlags flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
	int type = vk.memory_type(requirements.memoryTypeBits, flags | (readback ? VK_MEMORY_PROPERTY_HOST_CACHED_BIT : 0));
	if (type < 0) type = vk.memory_type(requirements.memoryTypeBits, flags);
	if (type < 0) runtime_error("Vulkan: no host visible memory");

	VkMemoryAllocateInfo alloc = {};
	alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
	alloc.allocationSize = requirements.size;
	alloc.memoryTypeIndex = type;
	VulkanDevice::check(vk.vkAllocateMemory(vk.device, &alloc, nullptr, &buffer.memory), "vkAllocateMemory");
	VulkanDevice::check(vk.vkBindBufferMemory(vk.device, buffer.buffer, buffer.memory, 0), "vkBindBufferMemory");
	void *data;
	VulkanDevice::check(vk.vkMapMemory(vk.device, buffer.memory, 0, buffer.size, 0, &data), "vkMapMemory");
	buffer.data = (uint8_t *)data;
	buffers.push_back(buffer);
	return allocate(buffers, size, readback);
}

GPUVulkanRenderer::Allocation GPUVulkanRenderer::allocate_upload(VkDeviceSize size) {
	return allocate(batch->uploads, size, false);
}

GPUVulkanRenderer::Allocation GPUVulkanRenderer::allocate_readback(VkDeviceSize size) {
	return allocate(batch->readbacks, size, true);
}


// Device local storage buffer, also a copy source and destination
void GPUVulkanRenderer::create_buffer(DeviceBuffer *buffer, VkDeviceSize size) {
	buffer->size = std::max<VkDeviceSize>((size + 3) & ~3, 4);
	VkBufferCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	info.size = buffer->size;
	info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
	info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	VulkanDevice::check(vk.vkCreateBuffer(vk.device, &info, nullptr, &buffer->buffer), "vkCreateBuffer");

	VkMemoryRequirements requirements;
	vk.vkGetBufferMemoryRequirements(vk.device, buffer->buffer, &requirements);
	int type = vk.memory_type(requirements.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
	if (type < 0) type = vk.memory_type(requirements.memoryTypeBits, 0);
	VkMemoryAllocateInfo alloc = {};
	alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
	alloc.allocationSize = requirements.size;
	alloc.memoryTypeIndex = type;
	VulkanDevice::check(vk.vkAllocateMemory(vk.device, &alloc, nullptr, &buffer->memory), "vkAllocateMemory");
	VulkanDevice::check(vk.vkBindBufferMemory(vk.device, buffer->buffer, buffer->memory, 0), "vkBindBufferMemory");
}

void GPUVulkanRenderer::destroy_buffer(DeviceBuffer *buffer) {
	vk.vkDestroyBuffer(vk.device, buffer->buffer, nullptr);
	vk.vkFreeMemory(vk.device, buffer->memory, nullptr);
	buffer->buffer = VK_NULL_HANDLE;
	buffer->memory = VK_NULL_HANDLE;
}

void GPUVulkanRenderer::upload_buffer(const DeviceBuffer &buffer, VkDeviceSize offset, const void *data, VkDeviceSize size) {
	Allocation staging = allocate_upload(size);
	memcpy(staging.data, data, size);
	begin_batch();
	barrier();
	VkBufferCopy copy = {staging.offset, offset, size};
	vk.vkCmdCopyBuffer(command_buffer, staging.buffer, buffer.buffer, 1, &copy);
}

void GPUVulkanRenderer::destroy_surface(Surface *surface) {
	destroy_buffer(&surface->offset_buffer);
}

void GPUVulkanRenderer::clear_regions() {
	for (auto &region : regions) destroy_buffer(&region->data);
	regions.clear();
	for (auto &it : region_textures) {
		destroy_buffer(&it.second.addresses);
		destroy_buffer(&it.second.buffer);
	}
	region_textures.clear();
	region_texture_bytes = 0;
}

VkDescriptorSet GPUVulkanRenderer::allocate_set() {
	VkDescriptorSet set;
	VkDescriptorSetAllocateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
	info.descriptorPool = batch->descriptor_pool;
	info.descriptorSetCount = 1;
	info.pSetLayouts = &set_layout;
	VulkanDevice::check(vk.vkAllocateDescriptorSets(vk.device, &info, &set), "vkAllocateDescriptorSets");
	batch->descriptor_sets++;
	return set;
}


// Surface cache

GPUVulkanRenderer::Surface *GPUVulkanRenderer::find_color(const GPURenderState::Target &target) {
	uint32_t samples = std::max<uint32_t>(target.samples, 1);
	for (auto &surface : surfaces) {
		Surface *s = surface.get();
		if (!s->depth && s->layout.base == target.base && s->layout.pitch == target.pitch &&
			s->layout.height == target.height && s->layout.bpp == target.bpp && s->layout.tile_mode == target.tile_mode &&
			s->samples == samples && s->slice == target.slice)
		{
			return use_surface(s);
		}
	}

	Surface *s = new Surface();
	s->depth = false;
	s->layout.base = target.base;
	s->layout.pitch = target.pitch;
	s->layout.height = target.height;
	s->layout.bpp = target.bpp;
	s->layout.tile_mode = target.tile_mode;
	s->layout.tile_type = GPUTiling::TILE_DISPLAYABLE;
	s->layout.samples = target.samples;
	s->slice = target.slice;
	s->format = target.format;
	s->endian = target.endian;
	s->element_bytes = target.bpp / 8;
	s->samples = samples;
	return add_surface(s);
}

GPUVulkanRenderer::Surface *GPUVulkanRenderer::find_depth(const GPURenderState::DepthBuffer &depth) {
	uint32_t samples = std::max<uint32_t>(depth.samples, 1);
	for (auto &surface : surfaces) {
		Surface *s = surface.get();
		if (s->depth && s->layout.base == depth.base && s->layout.pitch == depth.pitch &&
			s->layout.height == depth.height && s->layout.bpp == depth.bpp && s->layout.tile_mode == depth.tile_mode &&
			s->samples == samples && s->format == depth.format)
		{
			return use_surface(s);
		}
	}

	Surface *s = new Surface();
	s->depth = true;
	s->layout.base = depth.base;
	s->layout.pitch = depth.pitch;
	s->layout.height = depth.height;
	s->layout.bpp = depth.bpp;
	s->layout.tile_mode = depth.tile_mode;
	s->layout.tile_type = GPUTiling::TILE_DEPTH_SAMPLE_ORDER;
	s->layout.samples = depth.samples;
	s->slice = 0;
	s->format = depth.format;
	s->endian = 0;
	s->element_bytes = GPUDepthLayout::depth_bytes(depth.format);
	s->samples = samples;
	return add_surface(s);
}

// Computes the address of every element and sample once, like
// GPURenderer::write_target and GPURenderer::depth_test
GPUVulkanRenderer::Surface *GPUVulkanRenderer::add_surface(Surface *s) {
	uint32_t width = s->layout.pitch, height = s->layout.height;
	uint32_t per_sample = s->depth ? 2 : 1;
	std::vector<uint32_t> addresses((size_t)width * height * s->samples * per_sample);
	uint32_t addr_min = 0xFFFFFFFF, addr_max = 0;
	for (uint32_t y = 0; y < height; y++) {
		for (uint32_t x = 0; x < width; x++) {
			for (uint32_t sample = 0; sample < s->samples; sample++) {
				size_t index = (((size_t)y * width + x) * s->samples + sample) * per_sample;
				if (s->depth) {
					uint32_t depth, stencil;
					GPUDepthLayout::address(tiling, s->layout, s->format, x, y, sample, &depth, &stencil);
					addresses[index] = depth;
					addresses[index + 1] = stencil;
					addr_min = std::min(addr_min, depth);
					addr_max = std::max(addr_max, depth + s->element_bytes);
					if (stencil) {
						addr_min = std::min(addr_min, stencil);
						addr_max = std::max(addr_max, stencil + 1);
					}
				}
				else {
					uint32_t addr = tiling->address(s->layout, x, y, s->slice, sample);
					addresses[index] = addr;
					addr_min = std::min(addr_min, addr);
					addr_max = std::max(addr_max, addr + s->element_bytes);
				}
			}
		}
	}
	s->addr_min = addr_min & ~((uint32_t)ALIGNMENT - 1); // bound with this offset
	s->addr_max = (addr_max + 3) & ~3;
	s->offsets.resize(addresses.size());
	for (size_t i = 0; i < addresses.size(); i++) {
		bool none = s->depth && (i & 1) && !addresses[i];
		s->offsets[i] = none ? Translator::NO_STENCIL : addresses[i] - s->addr_min;
	}

	create_buffer(&s->offset_buffer, s->offsets.size() * 4);
	upload_buffer(s->offset_buffer, 0, s->offsets.data(), s->offsets.size() * 4);
	s->dirty = false;
	s->dirty_rect = GPURenderState::Scissor{0x4000, 0x4000, 0, 0};
	s->region = nullptr;
	s->last_flush = flush_count;
	surfaces.emplace_back(s);
	return use_surface(s);
}

GPUVulkanRenderer::Surface *GPUVulkanRenderer::use_surface(Surface *s) {
	s->last_flush = flush_count;
	if (!s->region) s->region = find_region(s->addr_min, s->addr_max);
	check_region(s->region);
	return s;
}

// The region that holds a range. Regions do not overlap: a new one takes in
// all regions that it touches.
GPUVulkanRenderer::Region *GPUVulkanRenderer::find_region(uint32_t start, uint32_t end) {
	Region *found = containing_region(start, end);
	if (found) return found;

	std::unique_ptr<Region> region(new Region());
	region->start = start & ~((uint32_t)ALIGNMENT - 1);
	region->end = (end + ALIGNMENT - 1) & ~((uint32_t)ALIGNMENT - 1);
	auto touches = [&](const std::unique_ptr<Region> &other) {
		return region->start < other->end && other->start < region->end;
	};
	if (std::any_of(regions.begin(), regions.end(), touches)) flush_for("new region"); // memory has their data, no batch uses them
	for (size_t i = 0; i < regions.size();) {
		if (!touches(regions[i])) {
			i++;
			continue;
		}
		Region *old = regions[i].get();
		region->start = std::min(region->start, old->start);
		region->end = std::max(region->end, old->end);
		for (auto &surface : surfaces) {
			if (surface->region == old) surface->region = region.get();
		}
		destroy_buffer(&old->data);
		regions.erase(regions.begin() + i);
	}
	create_buffer(&region->data, region->end - region->start);
	region->checked = false;
	region->serial = ++region_serial;
	regions.push_back(std::move(region));
	return regions.back().get();
}

GPUVulkanRenderer::Region *GPUVulkanRenderer::containing_region(uint32_t start, uint32_t end) {
	for (auto &region : regions) {
		if (region->start <= start && end <= region->end) return region.get();
	}
	return nullptr;
}

// Loads the region again if memory changed since the buffer matched it last
// (CPU writes, DMA, the software renderer in compare mode). Done once per
// flush or sync: in between only draws write the region.
void GPUVulkanRenderer::check_region(Region *region) {
	if (region->checked) return;

	auto start = std::chrono::steady_clock::now();
	size_t size = region->end - region->start;
	if (size != region->snapshot.size() || memcmp(physmem->hostPointer(region->start), region->snapshot.data(), size) != 0) {
		if (!region->dirty.empty() || unfinished(region)) {
			// Memory gets the results of the draws first, so that it has both
			for (auto &surface : surfaces) {
				if (surface->region == region) surface->last_flush = flush_count; // keeps the region
			}
			flush_for("region changed by the CPU");
		}
		std::vector<uint8_t> memory(size);
		physmem->read(region->start, memory.data(), memory.size());
		upload_buffer(region->data, 0, memory.data(), memory.size());
		region->snapshot.swap(memory);
		region->serial = ++region_serial;
		upload_count++;
	}
	region->checked = true;
	upload_time += seconds_since(start);
}

void GPUVulkanRenderer::mark_dirty(Region *region, uint32_t start, uint32_t end) {
	region->serial = ++region_serial;
	std::vector<std::pair<uint32_t, uint32_t>> ranges;
	for (const auto &range : region->dirty) {
		if (range.second < start || end < range.first) ranges.push_back(range);
		else {
			start = std::min(start, range.first);
			end = std::max(end, range.second);
		}
	}
	ranges.emplace_back(start, end);
	std::sort(ranges.begin(), ranges.end());
	region->dirty.swap(ranges);
}

// Compares the result with memory, which holds the results of the software
// renderer: the bytes of every element (and stencil byte) of the dirty
// rectangle
void GPUVulkanRenderer::compare(const Surface *s, const uint8_t *expected, const uint8_t *result) {
	const GPURenderState::Scissor &r = s->dirty_rect;
	uint32_t width = s->layout.pitch;
	uint32_t per_sample = s->depth ? 2 : 1;
	uint64_t total = 0, different = 0;
	int32_t first_x = -1, first_y = -1;
	uint32_t first_vk = 0, first_sw = 0;
	for (int32_t y = std::max(r.y0, 0); y < std::min<int32_t>(r.y1, s->layout.height); y++) {
		for (int32_t x = std::max(r.x0, 0); x < std::min<int32_t>(r.x1, width); x++) {
			for (uint32_t sample = 0; sample < s->samples; sample++) {
				size_t index = (((size_t)y * width + x) * s->samples + sample) * per_sample;
				uint32_t offset = s->offsets[index];
				bool same = memcmp(expected + offset, result + offset, s->element_bytes) == 0;
				if (s->depth && s->offsets[index + 1] != Translator::NO_STENCIL) {
					same &= expected[s->offsets[index + 1]] == result[s->offsets[index + 1]];
				}
				total++;
				if (same) continue;
				if (!different) {
					first_x = x;
					first_y = y;
					for (uint32_t i = 0; i < std::min(s->element_bytes, 4u); i++) {
						first_vk |= result[offset + i] << (i * 8);
						first_sw |= expected[offset + i] << (i * 8);
					}
				}
				different++;
			}
		}
	}

	compared++;
	if (different) {
		mismatched++;
		if (mismatched <= COMPARE_LOG_LIMIT) {
			Logger::warning(
				"GPU compare: flush %i, %s 0x%08X (%ix%i, format 0x%X): %i of %i elements differ, "
				"first at %i,%i: vulkan %08X software %08X",
				(int)flush_count, std::string(s->depth ? "depth buffer" : "color buffer"), s->layout.base,
				s->layout.pitch, s->layout.height, s->format, (int)different, (int)total,
				first_x, first_y, first_vk, first_sw
			);
		}
	}
	if (compared % 256 == 0 || (different && mismatched <= COMPARE_LOG_LIMIT)) {
		Logger::info("GPU compare: %i surfaces compared, %i identical, %i with differences",
			(int)compared, (int)(compared - mismatched), (int)mismatched);
	}
}

// Results that overlap a range that a draw reads from memory are written back
// (or compared) first
void GPUVulkanRenderer::flush_overlapping(uint32_t start, uint32_t end) {
	for (auto &region : regions) {
		for (const auto &range : region->dirty) {
			if (start < range.second && range.first < end) {
				flush_for("input overlaps");
				return;
			}
		}
	}
	wait_overlapping(start, end);
}

// The same for the results of the running batches
void GPUVulkanRenderer::wait_overlapping(uint32_t start, uint32_t end) {
	for (auto &b : running) {
		for (const Readback &result : b->results) {
			if (start < result.end && result.start < end) {
				finish_all();
				return;
			}
		}
	}
}

// Results of a running batch are missing in memory
bool GPUVulkanRenderer::unfinished(const Region *region) {
	for (auto &b : running) {
		for (const Readback &result : b->results) {
			if (result.region == region) return true;
		}
	}
	return false;
}

// The memory that the front end reads on the CPU: indices, and the buffers and
// textures of the vertex shader (resources from 160) and the fetch shader
// (from 320). Resources that the shaders do not use may cause a flush that is
// not needed. Shader programs and constant buffers are only checked against
// the batches before a fence, for PROGRAM_RANGE and CONSTANT_RANGE.
void GPUVulkanRenderer::flush_inputs(const uint32_t *regs, const Draw &draw) {
	if (!running.empty()) {
		for (uint32_t reg : {SQ_PGM_START_PS, SQ_PGM_START_VS, SQ_PGM_START_FS}) {
			uint32_t start = regs[reg / 4] << 8;
			wait_overlapping(start, start + PROGRAM_RANGE);
		}
		for (uint32_t i = 0; i < 16; i++) {
			for (uint32_t reg : {SQ_ALU_CONST_CACHE_PS_0, SQ_ALU_CONST_CACHE_VS_0}) {
				uint32_t start = regs[reg / 4 + i] << 8;
				if (start) wait_overlapping(start, start + CONSTANT_RANGE);
			}
		}
	}
	if (draw.indexed && !draw.immediate) {
		flush_overlapping(draw.index_addr, draw.index_addr + draw.count * (draw.index_type == 1 ? 4 : 2));
	}
	for (uint32_t i = 160; i < 336; i++) {
		const uint32_t *res = &regs[(SQ_TEX_RESOURCE_WORD0_0 + i * 0x1C) / 4];
		uint32_t type = res[6] >> 30;
		if (type == 3) flush_overlapping(res[0], res[0] + res[1] + 1); // buffer
		else if (type == 2) {
			GPUTextureUnit::Texture t;
			if (!GPUTextureUnit::parse_resource(res, &t)) continue;
			uint32_t size = texture_size(t);
			flush_overlapping(t.base, t.base + size);
			if (t.last_level > t.base_level) flush_overlapping(t.mip_base, t.mip_base + size);
		}
	}
}

// The draws after a sync see what the CPU wrote before it. The results stay
// in the regions.
void GPUVulkanRenderer::sync() {
	if (compare_mode) {
		flush();
		return;
	}
	for (auto &region : regions) region->checked = false;
}

void GPUVulkanRenderer::flush_for(const char *cause) {
	flush_cause = cause;
	flush();
}

void GPUVulkanRenderer::flush() {
	fence(nullptr);
	finish_all();
	if (!compare_mode) return;
	for (auto &surface : surfaces) {
		Surface *s = surface.get();
		if (!s->dirty) continue;
		std::vector<uint8_t> memory(s->addr_max - s->addr_min);
		physmem->read(s->addr_min, memory.data(), memory.size());
		compare(s, memory.data(), &s->region->snapshot[s->addr_min - s->region->start]);
		s->dirty = false;
		s->dirty_rect = GPURenderState::Scissor{0x4000, 0x4000, 0, 0};
	}
}

void GPUVulkanRenderer::fence(const std::function<void()> &retire) {
	const char *cause = flush_cause;
	flush_cause = "command processor";
	// Memory may change before the next batch
	for (auto &region : regions) region->checked = false;
	if (recording) {
		profile_causes[cause]++;
		for (auto &region : regions) {
			for (const auto &range : region->dirty) {
				if (batch->results.empty()) barrier();
				Readback readback;
				readback.region = region.get();
				readback.start = range.first;
				readback.end = range.second;
				readback.memory = allocate_readback(range.second - range.first);
				VkBufferCopy copy = {range.first - region->start, readback.memory.offset, range.second - range.first};
				vk.vkCmdCopyBuffer(command_buffer, region->data.buffer, readback.memory.buffer, 1, &copy);
				batch->results.push_back(readback);
				profile_bytes += range.second - range.first;
			}
			region->dirty.clear();
		}
		flush_count++;
		drop_unused();
		if (retire) batch->fences.push_back(retire);
		end_batch();
	}
	else if (retire) {
		if (running.empty()) retire();
		else running.back()->fences.push_back(retire);
	}
	poll();
}

// Writes back the bytes that the draws of a batch changed: the bytes that
// differ from the snapshot the region had before them, found in lines of 64
// bytes. In compare mode memory differs where the renderers differ: it is not
// written, and the region is loaded again at its next use.
void GPUVulkanRenderer::write_results(const Batch *b) {
	auto write_back = [&](uint32_t addr, uint8_t *snapshot, const uint8_t *result, size_t size) {
		for (size_t line = 0; line < size; line += 64) {
			size_t end = std::min<size_t>(line + 64, size);
			if (memcmp(&result[line], &snapshot[line], end - line) == 0) continue;
			for (size_t i = line; i < end && !compare_mode;) {
				if (result[i] == snapshot[i]) {
					i++;
					continue;
				}
				size_t start = i;
				while (i < end && result[i] != snapshot[i]) i++;
				physmem->write(addr + start, &result[start], i - start);
			}
			memcpy(&snapshot[line], &result[line], end - line);
		}
	};
	std::vector<std::pair<const Readback *, uint32_t>> blocks; // offset
	for (const Readback &readback : b->results) {
		for (uint32_t offset = 0; offset < readback.end - readback.start; offset += READBACK_BLOCK) {
			blocks.emplace_back(&readback, offset);
		}
	}
	std::atomic<size_t> next(0);
	auto task = [&](int) {
		for (size_t i = next++; i < blocks.size(); i = next++) {
			const Readback &readback = *blocks[i].first;
			uint32_t offset = blocks[i].second, addr = readback.start + offset;
			write_back(addr, &readback.region->snapshot[addr - readback.region->start], readback.memory.data + offset,
				std::min(READBACK_BLOCK, readback.end - addr));
		}
	};
	if (blocks.size() < 2) task(0);
	else pool.run_shared(task);
}

// Surfaces that were not used for a while are dropped, and the regions
// without surfaces whose results are in memory
void GPUVulkanRenderer::drop_unused() {
	for (size_t i = 0; i < surfaces.size();) {
		Surface *s = surfaces[i].get();
		if (flush_count - s->last_flush > SURFACE_LIFETIME) {
			batch->retired.push_back(s->offset_buffer);
			surfaces.erase(surfaces.begin() + i);
		}
		else i++;
	}
	for (size_t i = 0; i < regions.size();) {
		Region *region = regions[i].get();
		auto uses = [&](const std::unique_ptr<Surface> &surface) { return surface->region == region; };
		auto written = [&](const Readback &result) { return result.region == region; };
		if (std::none_of(surfaces.begin(), surfaces.end(), uses) && !unfinished(region) &&
			std::none_of(batch->results.begin(), batch->results.end(), written))
		{
			batch->retired.push_back(region->data);
			regions.erase(regions.begin() + i);
		}
		else i++;
	}
}


// Draw inputs

// What the shader code depends on, from the render state
void GPUVulkanRenderer::make_config(Translator::Config *config) {
	memset(config, 0, sizeof(*config));
	for (int i = 0; i < 8; i++) {
		const GPURenderState::Target &t = state.targets[i];
		if (!t.enabled) continue;
		Translator::TargetConfig &c = config->targets[i];
		c.enabled = 1;
		c.format = t.format;
		c.number_type = t.number_type;
		c.comp_swap = t.comp_swap;
		c.endian = t.endian;
		c.bpp = t.bpp;
		c.mask = t.mask;
		c.blend = t.blend;
		c.blend_control = t.blend ? t.blend_control : 0;
		c.rop3 = t.rop3;
		c.srgb = t.srgb;
	}
	const GPURenderState::DepthBuffer &d = state.depth;
	if (d.enabled) {
		config->depth_enabled = 1;
		config->depth_format = d.format;
		config->depth_test = d.test;
		config->depth_write = d.write;
		config->depth_func = d.func;
		config->depth_clear = d.clear;
		config->depth_clamp = d.clamp;
		config->depth_copy = d.copy;
		config->shader_z = d.shader_z;
		config->stencil = d.stencil;
		config->stencil_clear = d.stencil_clear;
		config->backface = d.backface;
		for (int f = 0; f < 2; f++) {
			config->stencil_func[f] = d.face[f].func;
			config->stencil_fail[f] = d.face[f].fail;
			config->stencil_zpass[f] = d.face[f].zpass;
			config->stencil_zfail[f] = d.face[f].zfail;
		}
	}
	config->samples = std::max<uint32_t>(state.samples, 1);
	config->special_op = state.special_op;
	config->alpha_test = state.alpha_test;
	config->alpha_func = state.alpha_test ? state.alpha_func : 0;
	config->alpha_to_mask = state.alpha_to_mask;
	config->alpha_to_mask_round = state.alpha_to_mask && state.alpha_to_mask_round;
	config->ps_position = state.ps_position;
	config->ps_position_gpr = state.ps_position ? state.ps_position_gpr : 0;
	config->ps_face = state.ps_face;
	if (state.ps_face) {
		config->ps_face_gpr = state.ps_face_gpr;
		config->ps_face_chan = state.ps_face_chan;
		config->ps_face_all_bits = state.ps_face_all_bits;
	}
	config->zpass = state.zpass_counts;
	config->ps_input_count = state.ps_input_count;
	for (uint32_t i = 0; i < state.ps_input_count; i++) config->ps_input_cntl[i] = state.ps_input_cntl[i];
}

GPUVulkanRenderer::Program *GPUVulkanRenderer::program(const uint32_t *regs, const Translator::Config &config) {
	uint32_t key_words[1 + (sizeof(Translator::Config) + 3) / 4] = {regs[SQ_PGM_START_PS / 4]};
	memcpy(&key_words[1], &config, sizeof(config));
	uint64_t key = hash_words(key_words, sizeof(key_words) / 4);

	auto range = programs.equal_range(key);
	for (auto it = range.first; it != range.second; ++it) {
		if (memcmp(&config, &it->second->config, sizeof(config)) == 0 && translator.matches(it->second->code, regs)) {
			return it->second.get();
		}
	}

	auto compile_start = std::chrono::steady_clock::now();
	std::unique_ptr<Program> program(new Program());
	program->config = config;
	translator.translate(regs, config, &program->code);
	Logger::info("GPU Vulkan renderer: translated ps 0x%08X (%i words of SPIR-V)",
		regs[SQ_PGM_START_PS / 4] << 8, (int)program->code.ps.size());

#if GPU_SPIRV_DUMP
	FileUtils::save(StringUtils::format("gpu_spirv/%i_ps.spv", (int)programs.size()),
		Buffer(program->code.ps.data(), program->code.ps.size() * 4, Buffer::CreateCopy));
#endif

	VkShaderModuleCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
	info.codeSize = program->code.ps.size() * 4;
	info.pCode = program->code.ps.data();
	VulkanDevice::check(vk.vkCreateShaderModule(vk.device, &info, nullptr, &program->ps), "vkCreateShaderModule");

	// No attachments: the fragment shader writes the surfaces itself
	VkPipelineShaderStageCreateInfo stages[2] = {};
	stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
	stages[0].module = raster_vs;
	stages[0].pName = "main";
	stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
	stages[1].module = program->ps;
	stages[1].pName = "main";

	VkPipelineVertexInputStateCreateInfo vertex_input = {};
	vertex_input.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
	VkPipelineInputAssemblyStateCreateInfo input_assembly = {};
	input_assembly.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
	input_assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
	VkPipelineViewportStateCreateInfo viewport = {};
	viewport.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
	viewport.viewportCount = 1;
	viewport.scissorCount = 1;
	VkPipelineRasterizationStateCreateInfo raster = {};
	raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
	raster.polygonMode = VK_POLYGON_MODE_FILL;
	raster.cullMode = VK_CULL_MODE_NONE;
	raster.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
	raster.lineWidth = 1.0f;
	VkPipelineMultisampleStateCreateInfo multisample = {};
	multisample.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
	multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
	VkPipelineColorBlendStateCreateInfo blend = {};
	blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
	VkDynamicState dynamic_states[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
	VkPipelineDynamicStateCreateInfo dynamic = {};
	dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
	dynamic.dynamicStateCount = 2;
	dynamic.pDynamicStates = dynamic_states;
	VkPipelineRenderingCreateInfo rendering = {};
	rendering.sType = VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO;

	VkGraphicsPipelineCreateInfo pipeline_info = {};
	pipeline_info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
	pipeline_info.pNext = &rendering;
	pipeline_info.stageCount = 2;
	pipeline_info.pStages = stages;
	pipeline_info.pVertexInputState = &vertex_input;
	pipeline_info.pInputAssemblyState = &input_assembly;
	pipeline_info.pViewportState = &viewport;
	pipeline_info.pRasterizationState = &raster;
	pipeline_info.pMultisampleState = &multisample;
	pipeline_info.pColorBlendState = &blend;
	pipeline_info.pDynamicState = &dynamic;
	pipeline_info.layout = pipeline_layout;
	VulkanDevice::check(vk.vkCreateGraphicsPipelines(vk.device, VK_NULL_HANDLE, 1, &pipeline_info, nullptr, &program->pipeline),
		"vkCreateGraphicsPipelines");

	profile_compile += seconds_since(compile_start);
	profile_programs++;
	Program *result = program.get();
	programs.emplace(key, std::move(program));
	return result;
}

// Triangle record (GPUShaderTranslator::Record) of a setup
void GPUVulkanRenderer::write_record(uint32_t *words, const GPUPrimitiveAssembler::Setup &setup) {
	uint32_t flags = 0;
	for (int i = 0; i < 3; i++) {
		const GPUPrimitiveAssembler::Setup::Edge &edge = setup.edges[i];
		int64_t values[3] = {edge.a, edge.b, edge.c};
		for (int k = 0; k < 3; k++) {
			words[Translator::TR_EDGES + i * 6 + k * 2] = (uint32_t)values[k];
			words[Translator::TR_EDGES + i * 6 + k * 2 + 1] = (uint32_t)((uint64_t)values[k] >> 32);
		}
		if (edge.inclusive) flags |= 1 << i;
	}
	if (setup.front) flags |= 8;
	if (setup.affine) flags |= 16;
	words[Translator::TR_FLAGS] = flags;
	words[Translator::TR_AREA] = (uint32_t)setup.fixed_area;
	words[Translator::TR_AREA + 1] = (uint32_t)((uint64_t)setup.fixed_area >> 32);
	words[Translator::TR_Z_OFFSET] = as_bits(setup.z_offset);
	words[Translator::TR_BOX] = setup.x0;
	words[Translator::TR_BOX + 1] = setup.y0;
	words[Translator::TR_BOX + 2] = setup.x1;
	words[Translator::TR_BOX + 3] = setup.y1;
	words[Translator::TR_SCALE] = (uint32_t)setup.scale;
	words[Translator::TR_CENTER] = (uint32_t)setup.center;

	// Parameters by the semantic of each pixel shader input, like
	// GPURenderer::shade_pixel
	uint32_t defaults = 0;
	int params[32];
	for (uint32_t i = 0; i < state.ps_input_count; i++) {
		params[i] = state.vs_param(i, setup.v[0]->param_mask);
		if (params[i] < 0) defaults |= 1 << i;
	}
	words[Translator::TR_DEFAULT] = defaults;
	const GPUPrimitiveAssembler::Vertex *vertices[4] = {setup.v[0], setup.v[1], setup.v[2], setup.provoking};
	uint32_t size = Translator::TR_VERTEX_HEADER + 4 * state.ps_input_count;
	for (int k = 0; k < 4; k++) {
		uint32_t *out = &words[Translator::TR_VERTICES + k * size];
		out[0] = as_bits(vertices[k]->z);
		out[1] = as_bits(vertices[k]->inv_w);
		out[2] = out[3] = 0;
		for (uint32_t i = 0; i < state.ps_input_count; i++) {
			for (int c = 0; c < 4; c++) {
				out[Translator::TR_VERTEX_HEADER + i * 4 + c] = params[i] < 0 ? 0 : vertices[k]->param[params[i]].v[c];
			}
		}
	}
}


// The decoded texels of a texture resource, from the cache if the memory
// they were read from still holds the same bytes; nullptr if the resource is
// not a texture of a supported format
const GPUVulkanRenderer::CachedTexture *GPUVulkanRenderer::texels(const uint32_t *regs, uint32_t resource) {
	const uint32_t *res = &regs[(SQ_TEX_RESOURCE_WORD0_0 + resource * 0x1C) / 4];
	std::vector<uint32_t> key(res, res + 7);
	auto it = texture_cache.find(key);
	if (it != texture_cache.end()) {
		CachedTexture &entry = it->second;
		// A draw keeps what its first slot of a texture found, also if another
		// thread writes the texture now
		if (entry.last_use == draw_count) return &entry;
		uint32_t size = entry.range[1] - entry.range[0];
		if (!entry.device && (!size || memcmp(physmem->hostPointer(entry.range[0]), entry.snapshot.data(), size) == 0)) {
			entry.last_use = draw_count;
			texture_hits++;
			return &entry;
		}
		texture_cache_bytes -= entry.buffer.size + entry.snapshot.size();
		batch->retired.push_back(entry.buffer);
		texture_cache.erase(it);
	}
	texture_misses++;

	// Other threads (PPC, UVD) may write the texture while it is decoded. The
	// snapshot is from before that: then the next use sees that the memory
	// has changed.
	std::vector<uint8_t> before;
	uint64_t before_start = 0;
	GPUTextureUnit::Texture texture;
	if (GPUTextureUnit::parse_resource(res, &texture)) {
		uint64_t size = texture_size(texture), end = texture.base + size;
		before_start = texture.base;
		if (texture.last_level > texture.base_level) {
			before_start = std::min<uint64_t>(before_start, texture.mip_base);
			end = std::max<uint64_t>(end, texture.mip_base + size);
		}
		if (end - before_start <= SNAPSHOT_LIMIT && !touches_device(before_start, end)) {
			before.resize(end - before_start);
			if (!before.empty()) memcpy(before.data(), physmem->hostPointer(before_start), before.size());
		}
	}

	CachedTexture entry;
	if (!textures.read_texels(regs, resource, &entry.texels, &entry.levels, entry.range)) return nullptr;
	if (entry.range[1] <= entry.range[0]) entry.range[0] = entry.range[1] = 0;
	// Only plain memory can be compared: a texture in device memory is read
	// again at its next use
	entry.device = touches_device(entry.range[0], entry.range[1]);
	uint32_t size = entry.device ? 0 : entry.range[1] - entry.range[0];
	entry.snapshot.resize(size);
	if (size) {
		if (entry.range[0] >= before_start && entry.range[1] <= before_start + before.size()) {
			memcpy(entry.snapshot.data(), &before[entry.range[0] - before_start], size);
		}
		else {
			// The range was not known before: decode again after the copy
			memcpy(entry.snapshot.data(), physmem->hostPointer(entry.range[0]), size);
			textures.read_texels(regs, resource, &entry.texels, &entry.levels);
		}
	}
	entry.last_use = draw_count;

	create_buffer(&entry.buffer, entry.texels.size() * 4);
	if (!entry.texels.empty()) upload_buffer(entry.buffer, 0, entry.texels.data(), entry.texels.size() * 4);
	entry.texels = std::vector<uint32_t>(); // only the device copy is used

	// Least recently used entries out above the limit
	texture_cache_bytes += entry.buffer.size + entry.snapshot.size();
	while (texture_cache_bytes > TEXTURE_CACHE_LIMIT && !texture_cache.empty()) {
		auto oldest = texture_cache.begin();
		for (auto i = texture_cache.begin(); i != texture_cache.end(); i++) {
			if (i->second.last_use < oldest->second.last_use) oldest = i;
		}
		if (oldest->second.last_use == draw_count) break; // in use by this draw
		texture_cache_bytes -= oldest->second.buffer.size + oldest->second.snapshot.size();
		batch->retired.push_back(oldest->second.buffer);
		texture_cache.erase(oldest);
	}
	return &(texture_cache[key] = std::move(entry));
}

// The decoded texels of a texture that lies inside of a region, or nullptr:
// then the texture is read from memory
const GPUVulkanRenderer::RegionTexture *GPUVulkanRenderer::region_texels(const uint32_t *regs, uint32_t resource,
	const GPUTextureUnit::Texture &texture)
{
	// The exact range needs the address of every texel: only for textures that
	// start in a region
	uint32_t base = texture.base & ~((uint32_t)ALIGNMENT - 1);
	if (!containing_region(base, base + 1)) return nullptr;
	const Decoder &dec = decoder(texture);
	if (!dec.supported) return nullptr;

	const uint32_t *res = &regs[(SQ_TEX_RESOURCE_WORD0_0 + resource * 0x1C) / 4];
	std::vector<uint32_t> key(res, res + 7);
	auto it = region_textures.find(key);
	if (it == region_textures.end()) {
		RegionTexture entry;
		std::vector<uint32_t> addresses;
		if (!textures.texel_addresses(regs, resource, &addresses, &entry.levels) || addresses.empty()) return nullptr;
		entry.count = addresses.size();
		entry.range[0] = *std::min_element(addresses.begin(), addresses.end());
		entry.range[1] = *std::max_element(addresses.begin(), addresses.end()) +
			GPUTextureUnit::format_bits(texture.element.format) / 8;
		entry.serial = 0;
		entry.last_use = draw_count;
		if (!containing_region(entry.range[0], entry.range[1])) return nullptr;
		// Whole workgroups; nothing reads the texels behind the end
		addresses.resize((addresses.size() + DECODE_GROUP - 1) / DECODE_GROUP * DECODE_GROUP, entry.range[0]);
		create_buffer(&entry.addresses, addresses.size() * 4);
		upload_buffer(entry.addresses, 0, addresses.data(), addresses.size() * 4);
		create_buffer(&entry.buffer, addresses.size() * (GPUTextureUnit::filters_codes(texture.element) ? 8 : 4) * 4);
		region_texture_bytes += entry.addresses.size + entry.buffer.size;
		it = region_textures.emplace(key, entry).first;

		// Least recently used entries out above the limit
		while (region_texture_bytes > TEXTURE_CACHE_LIMIT) {
			auto oldest = region_textures.begin();
			for (auto i = region_textures.begin(); i != region_textures.end(); i++) {
				if (i->second.last_use < oldest->second.last_use) oldest = i;
			}
			if (oldest->second.last_use == draw_count) break; // in use by this draw
			region_texture_bytes -= oldest->second.addresses.size + oldest->second.buffer.size;
			batch->retired.push_back(oldest->second.addresses);
			batch->retired.push_back(oldest->second.buffer);
			region_textures.erase(oldest);
		}
	}
	RegionTexture &entry = it->second;
	entry.last_use = draw_count;
	uint32_t groups = (entry.count + DECODE_GROUP - 1) / DECODE_GROUP;
	if (groups > vk.properties.limits.maxComputeWorkGroupCount[0]) return nullptr;
	Region *region = containing_region(entry.range[0], entry.range[1]);
	if (!region) return nullptr;
	check_region(region);
	if (entry.serial == region->serial) return &entry;
	entry.serial = region->serial;

	begin_batch();
	VkDescriptorSet set = allocate_set();
	const DeviceBuffer *buffers[4] = {&region->data, &entry.addresses, &dec.table, &entry.buffer};
	VkDescriptorBufferInfo infos[4];
	VkWriteDescriptorSet writes[4] = {};
	for (uint32_t i = 0; i < 4; i++) {
		infos[i] = VkDescriptorBufferInfo{buffers[i]->buffer, 0, buffers[i]->size};
		writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
		writes[i].dstSet = set;
		writes[i].dstBinding = i;
		writes[i].descriptorCount = 1;
		writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
		writes[i].pBufferInfo = &infos[i];
	}
	vk.vkUpdateDescriptorSets(vk.device, 4, writes, 0, nullptr);
	barrier();
	vk.vkCmdBindPipeline(command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, dec.pipeline);
	vk.vkCmdBindDescriptorSets(command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_layout, 0, 1, &set, 0, nullptr);
	vk.vkCmdPushConstants(command_buffer, pipeline_layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &region->start);
	profile_begin(0, entry.count);
	vk.vkCmdDispatch(command_buffer, groups, 1, 1);
	profile_end();
	return &entry;
}

// The compute shader for the element format of a texture. It looks up the
// result of GPUTextureUnit::decode_texel for every component of up to 16 bits
// in a table, so it gives the same bits as read_texels. Not supported (then
// decoded on the CPU): block compressed formats, normalized and scaled
// components above 16 bits, elements of 24, 48 and 96 bits, X24_8_32_FLOAT.
const GPUVulkanRenderer::Decoder &GPUVulkanRenderer::decoder(const GPUTextureUnit::Texture &texture) {
	typedef SPIRVModule S;
	const GPUTextureUnit::Element &element = texture.element;
	std::vector<uint32_t> key = {element.format, element.num_format, element.srgb, texture.endian};
	for (int i = 0; i < 4; i++) key.push_back(element.format_signed[i]);
	auto it = decoders.find(key);
	if (it != decoders.end()) return it->second;
	Decoder &dec = decoders[key];
	dec.supported = false;

	uint32_t bits[4];
	bool is_float;
	uint32_t bytes = GPUTextureUnit::format_bits(element.format) / 8;
	if (element.format == GPUTextureUnit::FMT_X24_8_32_FLOAT || !bytes || (bytes & (bytes - 1)) ||
		!GPUTextureUnit::format_components(element.format, bits, &is_float)) return dec;
	for (int i = 0; i < 4; i++) {
		if (bits[i] > 16 && !is_float && element.num_format != GPUTextureUnit::NUM_INT) return dec;
	}
	bool codes = GPUTextureUnit::filters_codes(element);
	GPUTextureUnit::Element integer = element;
	integer.num_format = GPUTextureUnit::NUM_INT;

	// Value and integer code of every code of a component. Components that are
	// not in the format have the same value in every element.
	std::vector<uint32_t> table;
	uint32_t base[4] = {0}, position[4] = {0};
	uint32_t fixed[4], fixed_codes[4] = {0};
	uint8_t zero[16] = {0};
	GPUTextureUnit::decode_texel(element, zero, fixed);
	if (codes) GPUTextureUnit::decode_texel(integer, zero, fixed_codes);
	uint32_t pos = 0;
	for (int i = 0; i < 4; i++) {
		position[i] = pos;
		pos += bits[i];
		if (!bits[i] || bits[i] > 16) continue;
		base[i] = table.size();
		for (uint32_t v = 0; v < 1u << bits[i]; v++) {
			uint8_t data[16] = {0};
			uint32_t word = v << (position[i] % 32); // no component crosses a dword
			for (int b = 0; b < 4; b++) data[position[i] / 32 * 4 + b] = word >> (b * 8);
			uint32_t values[4], ints[4] = {0};
			GPUTextureUnit::decode_texel(element, data, values);
			if (codes) GPUTextureUnit::decode_texel(integer, data, ints);
			table.push_back(values[i]);
			table.push_back(ints[i]);
		}
	}
	if (table.empty()) table.push_back(0);

	// Bindings: 0 = region, 1 = addresses, 2 = table, 3 = texels
	SPIRVModule m;
	m.capability(1); // Shader
	uint32_t t_void = m.type_void(), t_uint = m.type_uint();
	uint32_t t_pointer = m.type_pointer(S::STORAGE_BUFFER, t_uint);
	uint32_t t_words = m.type_runtime_array(t_uint);
	m.decorate(t_words, S::DECORATION_ARRAY_STRIDE, {4});
	uint32_t t_block = m.type_struct({t_words});
	m.decorate(t_block, S::DECORATION_BLOCK);
	m.member_decorate(t_block, 0, S::DECORATION_OFFSET, {0});
	uint32_t buffers[4];
	for (uint32_t i = 0; i < 4; i++) {
		buffers[i] = m.variable(m.type_pointer(S::STORAGE_BUFFER, t_block), S::STORAGE_BUFFER);
		m.decorate(buffers[i], S::DECORATION_DESCRIPTOR_SET, {0});
		m.decorate(buffers[i], S::DECORATION_BINDING, {i});
	}
	uint32_t t_constants = m.type_struct_new({t_uint});
	m.decorate(t_constants, S::DECORATION_BLOCK);
	m.member_decorate(t_constants, 0, S::DECORATION_OFFSET, {0});
	uint32_t v_constants = m.variable(m.type_pointer(S::STORAGE_PUSH_CONSTANT, t_constants), S::STORAGE_PUSH_CONSTANT);
	uint32_t t_uvec3 = m.type_vector(t_uint, 3);
	uint32_t v_id = m.variable(m.type_pointer(S::STORAGE_INPUT, t_uvec3), S::STORAGE_INPUT);
	m.decorate(v_id, S::DECORATION_BUILTIN, {S::BUILTIN_GLOBAL_INVOCATION_ID});

	auto c = [&](uint32_t value) { return m.const_uint(value); };
	auto op = [&](uint32_t opcode, uint32_t a, uint32_t b) { return m.op(opcode, t_uint, {a, b}); };
	auto pointer = [&](uint32_t buffer, uint32_t index) {
		return m.op(S::OpAccessChain, t_pointer, {buffers[buffer], c(0), index});
	};
	auto read = [&](uint32_t buffer, uint32_t index) { return m.op(S::OpLoad, t_uint, {pointer(buffer, index)}); };

	uint32_t main = m.begin_function(t_void, m.type_function(t_void));
	uint32_t index = m.op(S::OpCompositeExtract, t_uint, {m.op(S::OpLoad, t_uvec3, {v_id}), 0});
	uint32_t region_start = m.op(S::OpLoad, t_uint, {m.op(S::OpAccessChain, m.type_pointer(S::STORAGE_PUSH_CONSTANT, t_uint),
		{v_constants, c(0)})});
	uint32_t addr = op(S::OpISub, read(1, index), region_start);
	uint32_t word_count = std::max(bytes / 4, 1u);
	uint32_t words[4] = {0};
	for (uint32_t i = 0; i < word_count; i++) {
		words[i] = read(0, op(S::OpIAdd, op(S::OpShiftRightLogical, addr, c(2)), c(i)));
	}
	if (bytes < 4) {
		uint32_t shift = op(S::OpShiftLeftLogical, op(S::OpBitwiseAnd, addr, c(3)), c(3));
		words[0] = op(S::OpBitwiseAnd, op(S::OpShiftRightLogical, words[0], shift), c((1u << (bytes * 8)) - 1));
	}
	// Endian swap: 8 in 16, 32 or 64 bits, if the element is as large
	uint32_t unit = texture.endian == 1 ? 2 : texture.endian == 2 ? 4 : texture.endian == 3 ? 8 : 1;
	if (unit > 1 && bytes >= unit) {
		for (uint32_t i = 0; i < word_count; i++) {
			uint32_t w = words[i];
			w = op(S::OpBitwiseOr, op(S::OpBitwiseAnd, op(S::OpShiftRightLogical, w, c(8)), c(0x00FF00FF)),
				op(S::OpShiftLeftLogical, op(S::OpBitwiseAnd, w, c(0x00FF00FF)), c(8)));
			if (unit > 2) w = op(S::OpBitwiseOr, op(S::OpShiftRightLogical, w, c(16)), op(S::OpShiftLeftLogical, w, c(16)));
			words[i] = w;
		}
		if (unit == 8) {
			for (uint32_t i = 0; i + 1 < word_count; i += 2) std::swap(words[i], words[i + 1]);
		}
	}
	uint32_t out = op(S::OpIMul, index, c(codes ? 8 : 4));
	for (uint32_t i = 0; i < 4; i++) {
		uint32_t value = c(fixed[i]), code = c(fixed_codes[i]);
		if (bits[i]) {
			uint32_t raw = words[position[i] / 32];
			if (bits[i] < 32) {
				raw = op(S::OpBitwiseAnd, op(S::OpShiftRightLogical, raw, c(position[i] % 32)), c((1u << bits[i]) - 1));
			}
			if (bits[i] <= 16) {
				uint32_t entry = op(S::OpIAdd, c(base[i]), op(S::OpShiftLeftLogical, raw, c(1)));
				value = read(2, entry);
				if (codes) code = read(2, op(S::OpIAdd, entry, c(1)));
			}
			else if (bits[i] < 32 && element.format_signed[i]) {
				uint32_t up = c(32 - bits[i]);
				value = op(S::OpShiftRightArithmetic, op(S::OpShiftLeftLogical, raw, up), up);
			}
			else value = raw;
		}
		m.op_void(S::OpStore, {pointer(3, op(S::OpIAdd, out, c(i))), value});
		if (codes) m.op_void(S::OpStore, {pointer(3, op(S::OpIAdd, out, c(4 + i))), code});
	}
	m.op_void(S::OpReturn, {});
	m.end_function();
	m.entry_point(S::MODEL_GLCOMPUTE, main, "main", {v_id});
	m.execution_mode(main, S::MODE_LOCAL_SIZE, {DECODE_GROUP, 1, 1});
	std::vector<uint32_t> code = m.finish();

#if GPU_SPIRV_DUMP
	FileUtils::save(StringUtils::format("gpu_spirv/decode_%i.spv", (int)decoders.size()),
		Buffer(code.data(), code.size() * 4, Buffer::CreateCopy));
#endif

	VkShaderModuleCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
	info.codeSize = code.size() * 4;
	info.pCode = code.data();
	VulkanDevice::check(vk.vkCreateShaderModule(vk.device, &info, nullptr, &dec.module), "vkCreateShaderModule");
	VkComputePipelineCreateInfo pipeline_info = {};
	pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
	pipeline_info.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	pipeline_info.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
	pipeline_info.stage.module = dec.module;
	pipeline_info.stage.pName = "main";
	pipeline_info.layout = pipeline_layout;
	VulkanDevice::check(vk.vkCreateComputePipelines(vk.device, VK_NULL_HANDLE, 1, &pipeline_info, nullptr, &dec.pipeline),
		"vkCreateComputePipelines");
	create_buffer(&dec.table, table.size() * 4);
	upload_buffer(dec.table, 0, table.data(), table.size() * 4);
	dec.supported = true;
	return dec;
}

void GPUVulkanRenderer::draw(const uint32_t *regs, const Draw &draw) {
	state.read(regs, warnings);
	draw_count++;
	bool logging = log_budget > 0;
	if (logging) log_budget--;
	if (draw_count % 1024 == 0) {
		Logger::info("GPU Vulkan renderer: %i draws, %i flushes, %i surface loads, %i ms uploads, %i ms flushes",
			(int)draw_count, (int)flush_count, (int)upload_count, (int)(upload_time * 1000), (int)(download_time * 1000));
#if GPU_VULKAN_PROFILE
		profile_log();
#endif
	}
	auto draw_start = std::chrono::steady_clock::now();

	// Like GPURenderer::draw_triangles
	bool any_target = state.depth.enabled && (state.depth.write || state.depth.stencil || state.depth.clear || state.depth.stencil_clear);
	for (int i = 0; i < 8; i++) any_target |= state.targets[i].enabled;
	any_target |= state.zpass_counts;
	if (!any_target || !draw.count) return;
	poll();
	if (batch->descriptor_sets + MAX_DRAW_SETS > MAX_SETS) {
		flush_cause = "descriptor sets";
		fence(nullptr);
	}
	flush_inputs(regs, draw);

	// The front end on the CPU: the triangle records of all instances, in
	// order
	if (!assembler.begin(regs, draw, &state)) return;
	uint32_t record_size = Translator::record_size(state.ps_input_count);
	std::vector<uint32_t> records;
	uint32_t count = 0;
	GPURenderState::Scissor box = {0x4000, 0x4000, 0, 0};
	int64_t scale = 0;
	for (uint32_t instance = 0; instance < std::max<uint32_t>(draw.instances, 1); instance++) {
		triangles.clear();
		auto shade_start = std::chrono::steady_clock::now();
		assembler.assemble(instance, triangles);
		profile_shade += seconds_since(shade_start);
		for (const GPUPrimitiveAssembler::Triangle &t : triangles) {
			GPUPrimitiveAssembler::Setup setup;
			if (!GPUPrimitiveAssembler::setup(state, t, &setup)) continue;
			records.resize((size_t)(count + 1) * record_size);
			write_record(&records[(size_t)count * record_size], setup);
			count++;
			box.x0 = std::min(box.x0, setup.x0);
			box.y0 = std::min(box.y0, setup.y0);
			box.x1 = std::max(box.x1, setup.x1);
			box.y1 = std::max(box.y1, setup.y1);
			scale = setup.scale;
		}
	}
	profile_front += seconds_since(draw_start);
	profile_triangles += count;
	profile_vertices += (uint64_t)draw.count * std::max<uint32_t>(draw.instances, 1);
	if (!count) return;
	if (box.x1 > (int32_t)VIEWPORT_SIZE || box.y1 > (int32_t)VIEWPORT_SIZE) {
		warn_once(0x10000000, "draw outside of the host viewport");
	}

	Translator::Config config;
	make_config(&config);
	Program *prog = program(regs, config);
	const Translator::Program &code = prog->code;

	// Inputs from memory: written back first if a dirty surface overlaps
	std::vector<VertexBuffer> buffers;
	for (uint32_t resource : code.buffers) {
		const uint32_t *res = &regs[(SQ_TEX_RESOURCE_WORD0_0 + resource * 0x1C) / 4];
		VertexBuffer buffer;
		buffer.base = res[0];
		buffer.size = res[1] + 1;
		buffer.stride = (res[2] >> 8) & 0x7FF;
		if (buffer.size > MAX_VERTEX_BUFFER) {
			warn_once(0x0A000000, StringUtils::format("vertex buffer of 0x%X bytes cut to 0x%X", buffer.size, MAX_VERTEX_BUFFER));
			buffer.size = MAX_VERTEX_BUFFER;
		}
		buffers.push_back(buffer);
		flush_overlapping(buffer.base, buffer.base + buffer.size);
	}

	// Surfaces
	Surface *colors[8] = {nullptr};
	for (int i = 0; i < 8; i++) {
		if (state.targets[i].enabled) colors[i] = find_color(state.targets[i]);
	}
	Surface *depth = state.depth.enabled ? find_depth(state.depth) : nullptr;

	// Textures: the texels of every level (the shader filters them like
	// GPUTextureUnit), decoded on the host GPU if they are inside of a region,
	// else on the CPU or from the texture cache
	auto texture_start = std::chrono::steady_clock::now();
	std::vector<BoundTexture> bound(code.textures.size());
	for (size_t i = 0; i < code.textures.size(); i++) {
		uint32_t resource = code.textures[i].resource;
		GPUTextureUnit::Texture t;
		if (GPUTextureUnit::parse_resource(&regs[(SQ_TEX_RESOURCE_WORD0_0 + resource * 0x1C) / 4], &t)) {
			const RegionTexture *texture = region_texels(regs, resource, t);
			if (texture) {
				bound[i].levels = &texture->levels;
				bound[i].buffer = &texture->buffer;
				continue;
			}
			uint32_t size = texture_size(t);
			flush_overlapping(t.base, t.base + size);
			if (t.last_level > t.base_level) flush_overlapping(t.mip_base, t.mip_base + size);
		}
		const CachedTexture *texture = texels(regs, resource);
		if (texture) {
			bound[i].levels = &texture->levels;
			bound[i].buffer = &texture->buffer;
		}
	}
	upload_time += seconds_since(texture_start);
	profile_texture += seconds_since(texture_start);
	begin_batch();

	// Draw data
	uint32_t kcache_dwords = code.kcache.size() * Translator::KCACHE_DWORDS;
	uint32_t size = (Translator::DD_HEADER_SIZE + kcache_dwords) * 4;
	std::vector<uint32_t> buffer_offsets;
	for (const VertexBuffer &buffer : buffers) {
		size = (size + 15) & ~15;
		buffer_offsets.push_back(size);
		size += buffer.size;
	}
	size = (size + 15) & ~15;
	uint32_t record_offset = size;
	size += records.size() * 4;

	Allocation data = allocate_upload(size);
	uint32_t *words = (uint32_t *)data.data;
	memset(words, 0, Translator::DD_HEADER_SIZE * 4);
	words[Translator::DD_PIXEL_CENTER] = as_bits(state.pixel_center);
	words[Translator::DD_ALPHA_REF] = as_bits(state.alpha_ref);
	words[Translator::DD_DEPTH_CLEAR] = as_bits(state.depth.clear_value);
	words[Translator::DD_BOOL_PS] = regs[SQ_BOOL_CONST_0 / 4];
	words[Translator::DD_ZMIN] = as_bits(state.depth.zmin);
	words[Translator::DD_ZMAX] = as_bits(state.depth.zmax);
	words[Translator::DD_STENCIL_CLEAR] = state.depth.stencil_clear_value;
	words[Translator::DD_A2M_OFFSETS] = state.alpha_to_mask_offsets;
	for (int f = 0; f < 2; f++) {
		words[Translator::DD_STENCIL + f * 3] = state.depth.face[f].ref & 0xFF;
		words[Translator::DD_STENCIL + f * 3 + 1] = state.depth.face[f].mask & 0xFF;
		words[Translator::DD_STENCIL + f * 3 + 2] = state.depth.face[f].write_mask & 0xFF;
	}
	for (int q = 0; q < 4; q++) words[Translator::DD_AA_MASK + q] = state.aa_mask[q];
	// MSAA sample positions on the grid of the setup, like
	// GPURenderer::rasterize_triangle
	if (state.samples > 1) {
		if (scale % 16) warn_once(0x0D000000, "MSAA sample positions not on the subpixel grid");
		for (uint32_t s = 0; s < state.samples && s < 8; s++) {
			words[Translator::DD_SAMPLE_D + s * 2] = (uint32_t)(int32_t)(state.sample_x[s] * scale / 16);
			words[Translator::DD_SAMPLE_D + s * 2 + 1] = (uint32_t)(int32_t)(state.sample_y[s] * scale / 16);
		}
	}
	for (int i = 0; i < 4; i++) words[Translator::DD_BLEND_CONSTANT + i] = regs[CB_BLEND_RED / 4 + i];
	words[Translator::DD_TRIANGLES] = record_offset / 4;
	words[Translator::DD_RECORD_SIZE] = record_size;
	for (int i = 0; i < 8; i++) {
		if (!colors[i]) continue;
		words[Translator::DD_TARGETS + i * 4] = colors[i]->layout.pitch;
		words[Translator::DD_TARGETS + i * 4 + 1] = colors[i]->layout.height;
		words[Translator::DD_TARGETS + i * 4 + 2] = colors[i]->samples;
	}
	if (depth) {
		words[Translator::DD_DEPTH_INFO] = depth->layout.pitch;
		words[Translator::DD_DEPTH_INFO + 1] = depth->layout.height;
		words[Translator::DD_DEPTH_INFO + 2] = depth->samples;
	}
	for (size_t i = 0; i < buffers.size(); i++) {
		words[Translator::DD_BUFFERS + i * 4] = buffer_offsets[i];
		words[Translator::DD_BUFFERS + i * 4 + 1] = buffers[i].size;
		words[Translator::DD_BUFFERS + i * 4 + 2] = buffers[i].stride;
		physmem->read(buffers[i].base, data.data + buffer_offsets[i], buffers[i].size);
	}
	for (size_t i = 0; i < bound.size(); i++) {
		uint32_t *info = &words[Translator::DD_TEXTURES + i * Translator::TD_SIZE];
		GPUTextureUnit::Texture t;
		const uint32_t *res = &regs[(SQ_TEX_RESOURCE_WORD0_0 + code.textures[i].resource * 0x1C) / 4];
		if (!GPUTextureUnit::parse_resource(res, &t)) continue;
		info[Translator::TD_WIDTH] = t.width;
		info[Translator::TD_HEIGHT] = t.height;
		info[Translator::TD_DEPTH] = t.depth;
		if (!bound[i].levels) continue;
		GPUTextureUnit::sampler_border(regs, code.textures[i].sampler, t.element, &info[Translator::TD_BORDER],
			&info[Translator::TD_BORDER_CODES]);
		for (size_t l = 0; l < bound[i].levels->size() && l < Translator::MAX_TEXTURE_LEVELS; l++) {
			const GPUTextureUnit::TexelLevel &level = (*bound[i].levels)[l];
			uint32_t *out = &info[Translator::TD_LEVELS + l * 4];
			out[0] = level.width;
			out[1] = level.height;
			out[2] = level.slices;
			out[3] = level.offset;
		}
	}
	memcpy(&words[Translator::DD_SRGB_DECODE], srgb_decode, sizeof(srgb_decode));
	memcpy(&words[Translator::DD_SRGB_ENCODE], srgb_encode, sizeof(srgb_encode));
	memcpy(&words[Translator::DD_CFILE], &regs[SQ_ALU_CONSTANT0_0 / 4], 512 * 16);

	// Constant cache windows, like GPUShader::exec_alu_clause
	for (size_t w = 0; w < code.kcache.size(); w++) {
		const Translator::KcacheWindows &windows = code.kcache[w];
		uint32_t *out = &words[Translator::DD_KCACHE + w * Translator::KCACHE_DWORDS];
		memset(out, 0, Translator::KCACHE_DWORDS * 4);
		uint32_t cache_base = windows.pixel ? SQ_ALU_CONST_CACHE_PS_0 : SQ_ALU_CONST_CACHE_VS_0;
		for (int k = 0; k < 2; k++) {
			if (!windows.mode[k]) continue;
			uint32_t buffer = regs[cache_base / 4 + windows.bank[k]] << 8;
			uint32_t constants = windows.mode[k] == 2 ? 32 : 16;
			physmem->read(buffer + windows.addr[k] * 16 * 4 * 4, &out[k * 128], constants * 16);
		}
	}
	memcpy(data.data + record_offset, records.data(), records.size() * 4);

	// Descriptors
	VkDescriptorSet set = allocate_set();
	VkDescriptorBufferInfo buffer_infos[Translator::BINDING_COUNT] = {};
	VkWriteDescriptorSet writes[Translator::BINDING_COUNT] = {};
	uint32_t write_count = 0;
	auto write_buffer = [&](uint32_t binding, VkBuffer buffer, VkDeviceSize offset, VkDeviceSize range) {
		buffer_infos[binding] = VkDescriptorBufferInfo{buffer, offset, range};
		VkWriteDescriptorSet &write = writes[write_count++];
		write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
		write.dstSet = set;
		write.dstBinding = binding;
		write.descriptorCount = 1;
		write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
		write.pBufferInfo = &buffer_infos[binding];
	};
	auto write_surface = [&](uint32_t binding, const Surface *s) {
		if (s) write_buffer(binding, s->region->data.buffer, s->addr_min - s->region->start, s->addr_max - s->addr_min);
		else write_buffer(binding, dummy.buffer, 0, dummy.size);
	};
	write_buffer(Translator::BINDING_DATA, data.buffer, data.offset, size);
	for (uint32_t i = 0; i < 8; i++) {
		const DeviceBuffer &offsets = colors[i] ? colors[i]->offset_buffer : dummy;
		write_surface(Translator::BINDING_COLOR + i, colors[i]);
		write_buffer(Translator::BINDING_COLOR_OFFSETS + i, offsets.buffer, 0, offsets.size);
	}
	for (uint32_t i = 0; i < 16; i++) {
		const DeviceBuffer &texels = i < bound.size() && bound[i].buffer ? *bound[i].buffer : dummy;
		write_buffer(Translator::BINDING_TEXELS + i, texels.buffer, 0, texels.size);
	}
	write_surface(Translator::BINDING_DEPTH, depth);
	write_buffer(Translator::BINDING_DEPTH_OFFSETS, depth ? depth->offset_buffer.buffer : dummy.buffer, 0,
		depth ? depth->offset_buffer.size : dummy.size);
	// The occlusion counts of the draw per render backend: two dwords of host memory, added to
	// zpass_total when the batch is done
	if (state.zpass_counts) {
		Allocation counter = allocate_upload(8);
		((uint32_t *)counter.data)[0] = ((uint32_t *)counter.data)[1] = 0;
		batch->zpass.push_back((const uint32_t *)counter.data);
		write_buffer(Translator::BINDING_COUNTERS, counter.buffer, counter.offset, 8);
	}
	else {
		write_buffer(Translator::BINDING_COUNTERS, dummy.buffer, 0, dummy.size);
	}
	vk.vkUpdateDescriptorSets(vk.device, write_count, writes, 0, nullptr);

	// Record the draw: the bounding box of every triangle
	barrier();
	VkRenderingInfo rendering = {};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea.extent.width = VIEWPORT_SIZE;
	rendering.renderArea.extent.height = VIEWPORT_SIZE;
	rendering.layerCount = 1;
	profile_begin(regs[SQ_PGM_START_PS / 4] << 8, (uint64_t)std::max(box.x1 - box.x0, 0) * std::max(box.y1 - box.y0, 0));
	vk.vkCmdBeginRendering(command_buffer, &rendering);
	vk.vkCmdBindPipeline(command_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS, prog->pipeline);
	vk.vkCmdBindDescriptorSets(command_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_layout, 0, 1, &set, 0, nullptr);
	VkViewport vkviewport = {0, 0, (float)VIEWPORT_SIZE, (float)VIEWPORT_SIZE, 0, 1};
	vk.vkCmdSetViewport(command_buffer, 0, 1, &vkviewport);
	VkRect2D vkscissor = {{0, 0}, {VIEWPORT_SIZE, VIEWPORT_SIZE}};
	vk.vkCmdSetScissor(command_buffer, 0, 1, &vkscissor);
	vk.vkCmdDraw(command_buffer, count * 6, 1, 0, 0);
	vk.vkCmdEndRendering(command_buffer);
	profile_end();

	// Elements inside of the triangle boxes may have changed
	auto mark = [&](Surface *s) {
		s->dirty = true;
		mark_dirty(s->region, s->addr_min, s->addr_max);
		s->dirty_rect.x0 = std::min(s->dirty_rect.x0, box.x0);
		s->dirty_rect.y0 = std::min(s->dirty_rect.y0, box.y0);
		s->dirty_rect.x1 = std::max(s->dirty_rect.x1, box.x1);
		s->dirty_rect.y1 = std::max(s->dirty_rect.y1, box.y1);
	};
	for (int i = 0; i < 8; i++) {
		if (colors[i]) mark(colors[i]);
	}
	if (depth) mark(depth);
	submit_early((uint64_t)std::max(box.x1 - box.x0, 0) * std::max(box.y1 - box.y0, 0));
	profile_draw += seconds_since(draw_start);

	if (logging) {
		Logger::info(
			"GPU Vulkan draw %i: %i triangles, %i instances, %i textures, box %i %i %i %i",
			(int)draw_count - 1, (int)count, (int)draw.instances, (int)bound.size(), box.x0, box.y0, box.x1, box.y1
		);
	}
}
