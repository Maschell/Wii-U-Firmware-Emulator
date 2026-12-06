#include "hardware/gpuvulkan.h"
#include "hardware/gpuregs.h"

#include "common/exceptions.h"
#include "common/fileutils.h"
#include "common/logger.h"
#include "common/stringutils.h"

#include "physicalmemory.h"
#include "config.h"

#include <algorithm>
#include <cfloat>
#include <chrono>

#include <cmath>
#include <cstring>


typedef GPUShaderTranslator Translator;

static const VkDeviceSize HOST_BUFFER_SIZE = 64 << 20;
static const VkDeviceSize ALIGNMENT = 256; // >= minStorageBufferOffsetAlignment of every device
static const uint32_t MAX_SETS = 1024; // descriptor sets per batch
static const uint32_t MAX_VERTEX_BUFFER = 64 << 20; // bytes per vertex buffer and draw
static const uint32_t DRAW_LOG_LIMIT = 64;
static const uint32_t COMPARE_LOG_LIMIT = 100;
static const uint64_t SURFACE_LIFETIME = 256; // flushes without a use

// TYPE of SQ_TEX_RESOURCE_WORD6 and DIM of SQ_TEX_RESOURCE_WORD0
static const uint32_t RESOURCE_TEXTURE = 2;
static const uint32_t DIM_3D = 2;
static const uint32_t DIM_CUBEMAP = 3;
static const uint32_t DIM_1D_ARRAY = 4;
static const uint32_t DIM_2D_ARRAY = 5;

// COMP_SWAP: which shader output goes to the memory components x-w [R]
static const int COMP_SWAP[4][4] = {
	{0, 1, 2, 3}, // STD: RGBA
	{2, 1, 0, 3}, // ALT: BGRA
	{3, 2, 1, 0}, // STD_REV: ABGR
	{3, 0, 1, 2}  // ALT_REV: ARGB
};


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

static double seconds_since(std::chrono::steady_clock::time_point start) {
	return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Blend factors of CB_BLEND*_CONTROL; 11, 12 and 17-20 (dual source) are
// treated as one, like in the software renderer
static VkBlendFactor blend_factor(uint32_t factor) {
	switch (factor) {
		case 0: return VK_BLEND_FACTOR_ZERO;
		case 1: return VK_BLEND_FACTOR_ONE;
		case 2: return VK_BLEND_FACTOR_SRC_COLOR;
		case 3: return VK_BLEND_FACTOR_ONE_MINUS_SRC_COLOR;
		case 4: return VK_BLEND_FACTOR_SRC_ALPHA;
		case 5: return VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
		case 6: return VK_BLEND_FACTOR_DST_ALPHA;
		case 7: return VK_BLEND_FACTOR_ONE_MINUS_DST_ALPHA;
		case 8: return VK_BLEND_FACTOR_DST_COLOR;
		case 9: return VK_BLEND_FACTOR_ONE_MINUS_DST_COLOR;
		case 10: return VK_BLEND_FACTOR_SRC_ALPHA_SATURATE;
		// BOTH_SRC_ALPHA (11) / BOTH_INV_SRC_ALPHA (12): see blend_factors
		case 13: return VK_BLEND_FACTOR_CONSTANT_COLOR;
		case 14: return VK_BLEND_FACTOR_ONE_MINUS_CONSTANT_COLOR;
		// 15-18: the second color export (dual source), not translated
		case 19: return VK_BLEND_FACTOR_CONSTANT_ALPHA;
		case 20: return VK_BLEND_FACTOR_ONE_MINUS_CONSTANT_ALPHA;
	}
	return VK_BLEND_FACTOR_ONE;
}

// Source and destination factor of a CB_BLENDn_CONTROL pair, like the
// software renderer (gpurender.cpp blend_factor)
static void blend_factors(uint32_t src, uint32_t dst, VkBlendFactor *src_factor, VkBlendFactor *dst_factor) {
	*src_factor = blend_factor(src);
	*dst_factor = dst == 11 || dst == 12 ? VK_BLEND_FACTOR_ZERO : blend_factor(dst);
	if (src == 11 || src == 12) {
		*src_factor = src == 11 ? VK_BLEND_FACTOR_SRC_ALPHA : VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
		*dst_factor = src == 11 ? VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA : VK_BLEND_FACTOR_SRC_ALPHA;
	}
}

static VkBlendOp blend_op(uint32_t func) {
	switch (func) {
		case 1: return VK_BLEND_OP_SUBTRACT;
		case 2: return VK_BLEND_OP_MIN;
		case 3: return VK_BLEND_OP_MAX;
		case 4: return VK_BLEND_OP_REVERSE_SUBTRACT;
	}
	return VK_BLEND_OP_ADD;
}

// Sampler clamp modes: wrap, mirror, everything else clamps to the edge
// like in the software renderer
static VkSamplerAddressMode address_mode(uint32_t clamp) {
	if (clamp == 0) return VK_SAMPLER_ADDRESS_MODE_REPEAT;
	if (clamp == 1) return VK_SAMPLER_ADDRESS_MODE_MIRRORED_REPEAT;
	return VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
}

static uint64_t hash_words(const uint32_t *words, size_t count) {
	uint64_t hash = 0xCBF29CE484222325ull;
	for (size_t i = 0; i < count; i++) {
		hash = (hash ^ words[i]) * 0x100000001B3ull;
	}
	return hash;
}


GPUVulkanRenderer::GPUVulkanRenderer(PhysicalMemory *physmem, const GPUTiling *tiling, bool compare) :
	translator(physmem, &warnings),
	warnings("GPU Vulkan renderer")
{
	this->physmem = physmem;
	this->tiling = tiling;
	this->compare_mode = compare;
	command_pool = VK_NULL_HANDLE;
	command_buffer = VK_NULL_HANDLE;
	fence = VK_NULL_HANDLE;
	set_layout = VK_NULL_HANDLE;
	pipeline_layout = VK_NULL_HANDLE;
	descriptor_pool = VK_NULL_HANDLE;
	descriptor_sets = 0;
	recording = false;
	init();
	reset();
}

GPUVulkanRenderer::~GPUVulkanRenderer() {
	destroy();
}

void GPUVulkanRenderer::init() {
	vk.init("Wii U Firmware Emulator");
	VkDevice device = vk.device;

	VkCommandPoolCreateInfo pool_info = {};
	pool_info.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
	pool_info.queueFamilyIndex = vk.queue_family;
	VulkanDevice::check(vk.vkCreateCommandPool(device, &pool_info, nullptr, &command_pool), "vkCreateCommandPool");

	VkCommandBufferAllocateInfo buffer_info = {};
	buffer_info.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
	buffer_info.commandPool = command_pool;
	buffer_info.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
	buffer_info.commandBufferCount = 1;
	VulkanDevice::check(vk.vkAllocateCommandBuffers(device, &buffer_info, &command_buffer), "vkAllocateCommandBuffers");

	VkFenceCreateInfo fence_info = {};
	fence_info.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
	VulkanDevice::check(vk.vkCreateFence(device, &fence_info, nullptr, &fence), "vkCreateFence");

	// Binding 0: draw data, 1-16: textures
	VkDescriptorSetLayoutBinding bindings[1 + Translator::MAX_TEXTURES] = {};
	for (uint32_t i = 0; i <= Translator::MAX_TEXTURES; i++) {
		bindings[i].binding = i;
		bindings[i].descriptorType = i ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
		bindings[i].descriptorCount = 1;
		bindings[i].stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
	}
	VkDescriptorSetLayoutCreateInfo layout_info = {};
	layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
	layout_info.bindingCount = 1 + Translator::MAX_TEXTURES;
	layout_info.pBindings = bindings;
	VulkanDevice::check(vk.vkCreateDescriptorSetLayout(device, &layout_info, nullptr, &set_layout), "vkCreateDescriptorSetLayout");

	VkPipelineLayoutCreateInfo pipeline_layout_info = {};
	pipeline_layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
	pipeline_layout_info.setLayoutCount = 1;
	pipeline_layout_info.pSetLayouts = &set_layout;
	VulkanDevice::check(vk.vkCreatePipelineLayout(device, &pipeline_layout_info, nullptr, &pipeline_layout), "vkCreatePipelineLayout");

	VkDescriptorPoolSize sizes[2] = {};
	sizes[0].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
	sizes[0].descriptorCount = MAX_SETS;
	sizes[1].type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
	sizes[1].descriptorCount = MAX_SETS * Translator::MAX_TEXTURES;
	VkDescriptorPoolCreateInfo descriptor_pool_info = {};
	descriptor_pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
	descriptor_pool_info.maxSets = MAX_SETS;
	descriptor_pool_info.poolSizeCount = 2;
	descriptor_pool_info.pPoolSizes = sizes;
	VulkanDevice::check(vk.vkCreateDescriptorPool(device, &descriptor_pool_info, nullptr, &descriptor_pool), "vkCreateDescriptorPool");
}

void GPUVulkanRenderer::destroy() {
	VkDevice device = vk.device;
	if (!device) return;
	vk.vkDeviceWaitIdle(device);
	for (auto &surface : surfaces) destroy_image(&surface->image);
	surfaces.clear();
	for (Image &image : batch_images) destroy_image(&image);
	batch_images.clear();
	for (auto &it : pipelines) vk.vkDestroyPipeline(device, it.second, nullptr);
	for (auto &it : programs) {
		vk.vkDestroyShaderModule(device, it.second->vs, nullptr);
		vk.vkDestroyShaderModule(device, it.second->ps, nullptr);
	}
	for (auto &it : samplers) vk.vkDestroySampler(device, it.second, nullptr);
	for (HostBuffer &buffer : uploads) {
		vk.vkDestroyBuffer(device, buffer.buffer, nullptr);
		vk.vkFreeMemory(device, buffer.memory, nullptr);
	}
	for (HostBuffer &buffer : readbacks) {
		vk.vkDestroyBuffer(device, buffer.buffer, nullptr);
		vk.vkFreeMemory(device, buffer.memory, nullptr);
	}
	vk.vkDestroyDescriptorPool(device, descriptor_pool, nullptr);
	vk.vkDestroyPipelineLayout(device, pipeline_layout, nullptr);
	vk.vkDestroyDescriptorSetLayout(device, set_layout, nullptr);
	vk.vkDestroyFence(device, fence, nullptr);
	vk.vkDestroyCommandPool(device, command_pool, nullptr);
}

void GPUVulkanRenderer::reset() {
	if (recording) submit_and_wait();
	for (auto &surface : surfaces) destroy_image(&surface->image);
	surfaces.clear();
	warnings.reset();
	draw_count = 0;
	log_budget = DRAW_LOG_LIMIT;
	flush_count = 0;
	compared = 0;
	mismatched = 0;
	rounding = 0;
	upload_time = 0;
	upload_count = 0;
	download_time = 0;
}

void GPUVulkanRenderer::warn_once(uint32_t key, const std::string &message) {
	warnings.warn(key, message);
}

void GPUVulkanRenderer::log_draws(uint32_t count) {
	log_budget = count;
}


// Command buffer and memory

void GPUVulkanRenderer::begin_batch() {
	if (recording) return;
	VkCommandBufferBeginInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	info.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	VulkanDevice::check(vk.vkBeginCommandBuffer(command_buffer, &info), "vkBeginCommandBuffer");
	recording = true;
}

void GPUVulkanRenderer::submit_and_wait() {
	if (!recording) return;
	VulkanDevice::check(vk.vkEndCommandBuffer(command_buffer), "vkEndCommandBuffer");
	VkSubmitInfo submit = {};
	submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	submit.commandBufferCount = 1;
	submit.pCommandBuffers = &command_buffer;
	VulkanDevice::check(vk.vkQueueSubmit(vk.queue, 1, &submit, fence), "vkQueueSubmit");
	VulkanDevice::check(vk.vkWaitForFences(vk.device, 1, &fence, VK_TRUE, UINT64_MAX), "vkWaitForFences");
	vk.vkResetFences(vk.device, 1, &fence);
	vk.vkResetCommandPool(vk.device, command_pool, 0);
	vk.vkResetDescriptorPool(vk.device, descriptor_pool, 0);
	descriptor_sets = 0;
	for (HostBuffer &buffer : uploads) buffer.used = 0;
	for (HostBuffer &buffer : readbacks) buffer.used = 0;
	for (Image &image : batch_images) destroy_image(&image);
	batch_images.clear();
	batch_textures.clear();
	recording = false;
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
	return allocate(uploads, size, false);
}

GPUVulkanRenderer::Allocation GPUVulkanRenderer::allocate_readback(VkDeviceSize size) {
	return allocate(readbacks, size, true);
}

// The image is in the general layout from the start of the batch on
void GPUVulkanRenderer::create_image(Image *image, VkFormat format, uint32_t width, uint32_t height, uint32_t layers,
	bool depth, bool texture)
{
	image->format = format;
	image->width = width;
	image->height = height;
	image->layers = layers;

	VkImageCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
	info.imageType = VK_IMAGE_TYPE_2D;
	info.format = format;
	info.extent.width = width;
	info.extent.height = height;
	info.extent.depth = 1;
	info.mipLevels = 1;
	info.arrayLayers = layers;
	info.samples = VK_SAMPLE_COUNT_1_BIT;
	info.tiling = VK_IMAGE_TILING_OPTIMAL;
	info.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	if (texture) info.usage |= VK_IMAGE_USAGE_SAMPLED_BIT;
	else if (depth) info.usage |= VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
	else info.usage |= VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
	info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	VulkanDevice::check(vk.vkCreateImage(vk.device, &info, nullptr, &image->image), "vkCreateImage");

	VkMemoryRequirements requirements;
	vk.vkGetImageMemoryRequirements(vk.device, image->image, &requirements);
	int type = vk.memory_type(requirements.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
	if (type < 0) type = vk.memory_type(requirements.memoryTypeBits, 0);
	VkMemoryAllocateInfo alloc = {};
	alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
	alloc.allocationSize = requirements.size;
	alloc.memoryTypeIndex = type;
	VulkanDevice::check(vk.vkAllocateMemory(vk.device, &alloc, nullptr, &image->memory), "vkAllocateMemory");
	VulkanDevice::check(vk.vkBindImageMemory(vk.device, image->image, image->memory, 0), "vkBindImageMemory");

	VkImageAspectFlags aspect = depth ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
	VkImageViewCreateInfo view = {};
	view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
	view.image = image->image;
	view.viewType = texture ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
	view.format = format;
	view.subresourceRange.aspectMask = aspect;
	view.subresourceRange.levelCount = 1;
	view.subresourceRange.layerCount = layers;
	VulkanDevice::check(vk.vkCreateImageView(vk.device, &view, nullptr, &image->view), "vkCreateImageView");

	begin_batch();
	VkImageMemoryBarrier barrier = {};
	barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	barrier.srcAccessMask = 0;
	barrier.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
	barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	barrier.newLayout = VK_IMAGE_LAYOUT_GENERAL;
	barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.image = image->image;
	barrier.subresourceRange = view.subresourceRange;
	vk.vkCmdPipelineBarrier(command_buffer, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
		0, 0, nullptr, 0, nullptr, 1, &barrier);
}

void GPUVulkanRenderer::destroy_image(Image *image) {
	vk.vkDestroyImageView(vk.device, image->view, nullptr);
	vk.vkDestroyImage(vk.device, image->image, nullptr);
	vk.vkFreeMemory(vk.device, image->memory, nullptr);
}


// Surface cache

// Image format of a color buffer, and the element that describes it. The
// image holds the components in shader order (RGBA). Formats without an
// exact image format use 32 bit floats, so that converting a value from
// memory and back is exact.
VkFormat GPUVulkanRenderer::color_format(uint32_t format, uint32_t number_type, GPUTextureUnit::Element *element) {
	element->srgb = false;
	for (int i = 0; i < 4; i++) element->format_signed[i] = number_type == NUMBER_SINT;
	if (number_type == NUMBER_UINT || number_type == NUMBER_SINT) {
		element->format = GPUTextureUnit::FMT_32_32_32_32;
		element->num_format = GPUTextureUnit::NUM_INT;
		return number_type == NUMBER_UINT ? VK_FORMAT_R32G32B32A32_UINT : VK_FORMAT_R32G32B32A32_SINT;
	}
	if (format == GPUTextureUnit::FMT_8_8_8_8 && (number_type == NUMBER_UNORM || number_type == NUMBER_SRGB)) {
		element->format = GPUTextureUnit::FMT_8_8_8_8;
		element->num_format = GPUTextureUnit::NUM_NORM;
		element->srgb = number_type == NUMBER_SRGB;
		return number_type == NUMBER_SRGB ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM;
	}
	if (format == GPUTextureUnit::FMT_16_16_16_16_FLOAT) {
		element->format = GPUTextureUnit::FMT_16_16_16_16_FLOAT;
		element->num_format = GPUTextureUnit::NUM_NORM;
		return VK_FORMAT_R16G16B16A16_SFLOAT;
	}
	element->format = GPUTextureUnit::FMT_32_32_32_32_FLOAT;
	element->num_format = GPUTextureUnit::NUM_NORM;
	return VK_FORMAT_R32G32B32A32_SFLOAT;
}

GPUVulkanRenderer::Surface *GPUVulkanRenderer::find_color(const GPURenderState::Target &target) {
	for (auto &surface : surfaces) {
		Surface *s = surface.get();
		if (!s->depth && s->layout.base == target.base && s->layout.pitch == target.pitch &&
			s->layout.height == target.height && s->layout.tile_mode == target.tile_mode &&
			s->format == target.format && s->number_type == target.number_type && s->slice == target.slice &&
			s->comp_swap == target.comp_swap && s->endian == target.endian && s->element.srgb == target.srgb)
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
	s->slice = target.slice;
	s->format = target.format;
	s->number_type = target.number_type;
	s->comp_swap = target.comp_swap;
	s->endian = target.endian;

	// Like GPURenderer::write_target
	s->element.format = target.format;
	s->element.srgb = target.srgb;
	bool sign = target.number_type == NUMBER_SNORM || target.number_type == NUMBER_SSCALED || target.number_type == NUMBER_SINT;
	for (int i = 0; i < 4; i++) s->element.format_signed[i] = sign;
	if (target.number_type == NUMBER_UINT || target.number_type == NUMBER_SINT) s->element.num_format = GPUTextureUnit::NUM_INT;
	else if (target.number_type == NUMBER_USCALED || target.number_type == NUMBER_SSCALED) s->element.num_format = GPUTextureUnit::NUM_SCALED;
	else s->element.num_format = GPUTextureUnit::NUM_NORM;
	if (target.comp_swap && target.bpp < 32) {
		warn_once(0x09000000 | target.format, "component swap of a small color format [V]");
	}

	VkFormat format = color_format(target.format, target.number_type, &s->image_element);
	create_image(&s->image, format, target.pitch, target.height, 1, false, false);
	s->image.texel_size = GPUTextureUnit::format_bits(s->image_element.format) / 8;

	// The image holds exactly the values in memory if both formats are the
	// same. Otherwise the shader writes values that memory cannot hold, and
	// the surface is loaded again after a flush.
	const GPUTextureUnit::Element &a = s->element, &b = s->image_element;
	s->exact = a.format == b.format && a.num_format == b.num_format && a.srgb == b.srgb && a.format_signed[0] == b.format_signed[0];
	s->copy = s->exact && a.format == GPUTextureUnit::FMT_8_8_8_8;
	return add_surface(s);
}

GPUVulkanRenderer::Surface *GPUVulkanRenderer::find_depth(const GPURenderState::DepthBuffer &depth) {
	for (auto &surface : surfaces) {
		Surface *s = surface.get();
		if (s->depth && s->layout.base == depth.base && s->layout.pitch == depth.pitch &&
			s->layout.height == depth.height && s->layout.tile_mode == depth.tile_mode && s->format == depth.format)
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
	s->slice = 0;
	s->format = depth.format;
	s->number_type = 0;
	s->comp_swap = 0;
	s->endian = 0;
	create_image(&s->image, VK_FORMAT_D32_SFLOAT, depth.pitch, depth.height, 1, true, false);
	s->image.texel_size = 4;
	s->copy = false;
	s->exact = GPUDepthLayout::depth_bytes(depth.format) == 4;
	return add_surface(s);
}

// Bytes of one element in memory: the depth value for depth buffers
static uint32_t element_bytes(const GPUVulkanRenderer::Surface *s) {
	return s->depth ? GPUDepthLayout::depth_bytes(s->format) : s->layout.bpp / 8;
}

// Computes the address of every element once; the surface is loaded with
// one read of its address range
GPUVulkanRenderer::Surface *GPUVulkanRenderer::add_surface(Surface *s) {
	uint32_t width = s->layout.pitch, height = s->layout.height;
	uint32_t bytes = element_bytes(s);
	std::vector<uint32_t> addresses((size_t)width * height);
	s->addr_min = 0xFFFFFFFF;
	s->addr_max = 0;
	for (uint32_t y = 0; y < height; y++) {
		for (uint32_t x = 0; x < width; x++) {
			uint32_t addr;
			if (s->depth) {
				uint32_t stencil; // not used: the Vulkan renderer has no stencil
				GPUDepthLayout::address(tiling, s->layout, s->format, x, y, 0, &addr, &stencil);
			}
			else {
				addr = tiling->address(s->layout, x, y, s->slice);
			}
			addresses[(size_t)y * width + x] = addr;
			s->addr_min = std::min(s->addr_min, addr);
			s->addr_max = std::max(s->addr_max, addr + bytes);
		}
	}
	s->offsets.resize(addresses.size());
	for (size_t i = 0; i < addresses.size(); i++) s->offsets[i] = addresses[i] - s->addr_min;

	s->dirty = false;
	s->dirty_rect = GPURenderState::Scissor{0x4000, 0x4000, 0, 0};
	s->checked = false;
	s->last_flush = flush_count;
	surfaces.emplace_back(s);
	return use_surface(s);
}

// Loads the surface again if memory changed since the image matched it last
// (CPU writes, DMA, the software renderer in compare mode, another surface
// at the same address). Done once per batch: within a batch only the draws
// of the batch write the surface.
GPUVulkanRenderer::Surface *GPUVulkanRenderer::use_surface(Surface *s) {
	s->last_flush = flush_count;
	if (s->checked) return s;
	s->checked = true;

	// A dirty surface at the same addresses has newer data
	for (auto &other : surfaces) {
		if (other.get() != s && other->dirty && s->addr_min < other->addr_max && other->addr_min < s->addr_max) {
			flush();
			s->checked = true;
			break;
		}
	}

	std::vector<uint8_t> memory(s->addr_max - s->addr_min);
	physmem->read(s->addr_min, memory.data(), memory.size());
	if (memory != s->snapshot) {
		upload_surface(s, memory.data());
		s->snapshot.swap(memory);
	}
	return s;
}

// Element in memory converted to the image format
void GPUVulkanRenderer::color_texel(const Surface *s, const uint8_t *element, uint8_t *texel) {
	uint8_t data[16];
	uint32_t bytes = s->layout.bpp / 8;
	memcpy(data, element, bytes);
	swap_bytes(data, bytes, s->endian);
	const int *swap = COMP_SWAP[s->comp_swap];
	if (s->copy) {
		for (int c = 0; c < 4; c++) texel[swap[c]] = data[c];
		return;
	}
	uint32_t values[4] = {0, 0, 0, 0};
	GPUTextureUnit::decode(s->element, data, values);
	uint32_t rgba[4];
	for (int c = 0; c < 4; c++) rgba[swap[c]] = values[c];
	GPUTextureUnit::encode(s->image_element, rgba, texel);
}

// Image texel converted to the bytes in memory, like the software renderer
// writes them. element holds the current bytes in memory.
void GPUVulkanRenderer::memory_texel(const Surface *s, const uint8_t *texel, uint8_t *element) {
	uint32_t bytes = element_bytes(s);
	if (s->depth) {
		float z;
		memcpy(&z, texel, 4);
		GPUDepthLayout::encode(s->format, z, element);
		return;
	}

	uint8_t data[16];
	const int *swap = COMP_SWAP[s->comp_swap];
	if (s->copy) {
		for (int c = 0; c < 4; c++) data[c] = texel[swap[c]];
	}
	else {
		uint32_t rgba[4];
		GPUTextureUnit::decode(s->image_element, texel, rgba);
		uint32_t values[4];
		for (int c = 0; c < 4; c++) values[c] = rgba[swap[c]];
		if (!GPUTextureUnit::encode(s->element, values, data)) return;
	}
	swap_bytes(data, bytes, s->endian);
	memcpy(element, data, bytes);
}

// memory holds the address range of the surface
void GPUVulkanRenderer::upload_surface(Surface *s, const uint8_t *memory) {
	auto start = std::chrono::steady_clock::now();
	uint32_t width = s->layout.pitch, height = s->layout.height;
	uint32_t texel_size = s->image.texel_size;
	Allocation staging = allocate_upload((VkDeviceSize)width * height * texel_size);

	size_t count = (size_t)width * height;
	for (size_t i = 0; i < count; i++) {
		const uint8_t *element = memory + s->offsets[i];
		uint8_t *texel = staging.data + i * texel_size;
		if (s->depth) {
			float z = GPUDepthLayout::decode(s->format, element);
			memcpy(texel, &z, 4);
		}
		else {
			color_texel(s, element, texel);
		}
	}

	begin_batch();
	barrier();
	VkBufferImageCopy copy = {};
	copy.bufferOffset = staging.offset;
	copy.imageSubresource.aspectMask = s->depth ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
	copy.imageSubresource.layerCount = 1;
	copy.imageExtent.width = width;
	copy.imageExtent.height = height;
	copy.imageExtent.depth = 1;
	vk.vkCmdCopyBufferToImage(command_buffer, staging.buffer, s->image.image, VK_IMAGE_LAYOUT_GENERAL, 1, &copy);
	upload_count++;
	upload_time += seconds_since(start);
}

// Converts the pixels of the dirty rectangle into memory (the bytes of the
// address range of the surface)
void GPUVulkanRenderer::convert_back(const Surface *s, const uint8_t *pixels, uint8_t *memory) {
	const GPURenderState::Scissor &r = s->dirty_rect;
	uint32_t width = s->layout.pitch;
	for (int32_t y = r.y0; y < r.y1; y++) {
		for (int32_t x = r.x0; x < r.x1; x++) {
			size_t i = (size_t)y * width + x;
			memory_texel(s, pixels + i * s->image.texel_size, memory + s->offsets[i]);
		}
	}
}

// Difference of two elements in units of the last place: per byte for 8 bit
// components, per 16 or 32 bit value for wider components and depth (for
// floats of the same sign this is the distance in ULPs). *tolerance is set
// to the difference that still counts as rounding.
static uint32_t element_difference(const GPUVulkanRenderer::Surface *s, const uint8_t *a, const uint8_t *b, uint32_t *tolerance) {
	uint32_t bytes = element_bytes(s);
	uint8_t x[16], y[16];
	memcpy(x, a, bytes);
	memcpy(y, b, bytes);
	uint32_t unit = 1;
	bool is_float = false;
	if (s->depth) {
		unit = bytes;
		is_float = bytes == 4;
	}
	else {
		swap_bytes(x, bytes, s->endian);
		swap_bytes(y, bytes, s->endian);
		uint32_t bits[4];
		if (GPUTextureUnit::format_components(s->format, bits, &is_float) && (bits[0] == 16 || bits[0] == 32)) {
			unit = bits[0] / 8;
		}
	}
	// Floats: the host GPU interpolates with a few bits less than the
	// software renderer
	*tolerance = is_float ? 8 : 1;
	uint32_t diff = 0;
	for (uint32_t i = 0; i + unit <= bytes; i += unit) {
		int64_t u = 0, v = 0;
		for (uint32_t k = 0; k < unit; k++) {
			u |= (int64_t)x[i + k] << (k * 8);
			v |= (int64_t)y[i + k] << (k * 8);
		}
		if (is_float && unit == 4) {
			u = (int32_t)u;
			v = (int32_t)v;
		}
		uint64_t d = u > v ? u - v : v - u;
		diff = std::max(diff, (uint32_t)std::min<uint64_t>(d, 0xFFFFFFFF));
	}
	return diff;
}

// Compares the converted image with memory, which holds the results of the
// software renderer. A difference of one unit in the last place (a few for
// floats) counts as rounding: interpolation and blending on the host GPU
// are not bit exact.
// Returns false if they differ at all.
bool GPUVulkanRenderer::compare(const Surface *s, const uint8_t *expected, const uint8_t *result) {
	const GPURenderState::Scissor &r = s->dirty_rect;
	uint32_t width = s->layout.pitch;
	uint32_t bytes = element_bytes(s);
	uint64_t total = 0, rounded = 0, different = 0;
	uint32_t max_diff = 0;
	int32_t first_x = -1, first_y = -1;
	uint32_t first_vk = 0, first_sw = 0;
	for (int32_t y = r.y0; y < r.y1; y++) {
		for (int32_t x = r.x0; x < r.x1; x++) {
			uint32_t offset = s->offsets[(size_t)y * width + x];
			const uint8_t *a = result + offset, *b = expected + offset;
			total++;
			uint32_t tolerance;
			uint32_t diff = element_difference(s, a, b, &tolerance);
			max_diff = std::max(max_diff, diff);
			if (diff && diff <= tolerance) rounded++;
			else if (diff > tolerance) {
				if (!different) {
					first_x = x;
					first_y = y;
					for (uint32_t i = 0; i < std::min(bytes, 4u); i++) {
						first_vk |= a[i] << (i * 8);
						first_sw |= b[i] << (i * 8);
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
				"GPU compare: flush %i, %s 0x%08X (%ix%i, format 0x%X): %i of %i pixels differ, max difference %i, "
				"first at %i,%i: vulkan %08X software %08X",
				(int)flush_count, std::string(s->depth ? "depth buffer" : "color buffer"), s->layout.base,
				s->layout.pitch, s->layout.height, s->format, (int)different, (int)total, max_diff,
				first_x, first_y, first_vk, first_sw
			);
		}
	}
	else if (rounded) {
		rounding++;
	}
	if (compared % 256 == 0 || (different && mismatched <= COMPARE_LOG_LIMIT)) {
		Logger::info(
			"GPU compare: %i surfaces compared, %i identical, %i with rounding differences only, %i with differences",
			(int)compared, (int)(compared - rounding - mismatched), (int)rounding, (int)mismatched
		);
	}
	return !different && !rounded;
}

// A dirty surface that overlaps a range that a draw reads is written back
// (or compared) first
void GPUVulkanRenderer::flush_overlapping(uint32_t start, uint32_t end) {
	for (auto &surface : surfaces) {
		if (surface->dirty && start < surface->addr_max && surface->addr_min < end) {
			flush();
			return;
		}
	}
}

void GPUVulkanRenderer::flush() {
	if (!recording) return;
	auto start = std::chrono::steady_clock::now();

	std::vector<Readback> pending;
	for (auto &surface : surfaces) {
		Surface *s = surface.get();
		if (!s->dirty) continue;
		barrier();
		Readback readback;
		readback.surface = s;
		readback.memory = allocate_readback((VkDeviceSize)s->layout.pitch * s->layout.height * s->image.texel_size);
		VkBufferImageCopy copy = {};
		copy.bufferOffset = readback.memory.offset;
		copy.imageSubresource.aspectMask = s->depth ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
		copy.imageSubresource.layerCount = 1;
		copy.imageExtent.width = s->layout.pitch;
		copy.imageExtent.height = s->layout.height;
		copy.imageExtent.depth = 1;
		vk.vkCmdCopyImageToBuffer(command_buffer, s->image.image, VK_IMAGE_LAYOUT_GENERAL, readback.memory.buffer, 1, &copy);
		pending.push_back(readback);
	}
	submit_and_wait();

	// The image still matches memory afterwards, unless the conversion lost
	// precision or (in compare mode) the software renderer wrote something
	// else
	for (Readback &readback : pending) {
		Surface *s = readback.surface;
		std::vector<uint8_t> memory(s->addr_max - s->addr_min);
		physmem->read(s->addr_min, memory.data(), memory.size());
		std::vector<uint8_t> result = memory;
		convert_back(s, readback.memory.data, result.data());
		bool same = true;
		if (compare_mode) same = compare(s, memory.data(), result.data());
		else physmem->write(s->addr_min, result.data(), result.size());
		if (same && s->exact) s->snapshot.swap(result);
		else s->snapshot.clear();
		s->dirty = false;
		s->dirty_rect = GPURenderState::Scissor{0x4000, 0x4000, 0, 0};
	}

	// Memory may change before the next batch. Surfaces that were not used
	// for a while are dropped.
	flush_count++;
	for (size_t i = 0; i < surfaces.size();) {
		Surface *s = surfaces[i].get();
		s->checked = false;
		if (flush_count - s->last_flush > SURFACE_LIFETIME) {
			destroy_image(&s->image);
			surfaces.erase(surfaces.begin() + i);
		}
		else i++;
	}
	download_time += seconds_since(start);
}

// Draw inputs

// Like GPUTextureUnit::read_texture
bool GPUVulkanRenderer::read_texture(const uint32_t *regs, uint32_t index, Texture *texture) {
	const uint32_t *res = &regs[(SQ_TEX_RESOURCE_WORD0_0 + index * 0x1C) / 4];
	if ((res[6] >> 30) != RESOURCE_TEXTURE) return false;

	texture->dim = res[0] & 7;
	texture->tile_mode = (res[0] >> 3) & 0xF;
	texture->tile_thick = (res[0] >> 7) & 1;
	texture->pitch = (((res[0] >> 8) & 0x7FF) + 1) * 8;
	texture->width = (res[0] >> 19) + 1;
	texture->height = (res[1] & 0x1FFF) + 1;
	texture->depth = ((res[1] >> 13) & 0x1FFF) + 1;
	texture->base = res[2] << 8;
	texture->endian = (res[4] >> 12) & 3;
	for (int c = 0; c < 4; c++) {
		texture->element.format_signed[c] = ((res[4] >> (c * 2)) & 3) == 1;
	}
	texture->element.format = res[1] >> 26;
	texture->element.num_format = (res[4] >> 8) & 3;
	texture->element.srgb = (res[4] >> 11) & 1;
	texture->last_level = res[5] & 0xF;
	texture->base_array = (res[5] >> 4) & 0x1FFF;
	bool array = texture->dim == DIM_1D_ARRAY || texture->dim == DIM_2D_ARRAY;
	texture->layers = array ? texture->depth : 1;

	if (texture->dim == DIM_CUBEMAP || texture->dim == DIM_3D) {
		warn_once(0x04000000 | texture->dim, StringUtils::format("texture dimension %i not implemented", texture->dim));
	}
	if (res[4] >> 28) {
		warn_once(0x05000000, "texture base level other than 0 not implemented");
	}
	return GPUTextureUnit::format_bits(texture->element.format) != 0;
}

// Texels as 32 bit floats: the decoded values, or integers converted to
// float (the shader converts them back)
VkImageView GPUVulkanRenderer::upload_texture(const uint32_t *regs, uint32_t resource, const Texture &t) {
	std::vector<uint32_t> key(&regs[(SQ_TEX_RESOURCE_WORD0_0 + resource * 0x1C) / 4], &regs[(SQ_TEX_RESOURCE_WORD0_0 + resource * 0x1C) / 4] + 7);
	auto it = batch_textures.find(key);
	if (it != batch_textures.end()) return it->second;

	auto start = std::chrono::steady_clock::now();
	Image image;
	create_image(&image, VK_FORMAT_R32G32B32A32_SFLOAT, t.width, t.height, t.layers, false, true);
	image.texel_size = 16;
	Allocation staging = allocate_upload((VkDeviceSize)t.width * t.height * t.layers * 16);

	uint32_t bpp = GPUTextureUnit::format_bits(t.element.format);
	bool compressed = GPUTextureUnit::is_compressed(t.element.format);
	GPUTiling::Surface surface;
	surface.base = t.base;
	surface.pitch = compressed ? std::max(t.pitch / 4, 1u) : t.pitch;
	surface.height = compressed ? (t.height + 3) / 4 : t.height;
	surface.bpp = bpp;
	surface.tile_mode = t.tile_mode;
	surface.tile_type = t.tile_thick ? GPUTiling::TILE_NON_DISPLAYABLE : GPUTiling::TILE_DISPLAYABLE;

	float *out = (float *)staging.data;
	for (uint32_t layer = 0; layer < t.layers; layer++) {
		uint32_t slice = t.base_array + layer;
		for (uint32_t y = 0; y < t.height; y++) {
			for (uint32_t x = 0; x < t.width; x++) {
				uint32_t addr = compressed ? tiling->address(surface, x / 4, y / 4, slice) : tiling->address(surface, x, y, slice);
				uint8_t data[16];
				physmem->read(addr, data, bpp / 8);
				swap_bytes(data, bpp / 8, t.endian);
				uint32_t raw[4] = {0, 0, 0, 0};
				if (compressed) GPUTextureUnit::decode_block(t.element.format, data, x & 3, y & 3, raw);
				else GPUTextureUnit::decode(t.element, data, raw);
				for (int c = 0; c < 4; c++) {
					*out++ = t.element.num_format == GPUTextureUnit::NUM_INT ? (float)raw[c] : as_float(raw[c]);
				}
			}
		}
	}

	barrier();
	VkBufferImageCopy copy = {};
	copy.bufferOffset = staging.offset;
	copy.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
	copy.imageSubresource.layerCount = t.layers;
	copy.imageExtent.width = t.width;
	copy.imageExtent.height = t.height;
	copy.imageExtent.depth = 1;
	vk.vkCmdCopyBufferToImage(command_buffer, staging.buffer, image.image, VK_IMAGE_LAYOUT_GENERAL, 1, &copy);
	batch_images.push_back(image);
	batch_textures[key] = image.view;
	upload_time += seconds_since(start);
	return image.view;
}

// SQ_TEX_SAMPLER_WORD0: CLAMP_X (2-0), CLAMP_Y (5-3), CLAMP_Z (8-6),
// XY_MAG_FILTER (11-9). No mip maps: the magnification filter is used
// for minification too, like in the software renderer.
VkSampler GPUVulkanRenderer::sampler(const uint32_t *regs, uint32_t index) {
	uint32_t word0 = regs[(SQ_TEX_SAMPLER_WORD0_0 + index * 12) / 4];
	uint32_t key = word0 & 0xFFF;
	auto it = samplers.find(key);
	if (it != samplers.end()) return it->second;

	VkFilter filter = ((word0 >> 9) & 7) == 0 ? VK_FILTER_NEAREST : VK_FILTER_LINEAR;
	VkSamplerCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
	info.magFilter = filter;
	info.minFilter = filter;
	info.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
	info.addressModeU = address_mode(word0 & 7);
	info.addressModeV = address_mode((word0 >> 3) & 7);
	info.addressModeW = address_mode((word0 >> 6) & 7);
	info.maxLod = 0;
	VkSampler sampler;
	VulkanDevice::check(vk.vkCreateSampler(vk.device, &info, nullptr, &sampler), "vkCreateSampler");
	samplers[key] = sampler;
	return sampler;
}

// The guest vertex indices of the triangles (or of the RECTLIST corners),
// like GPURenderer::draw_triangles
bool GPUVulkanRenderer::build_indices(const uint32_t *regs, const Draw &draw, uint32_t prim, std::vector<uint32_t> &indices) {
	std::vector<uint32_t> fetched(draw.count);
	for (uint32_t i = 0; i < draw.count; i++) {
		uint32_t index = i;
		if (draw.indexed && draw.immediate) {
			if (draw.index_type == 1) index = draw.immediate[i];
			else index = (draw.immediate[i / 2] >> ((i % 2) * 16)) & 0xFFFF; // [V] first index in the low half
		}
		else if (draw.indexed) {
			uint32_t size = draw.index_type == 1 ? 4 : 2;
			uint8_t data[4];
			physmem->read(draw.index_addr + i * size, data, size);
			swap_bytes(data, size, draw.index_swap);
			index = size == 4 ? data[0] | (data[1] << 8) | (data[2] << 16) | ((uint32_t)data[3] << 24) : data[0] | (data[1] << 8);
		}
		fetched[i] = index;
	}

	auto triangle = [&](uint32_t a, uint32_t b, uint32_t c) {
		indices.push_back(fetched[a]);
		indices.push_back(fetched[b]);
		indices.push_back(fetched[c]);
	};
	uint32_t count = draw.count;
	switch (prim) {
		case PRIM_TRILIST:
		case PRIM_RECTLIST:
			for (uint32_t i = 0; i + 2 < count; i += 3) triangle(i, i + 1, i + 2);
			return true;
		case PRIM_TRISTRIP:
			for (uint32_t i = 0; i + 2 < count; i++) {
				if (i & 1) triangle(i + 1, i, i + 2);
				else triangle(i, i + 1, i + 2);
			}
			return true;
		case PRIM_TRIFAN:
			for (uint32_t i = 1; i + 1 < count; i++) triangle(0, i, i + 1);
			return true;
		case PRIM_QUADLIST:
			for (uint32_t i = 0; i + 3 < count; i += 4) {
				triangle(i, i + 1, i + 2);
				triangle(i, i + 2, i + 3);
			}
			return true;
	}
	return false;
}

GPUVulkanRenderer::Program *GPUVulkanRenderer::program(const uint32_t *regs, const Translator::Config &config) {
	uint32_t key_words[3 + sizeof(Translator::Config) / 4 + 1] = {
		regs[SQ_PGM_START_VS / 4], regs[SQ_PGM_START_PS / 4], regs[SQ_PGM_START_FS / 4]
	};
	memcpy(&key_words[3], &config, sizeof(config));
	uint64_t key = hash_words(key_words, sizeof(key_words) / 4);

	auto range = programs.equal_range(key);
	for (auto it = range.first; it != range.second; ++it) {
		if (translator.matches(it->second->code, regs)) return it->second.get();
	}

	std::unique_ptr<Program> program(new Program());
	translator.translate(regs, state, config, &program->code);
	Logger::info(
		"GPU Vulkan renderer: translated vs 0x%08X ps 0x%08X fs 0x%08X (%i + %i words of SPIR-V)",
		regs[SQ_PGM_START_VS / 4] << 8, regs[SQ_PGM_START_PS / 4] << 8, regs[SQ_PGM_START_FS / 4] << 8,
		(int)program->code.vs.size(), (int)program->code.ps.size()
	);

#if GPU_SPIRV_DUMP
	FileUtils::save(StringUtils::format("gpu_spirv/%i_vs.spv", (int)programs.size()),
		Buffer(program->code.vs.data(), program->code.vs.size() * 4, Buffer::CreateCopy));
	FileUtils::save(StringUtils::format("gpu_spirv/%i_ps.spv", (int)programs.size()),
		Buffer(program->code.ps.data(), program->code.ps.size() * 4, Buffer::CreateCopy));
#endif

	VkShaderModuleCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
	info.codeSize = program->code.vs.size() * 4;
	info.pCode = program->code.vs.data();
	VulkanDevice::check(vk.vkCreateShaderModule(vk.device, &info, nullptr, &program->vs), "vkCreateShaderModule");
	info.codeSize = program->code.ps.size() * 4;
	info.pCode = program->code.ps.data();
	VulkanDevice::check(vk.vkCreateShaderModule(vk.device, &info, nullptr, &program->ps), "vkCreateShaderModule");

	Program *result = program.get();
	programs.emplace(key, std::move(program));
	return result;
}

// The depth block clamps z to PA_SC_VPORT_ZMIN/ZMAX_0, or not at all with
// DB_RENDER_OVERRIDE.DISABLE_VIEWPORT_CLAMP. Vulkan clamps to the depth range
// of the viewport, 0 - 1 because the vertex shader outputs the window z,
// unless VK_EXT_depth_clamp_control gives another range. Returns false for
// the range 0 - 1.
bool GPUVulkanRenderer::depth_clamp_range(const GPURenderState &state, VkDepthClampRangeEXT *range) {
	range->minDepthClamp = state.depth.clamp ? state.depth.zmin : -FLT_MAX;
	range->maxDepthClamp = state.depth.clamp ? state.depth.zmax : FLT_MAX;
	if (range->minDepthClamp == 0.0f && range->maxDepthClamp == 1.0f) return false;
	bool inside = range->minDepthClamp >= 0.0f && range->maxDepthClamp <= 1.0f;
	if (!vk.depth_clamp_control || (!inside && !vk.depth_range_unrestricted)) {
		warn_once(0x0D000000, "depth clamp range other than 0 - 1 without VK_EXT_depth_clamp_control and "
			"VK_EXT_depth_range_unrestricted");
		return false;
	}
	return true;
}

VkPipeline GPUVulkanRenderer::pipeline(Program *program, const Translator::Config &config, const Surface *const *colors,
	const Surface *depth, bool rect)
{
	uint32_t color_count = 0;
	for (uint32_t i = 0; i < 8; i++) {
		if (colors[i]) color_count = i + 1;
	}

	VkDepthClampRangeEXT range = {0.0f, 1.0f};
	bool clamp_range = depth && depth_clamp_range(state, &range);

	// Everything that the pipeline is created from
	std::vector<uint32_t> key;
	uint64_t id = (uint64_t)(uintptr_t)program;
	key.push_back((uint32_t)id);
	key.push_back((uint32_t)(id >> 32));
	key.push_back(rect);
	key.push_back(state.cull_front | (state.cull_back << 1) | (state.front_ccw << 2));
	key.push_back(depth ? 1 : 0);
	if (depth) {
		key.push_back(state.depth.test | (state.depth.write << 1) | (state.depth.clear << 2) | (state.depth.func << 4));
		key.push_back(clamp_range);
		key.push_back(as_bits(range.minDepthClamp));
		key.push_back(as_bits(range.maxDepthClamp));
	}
	key.push_back(color_count);
	for (uint32_t i = 0; i < color_count; i++) {
		const GPURenderState::Target &t = state.targets[i];
		key.push_back(colors[i] ? colors[i]->image.format : 0);
		key.push_back(colors[i] ? t.mask | (t.blend << 4) : 0);
		key.push_back(colors[i] && t.blend ? t.blend_control : 0);
	}
	auto it = pipelines.find(key);
	if (it != pipelines.end()) return it->second;

	VkPipelineShaderStageCreateInfo stages[2] = {};
	stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
	stages[0].module = program->vs;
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
	VkPipelineViewportDepthClampControlCreateInfoEXT clamp_control = {};
	clamp_control.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_DEPTH_CLAMP_CONTROL_CREATE_INFO_EXT;
	clamp_control.depthClampMode = VK_DEPTH_CLAMP_MODE_USER_DEFINED_RANGE_EXT;
	clamp_control.pDepthClampRange = &range;
	if (clamp_range) viewport.pNext = &clamp_control;

	// Window coordinates have y pointing down like Vulkan framebuffer
	// coordinates, so the winding is the same. Rectangles are never culled.
	VkPipelineRasterizationStateCreateInfo raster = {};
	raster.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
	raster.depthClampEnable = VK_TRUE; // the software renderer does not clip against z, see depth_clamp_range
	raster.polygonMode = VK_POLYGON_MODE_FILL;
	raster.cullMode = VK_CULL_MODE_NONE;
	if (!rect) {
		if (state.cull_front) raster.cullMode |= VK_CULL_MODE_FRONT_BIT;
		if (state.cull_back) raster.cullMode |= VK_CULL_MODE_BACK_BIT;
	}
	raster.frontFace = state.front_ccw ? VK_FRONT_FACE_COUNTER_CLOCKWISE : VK_FRONT_FACE_CLOCKWISE;
	raster.lineWidth = 1.0f;

	VkPipelineMultisampleStateCreateInfo multisample = {};
	multisample.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
	multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

	// A depth clear writes the clear value without a test (the pixel
	// shader exports it)
	VkPipelineDepthStencilStateCreateInfo depth_stencil = {};
	depth_stencil.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
	if (depth) {
		depth_stencil.depthTestEnable = VK_TRUE;
		depth_stencil.depthWriteEnable = state.depth.write || state.depth.clear;
		if (state.depth.clear || !state.depth.test) depth_stencil.depthCompareOp = VK_COMPARE_OP_ALWAYS;
		else depth_stencil.depthCompareOp = (VkCompareOp)state.depth.func; // same order as the register
	}

	VkPipelineColorBlendAttachmentState blends[8] = {};
	VkFormat formats[8];
	for (uint32_t i = 0; i < color_count; i++) {
		const GPURenderState::Target &t = state.targets[i];
		formats[i] = colors[i] ? colors[i]->image.format : VK_FORMAT_UNDEFINED;
		if (!colors[i]) continue;
		VkPipelineColorBlendAttachmentState &b = blends[i];
		b.colorWriteMask = t.mask; // R, G, B, A like the shader outputs
		bool integer = config.targets[i] != Translator::TARGET_FLOAT;
		if (t.rop3 != 0xCC) {
			warn_once(0x0A000000 | t.rop3, StringUtils::format("CB ROP3 0x%02X not implemented", t.rop3));
		}
		if (t.blend && !integer) {
			uint32_t c = t.blend_control;
			uint32_t color_src = c & 0x1F, color_func = (c >> 5) & 7, color_dst = (c >> 8) & 0x1F;
			uint32_t alpha_src = color_src, alpha_func = color_func, alpha_dst = color_dst;
			if ((c >> 29) & 1) {
				alpha_src = (c >> 16) & 0x1F;
				alpha_func = (c >> 21) & 7;
				alpha_dst = (c >> 24) & 0x1F;
			}
			b.blendEnable = VK_TRUE;
			blend_factors(color_src, color_dst, &b.srcColorBlendFactor, &b.dstColorBlendFactor);
			b.colorBlendOp = blend_op(color_func);
			blend_factors(alpha_src, alpha_dst, &b.srcAlphaBlendFactor, &b.dstAlphaBlendFactor);
			b.alphaBlendOp = blend_op(alpha_func);
		}
	}
	VkPipelineColorBlendStateCreateInfo blend = {};
	blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
	blend.attachmentCount = color_count;
	blend.pAttachments = blends;

	VkDynamicState dynamic_states[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR, VK_DYNAMIC_STATE_BLEND_CONSTANTS};
	VkPipelineDynamicStateCreateInfo dynamic = {};
	dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
	dynamic.dynamicStateCount = 3;
	dynamic.pDynamicStates = dynamic_states;

	VkPipelineRenderingCreateInfo rendering = {};
	rendering.sType = VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO;
	rendering.colorAttachmentCount = color_count;
	rendering.pColorAttachmentFormats = formats;
	rendering.depthAttachmentFormat = depth ? VK_FORMAT_D32_SFLOAT : VK_FORMAT_UNDEFINED;

	VkGraphicsPipelineCreateInfo info = {};
	info.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
	info.pNext = &rendering;
	info.stageCount = 2;
	info.pStages = stages;
	info.pVertexInputState = &vertex_input;
	info.pInputAssemblyState = &input_assembly;
	info.pViewportState = &viewport;
	info.pRasterizationState = &raster;
	info.pMultisampleState = &multisample;
	info.pDepthStencilState = &depth_stencil;
	info.pColorBlendState = &blend;
	info.pDynamicState = &dynamic;
	info.layout = pipeline_layout;
	VkPipeline pipeline;
	VulkanDevice::check(vk.vkCreateGraphicsPipelines(vk.device, VK_NULL_HANDLE, 1, &info, nullptr, &pipeline), "vkCreateGraphicsPipelines");
	pipelines[key] = pipeline;
	return pipeline;
}


void GPUVulkanRenderer::draw(const uint32_t *regs, const Draw &draw) {
	state.read(regs, warnings);
	draw_count++;
	bool logging = log_budget > 0;
	if (logging) log_budget--;
	if (draw_count % 1024 == 0) {
		Logger::info("GPU Vulkan renderer: %i draws, %i flushes, %i surface loads, %i ms uploads, %i ms flushes",
			(int)draw_count, (int)flush_count, (int)upload_count, (int)(upload_time * 1000), (int)(download_time * 1000));
	}

	bool any_target = state.depth.enabled && state.depth.write;
	for (int i = 0; i < 8; i++) any_target |= state.targets[i].enabled;
	if (!any_target || !draw.count) return;

	uint32_t prim = regs[VGT_PRIMITIVE_TYPE / 4] & 0x3F;
	std::vector<uint32_t> indices;
	if (!build_indices(regs, draw, prim, indices)) {
		warn_once(0x08000000 | prim, StringUtils::format("primitive type 0x%X not implemented", prim));
		return;
	}
	bool rect = prim == PRIM_RECTLIST;
	uint32_t vertices = rect ? indices.size() / 3 * 6 : indices.size();
	if (!vertices) return;

	Translator::Config config;
	memset(&config, 0, sizeof(config));
	for (int i = 0; i < 8; i++) {
		const GPURenderState::Target &t = state.targets[i];
		if (!t.enabled) config.targets[i] = Translator::TARGET_NONE;
		else if (t.number_type == NUMBER_UINT) config.targets[i] = Translator::TARGET_UINT;
		else if (t.number_type == NUMBER_SINT) config.targets[i] = Translator::TARGET_SINT;
		else config.targets[i] = Translator::TARGET_FLOAT;
	}
	config.rect = rect;
	config.depth_clear = state.depth.enabled && state.depth.clear;
	config.alpha_test = state.alpha_test;
	config.alpha_func = state.alpha_test ? state.alpha_func : 0;
	if (state.alpha_to_mask) {
		warn_once(0x0B000000, "alpha to mask not implemented");
	}
	if (state.samples > 1 || state.special_op == GPURenderState::SPECIAL_RESOLVE_BOX ||
		state.special_op == GPURenderState::SPECIAL_EXPAND_SAMPLES) {
		warn_once(0x0F000000, "MSAA not implemented (one sample, no resolve or expand; --gpu sw has it)");
	}
	if ((state.depth.enabled && (state.depth.copy || state.depth.stencil_clear)) || state.poly_offset[0] || state.poly_offset[1]) {
		warn_once(0x0E000000, "depth copy, stencil clear and polygon offset not implemented");
	}
	config.round_mode = state.round_mode;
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
	std::vector<Texture> textures(code.textures.size());
	std::vector<bool> texture_valid(code.textures.size());
	for (size_t i = 0; i < code.textures.size(); i++) {
		texture_valid[i] = read_texture(regs, code.textures[i].resource, &textures[i]);
		if (!texture_valid[i]) continue;
		const Texture &t = textures[i];
		uint32_t size = t.pitch * (t.height + 127) / 128 * 128 * GPUTextureUnit::format_bits(t.element.format) / 8 * t.layers;
		if (GPUTextureUnit::is_compressed(t.element.format)) size /= 16;
		flush_overlapping(t.base, t.base + size);
	}

	// Render targets
	begin_batch();
	const Surface *colors[8] = {nullptr};
	Surface *color_surfaces[8] = {nullptr};
	uint32_t width = 0x4000, height = 0x4000;
	for (int i = 0; i < 8; i++) {
		if (!state.targets[i].enabled) continue;
		color_surfaces[i] = find_color(state.targets[i]);
		colors[i] = color_surfaces[i];
		width = std::min(width, state.targets[i].pitch);
		height = std::min(height, state.targets[i].height);
	}
	Surface *depth = nullptr;
	if (state.depth.enabled) {
		depth = find_depth(state.depth);
		width = std::min(width, state.depth.pitch);
		height = std::min(height, state.depth.height);
	}
	begin_batch(); // loading a surface may have flushed

	GPURenderState::Scissor scissor = state.scissor;
	scissor.x0 = std::max(scissor.x0, 0);
	scissor.y0 = std::max(scissor.y0, 0);
	scissor.x1 = std::min(scissor.x1, (int32_t)width);
	scissor.y1 = std::min(scissor.y1, (int32_t)height);
	if (scissor.x0 >= scissor.x1 || scissor.y0 >= scissor.y1) return;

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
	uint32_t index_offset = size;
	size += indices.size() * 4;

	Allocation data = allocate_upload(size);
	uint32_t *words = (uint32_t *)data.data;
	memset(words, 0, Translator::DD_HEADER_SIZE * 4);
	uint32_t vte = state.vte_control;
	const float *vp = state.viewport;
	float viewport[6] = {
		vte & 1 ? vp[0] : 1.0f, vte & 2 ? vp[1] : 0.0f, vte & 4 ? vp[2] : 1.0f,
		vte & 8 ? vp[3] : 0.0f, vte & 16 ? vp[4] : 1.0f, vte & 32 ? vp[5] : 0.0f
	};
	for (int i = 0; i < 6; i++) words[Translator::DD_VIEWPORT + i] = as_bits(viewport[i]);
	words[Translator::DD_VTE] = vte;
	words[Translator::DD_NDC_SCALE] = as_bits(2.0f / width);
	words[Translator::DD_NDC_SCALE + 1] = as_bits(2.0f / height);
	words[Translator::DD_PIXEL_SHIFT] = as_bits(0.5f - state.pixel_center);
	words[Translator::DD_INDICES] = index_offset / 4;
	words[Translator::DD_ALPHA_REF] = as_bits(state.alpha_ref);
	words[Translator::DD_DEPTH_CLEAR] = as_bits(state.depth.clear_value);
	words[Translator::DD_BOOL_PS] = regs[SQ_BOOL_CONST_0 / 4];
	words[Translator::DD_BOOL_VS] = regs[SQ_BOOL_CONST_0 / 4 + 1];
	words[Translator::DD_INDEX_OFFSET] = regs[VGT_INDX_OFFSET / 4];
	words[Translator::DD_SUBPIXELS] = as_bits(state.subpixels);
	for (size_t i = 0; i < buffers.size(); i++) {
		words[Translator::DD_BUFFERS + i * 4] = buffer_offsets[i];
		words[Translator::DD_BUFFERS + i * 4 + 1] = buffers[i].size;
		words[Translator::DD_BUFFERS + i * 4 + 2] = buffers[i].stride;
		physmem->read(buffers[i].base, data.data + buffer_offsets[i], buffers[i].size);
	}
	for (size_t i = 0; i < textures.size(); i++) {
		if (!texture_valid[i]) continue;
		words[Translator::DD_TEXTURES + i * 4] = textures[i].width;
		words[Translator::DD_TEXTURES + i * 4 + 1] = textures[i].height;
		words[Translator::DD_TEXTURES + i * 4 + 2] = textures[i].depth;
		words[Translator::DD_TEXTURES + i * 4 + 3] = textures[i].last_level + 1;
	}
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
	memcpy(data.data + index_offset, indices.data(), indices.size() * 4);

	// Descriptors
	if (descriptor_sets == MAX_SETS) {
		warn_once(0x0B000000, "descriptor sets of a batch used up");
		return;
	}
	VkDescriptorSet set;
	VkDescriptorSetAllocateInfo set_info = {};
	set_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
	set_info.descriptorPool = descriptor_pool;
	set_info.descriptorSetCount = 1;
	set_info.pSetLayouts = &set_layout;
	VulkanDevice::check(vk.vkAllocateDescriptorSets(vk.device, &set_info, &set), "vkAllocateDescriptorSets");
	descriptor_sets++;

	VkDescriptorBufferInfo buffer_info = {data.buffer, data.offset, size};
	VkDescriptorImageInfo image_infos[Translator::MAX_TEXTURES] = {};
	VkWriteDescriptorSet writes[1 + Translator::MAX_TEXTURES] = {};
	uint32_t write_count = 0;
	writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
	writes[write_count].dstSet = set;
	writes[write_count].dstBinding = 0;
	writes[write_count].descriptorCount = 1;
	writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
	writes[write_count].pBufferInfo = &buffer_info;
	write_count++;
	for (size_t i = 0; i < textures.size(); i++) {
		if (!texture_valid[i]) {
			// The shader reads zeros for an invalid resource; it still
			// needs an image
			Texture dummy = {};
			dummy.width = dummy.height = dummy.depth = dummy.layers = 1;
			dummy.pitch = 8;
			dummy.element.format = GPUTextureUnit::FMT_8;
			textures[i] = dummy;
		}
		image_infos[i].imageView = upload_texture(regs, code.textures[i].resource, textures[i]);
		image_infos[i].sampler = sampler(regs, code.textures[i].sampler);
		image_infos[i].imageLayout = VK_IMAGE_LAYOUT_GENERAL;
		writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
		writes[write_count].dstSet = set;
		writes[write_count].dstBinding = 1 + i;
		writes[write_count].descriptorCount = 1;
		writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
		writes[write_count].pImageInfo = &image_infos[i];
		write_count++;
	}
	vk.vkUpdateDescriptorSets(vk.device, write_count, writes, 0, nullptr);

	VkPipeline pipe = pipeline(prog, config, colors, depth, rect);

	// Record the draw
	barrier();
	VkRenderingAttachmentInfo color_attachments[8] = {};
	uint32_t color_count = 0;
	for (uint32_t i = 0; i < 8; i++) {
		color_attachments[i].sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
		color_attachments[i].imageView = colors[i] ? colors[i]->image.view : VK_NULL_HANDLE;
		color_attachments[i].imageLayout = VK_IMAGE_LAYOUT_GENERAL;
		color_attachments[i].loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
		color_attachments[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
		if (colors[i]) color_count = i + 1;
	}
	VkRenderingAttachmentInfo depth_attachment = {};
	depth_attachment.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
	depth_attachment.imageView = depth ? depth->image.view : VK_NULL_HANDLE;
	depth_attachment.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
	depth_attachment.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
	depth_attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;

	VkRenderingInfo rendering = {};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea.extent.width = width;
	rendering.renderArea.extent.height = height;
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = color_count;
	rendering.pColorAttachments = color_attachments;
	rendering.pDepthAttachment = depth ? &depth_attachment : nullptr;
	vk.vkCmdBeginRendering(command_buffer, &rendering);

	vk.vkCmdBindPipeline(command_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
	vk.vkCmdBindDescriptorSets(command_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_layout, 0, 1, &set, 0, nullptr);
	VkViewport vkviewport = {0, 0, (float)width, (float)height, 0, 1};
	vk.vkCmdSetViewport(command_buffer, 0, 1, &vkviewport);
	VkRect2D vkscissor = {{scissor.x0, scissor.y0}, {(uint32_t)(scissor.x1 - scissor.x0), (uint32_t)(scissor.y1 - scissor.y0)}};
	vk.vkCmdSetScissor(command_buffer, 0, 1, &vkscissor);
	float constants[4];
	for (int i = 0; i < 4; i++) constants[i] = as_float(regs[CB_BLEND_RED / 4 + i]);
	vk.vkCmdSetBlendConstants(command_buffer, constants);
	vk.vkCmdDraw(command_buffer, vertices, std::max<uint32_t>(draw.instances, 1), 0, 0);
	vk.vkCmdEndRendering(command_buffer);

	// Pixels inside of the scissor may have changed
	auto mark = [&](Surface *s) {
		s->dirty = true;
		s->dirty_rect.x0 = std::min(s->dirty_rect.x0, scissor.x0);
		s->dirty_rect.y0 = std::min(s->dirty_rect.y0, scissor.y0);
		s->dirty_rect.x1 = std::max(s->dirty_rect.x1, scissor.x1);
		s->dirty_rect.y1 = std::max(s->dirty_rect.y1, scissor.y1);
	};
	for (int i = 0; i < 8; i++) {
		if (color_surfaces[i]) mark(color_surfaces[i]);
	}
	if (depth && (state.depth.write || state.depth.clear)) mark(depth);

	if (logging) {
		Logger::info(
			"GPU Vulkan draw %i: prim 0x%X, %i vertices, %i instances, %i buffers, %i textures, area %ix%i, scissor %i %i %i %i",
			(int)draw_count - 1, prim, (int)vertices, (int)draw.instances, (int)buffers.size(), (int)textures.size(),
			(int)width, (int)height, scissor.x0, scissor.y0, scissor.x1, scissor.y1
		);
	}
}
