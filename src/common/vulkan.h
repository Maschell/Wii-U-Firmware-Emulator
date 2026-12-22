#pragma once

// The Vulkan loader is loaded at run time, so that the emulator still runs
// (with the software renderer) on a system without Vulkan, and stays a
// static executable on Windows.
#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>

#include <cstdint>


#define VULKAN_INSTANCE_FUNCTIONS(F) \
	F(vkDestroyInstance) \
	F(vkEnumeratePhysicalDevices) \
	F(vkGetPhysicalDeviceProperties) \
	F(vkGetPhysicalDeviceFeatures2) \
	F(vkGetPhysicalDeviceQueueFamilyProperties) \
	F(vkGetPhysicalDeviceMemoryProperties) \
	F(vkGetPhysicalDeviceFormatProperties) \
	F(vkEnumerateDeviceExtensionProperties) \
	F(vkCreateDevice) \
	F(vkGetDeviceProcAddr)

#define VULKAN_DEVICE_FUNCTIONS(F) \
	F(vkDestroyDevice) \
	F(vkGetDeviceQueue) \
	F(vkQueueSubmit) \
	F(vkDeviceWaitIdle) \
	F(vkCreateCommandPool) \
	F(vkDestroyCommandPool) \
	F(vkResetCommandPool) \
	F(vkAllocateCommandBuffers) \
	F(vkBeginCommandBuffer) \
	F(vkEndCommandBuffer) \
	F(vkCreateFence) \
	F(vkDestroyFence) \
	F(vkWaitForFences) \
	F(vkResetFences) \
	F(vkCreateBuffer) \
	F(vkDestroyBuffer) \
	F(vkGetBufferMemoryRequirements) \
	F(vkAllocateMemory) \
	F(vkFreeMemory) \
	F(vkBindBufferMemory) \
	F(vkBindImageMemory) \
	F(vkMapMemory) \
	F(vkInvalidateMappedMemoryRanges) \
	F(vkCreateImage) \
	F(vkDestroyImage) \
	F(vkGetImageMemoryRequirements) \
	F(vkCreateImageView) \
	F(vkDestroyImageView) \
	F(vkCreateSampler) \
	F(vkDestroySampler) \
	F(vkCreateShaderModule) \
	F(vkDestroyShaderModule) \
	F(vkCreateDescriptorSetLayout) \
	F(vkDestroyDescriptorSetLayout) \
	F(vkCreatePipelineLayout) \
	F(vkDestroyPipelineLayout) \
	F(vkCreateGraphicsPipelines) \
	F(vkCreateComputePipelines) \
	F(vkDestroyPipeline) \
	F(vkCreateDescriptorPool) \
	F(vkDestroyDescriptorPool) \
	F(vkResetDescriptorPool) \
	F(vkAllocateDescriptorSets) \
	F(vkUpdateDescriptorSets) \
	F(vkCmdPipelineBarrier) \
	F(vkCmdCopyBuffer) \
	F(vkCmdCopyBufferToImage) \
	F(vkCmdCopyImageToBuffer) \
	F(vkCmdBeginRendering) \
	F(vkCmdEndRendering) \
	F(vkCmdBindPipeline) \
	F(vkCmdBindDescriptorSets) \
	F(vkCmdSetViewport) \
	F(vkCmdSetScissor) \
	F(vkCmdSetBlendConstants) \
	F(vkCmdDraw) \
	F(vkCmdDispatch) \
	F(vkCreateQueryPool) \
	F(vkDestroyQueryPool) \
	F(vkCmdResetQueryPool) \
	F(vkCmdWriteTimestamp) \
	F(vkGetQueryPoolResults) \
	F(vkCmdPushConstants)


// A Vulkan 1.3 device with one graphics queue and the function pointers to
// use it. The features that the GPU renderer needs are required: dynamic
// rendering, stores and atomics in fragment shaders, 64 bit integers and
// floats and the pixel interlock of VK_EXT_fragment_shader_interlock.
class VulkanDevice {
public:
	VulkanDevice();
	~VulkanDevice();

	// Throws runtime_error if Vulkan or a suitable device is not available
	void init(const char *application);

	// Index of a memory type, or -1
	int memory_type(uint32_t type_bits, VkMemoryPropertyFlags flags) const;

	// Throws runtime_error if result is an error
	static void check(VkResult result, const char *what);

	PFN_vkGetInstanceProcAddr vkGetInstanceProcAddr;
	PFN_vkCreateInstance vkCreateInstance;
#define VULKAN_FUNCTION_MEMBER(name) PFN_##name name;
	VULKAN_INSTANCE_FUNCTIONS(VULKAN_FUNCTION_MEMBER)
	VULKAN_DEVICE_FUNCTIONS(VULKAN_FUNCTION_MEMBER)
#undef VULKAN_FUNCTION_MEMBER

	VkInstance instance;
	VkPhysicalDevice physical_device;
	VkDevice device;
	VkQueue queue;
	uint32_t queue_family;
	VkPhysicalDeviceProperties properties;
	VkPhysicalDeviceMemoryProperties memory_properties;

private:
	void *library;
};
