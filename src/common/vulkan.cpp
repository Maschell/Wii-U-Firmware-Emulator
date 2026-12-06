#include "common/vulkan.h"
#include "common/exceptions.h"
#include "common/logger.h"
#include "common/platform.h"

#include <cstring>
#include <vector>


#ifdef _WIN32
static const char *LOADER = "vulkan-1.dll";
#else
static const char *LOADER = "libvulkan.so.1";
#endif


VulkanDevice::VulkanDevice() {
	library = nullptr;
	instance = VK_NULL_HANDLE;
	physical_device = VK_NULL_HANDLE;
	device = VK_NULL_HANDLE;
	queue = VK_NULL_HANDLE;
	queue_family = 0;
	vkGetInstanceProcAddr = nullptr;
	vkCreateInstance = nullptr;
#define VULKAN_FUNCTION_CLEAR(name) name = nullptr;
	VULKAN_INSTANCE_FUNCTIONS(VULKAN_FUNCTION_CLEAR)
	VULKAN_DEVICE_FUNCTIONS(VULKAN_FUNCTION_CLEAR)
#undef VULKAN_FUNCTION_CLEAR
}

VulkanDevice::~VulkanDevice() {
	if (device) {
		vkDeviceWaitIdle(device);
		vkDestroyDevice(device, nullptr);
	}
	if (instance) vkDestroyInstance(instance, nullptr);
	if (library) platform_free_library(library);
}

void VulkanDevice::check(VkResult result, const char *what) {
	if (result < 0) {
		runtime_error("Vulkan: %s failed (VkResult %i)", std::string(what), (int)result);
	}
}

int VulkanDevice::memory_type(uint32_t type_bits, VkMemoryPropertyFlags flags) const {
	for (uint32_t i = 0; i < memory_properties.memoryTypeCount; i++) {
		if ((type_bits >> i) & 1 && (memory_properties.memoryTypes[i].propertyFlags & flags) == flags) {
			return i;
		}
	}
	return -1;
}

void VulkanDevice::init(const char *application) {
	library = platform_load_library(LOADER);
	if (!library) runtime_error("Vulkan: %s not found", std::string(LOADER));
	vkGetInstanceProcAddr = (PFN_vkGetInstanceProcAddr)platform_library_symbol(library, "vkGetInstanceProcAddr");
	if (!vkGetInstanceProcAddr) runtime_error("Vulkan: vkGetInstanceProcAddr not found");
	vkCreateInstance = (PFN_vkCreateInstance)vkGetInstanceProcAddr(VK_NULL_HANDLE, "vkCreateInstance");

	VkApplicationInfo app = {};
	app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
	app.pApplicationName = application;
	app.apiVersion = VK_API_VERSION_1_3;
	VkInstanceCreateInfo instance_info = {};
	instance_info.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
	instance_info.pApplicationInfo = &app;
	check(vkCreateInstance(&instance_info, nullptr, &instance), "vkCreateInstance");

#define VULKAN_FUNCTION_INSTANCE(name) \
	name = (PFN_##name)vkGetInstanceProcAddr(instance, #name); \
	if (!name) runtime_error("Vulkan: %s not found", std::string(#name));
	VULKAN_INSTANCE_FUNCTIONS(VULKAN_FUNCTION_INSTANCE)
#undef VULKAN_FUNCTION_INSTANCE

	// The first device with Vulkan 1.3, a discrete GPU if there is one
	uint32_t count = 0;
	vkEnumeratePhysicalDevices(instance, &count, nullptr);
	std::vector<VkPhysicalDevice> devices(count);
	vkEnumeratePhysicalDevices(instance, &count, devices.data());
	for (VkPhysicalDevice candidate : devices) {
		VkPhysicalDeviceProperties props;
		vkGetPhysicalDeviceProperties(candidate, &props);
		if (props.apiVersion < VK_API_VERSION_1_3) continue;
		if (!physical_device || props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
			physical_device = candidate;
			properties = props;
			if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) break;
		}
	}
	if (!physical_device) runtime_error("Vulkan: no device with Vulkan 1.3");
	vkGetPhysicalDeviceMemoryProperties(physical_device, &memory_properties);

	uint32_t extension_count = 0;
	vkEnumerateDeviceExtensionProperties(physical_device, nullptr, &extension_count, nullptr);
	std::vector<VkExtensionProperties> extensions(extension_count);
	vkEnumerateDeviceExtensionProperties(physical_device, nullptr, &extension_count, extensions.data());
	auto has_extension = [&](const char *name) {
		for (const VkExtensionProperties &extension : extensions) {
			if (!strcmp(extension.extensionName, name)) return true;
		}
		return false;
	};

	if (!has_extension(VK_EXT_FRAGMENT_SHADER_INTERLOCK_EXTENSION_NAME)) {
		runtime_error("Vulkan: %s lacks VK_EXT_fragment_shader_interlock", std::string(properties.deviceName));
	}
	VkPhysicalDeviceFragmentShaderInterlockFeaturesEXT interlock = {};
	interlock.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_SHADER_INTERLOCK_FEATURES_EXT;
	VkPhysicalDeviceVulkan13Features features13 = {};
	features13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
	features13.pNext = &interlock;
	VkPhysicalDeviceFeatures2 features = {};
	features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
	features.pNext = &features13;
	vkGetPhysicalDeviceFeatures2(physical_device, &features);
	if (!features13.dynamicRendering || !features.features.fragmentStoresAndAtomics || !features.features.shaderInt64 ||
		!features.features.shaderFloat64 || !interlock.fragmentShaderPixelInterlock)
	{
		runtime_error("Vulkan: %s lacks dynamic rendering, fragment stores, 64 bit integers and floats or pixel interlock",
			std::string(properties.deviceName));
	}

	uint32_t families = 0;
	vkGetPhysicalDeviceQueueFamilyProperties(physical_device, &families, nullptr);
	std::vector<VkQueueFamilyProperties> family_props(families);
	vkGetPhysicalDeviceQueueFamilyProperties(physical_device, &families, family_props.data());
	queue_family = families;
	for (uint32_t i = 0; i < families; i++) {
		if (family_props[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) {
			queue_family = i;
			break;
		}
	}
	if (queue_family == families) runtime_error("Vulkan: no graphics queue");

	float priority = 1.0f;
	VkDeviceQueueCreateInfo queue_info = {};
	queue_info.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
	queue_info.queueFamilyIndex = queue_family;
	queue_info.queueCount = 1;
	queue_info.pQueuePriorities = &priority;

	VkPhysicalDeviceFragmentShaderInterlockFeaturesEXT enable_interlock = {};
	enable_interlock.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_SHADER_INTERLOCK_FEATURES_EXT;
	enable_interlock.fragmentShaderPixelInterlock = VK_TRUE;
	VkPhysicalDeviceVulkan13Features enable13 = {};
	enable13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
	enable13.pNext = &enable_interlock;
	enable13.dynamicRendering = VK_TRUE;
	VkPhysicalDeviceFeatures2 enable = {};
	enable.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
	enable.pNext = &enable13;
	enable.features.fragmentStoresAndAtomics = VK_TRUE;
	enable.features.shaderInt64 = VK_TRUE;
	enable.features.shaderFloat64 = VK_TRUE;
	std::vector<const char *> enabled_extensions = {VK_EXT_FRAGMENT_SHADER_INTERLOCK_EXTENSION_NAME};

	VkDeviceCreateInfo device_info = {};
	device_info.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
	device_info.pNext = &enable;
	device_info.queueCreateInfoCount = 1;
	device_info.pQueueCreateInfos = &queue_info;
	device_info.enabledExtensionCount = enabled_extensions.size();
	device_info.ppEnabledExtensionNames = enabled_extensions.data();
	check(vkCreateDevice(physical_device, &device_info, nullptr, &device), "vkCreateDevice");

#define VULKAN_FUNCTION_DEVICE(name) \
	name = (PFN_##name)vkGetDeviceProcAddr(device, #name); \
	if (!name) runtime_error("Vulkan: %s not found", std::string(#name));
	VULKAN_DEVICE_FUNCTIONS(VULKAN_FUNCTION_DEVICE)
#undef VULKAN_FUNCTION_DEVICE

	vkGetDeviceQueue(device, queue_family, 0, &queue);
	Logger::info("Vulkan: %s", std::string(properties.deviceName));
}
