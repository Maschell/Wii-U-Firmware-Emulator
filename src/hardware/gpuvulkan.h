#pragma once

#include "hardware/gpubackend.h"
#include "hardware/gpuprimitive.h"
#include "hardware/gpushader.h"
#include "hardware/gpuspirv.h"
#include "hardware/gputexture.h"
#include "hardware/gputiling.h"

#include "common/vulkan.h"

#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <cstdint>


class PhysicalMemory;


// Executes the draw packets on the host GPU with Vulkan.
//
// The front end runs on the CPU with the code of the software renderer
// (GPUPrimitiveAssembler: vertex shader, primitive assembly, clipping,
// triangle setup). The triangles go to the host GPU as records in the draw
// data; the fragment shader of GPUShaderTranslator tests the coverage of
// every pixel of a triangle's bounding box, interpolates, runs the guest
// pixel shader and then does the work of the color and depth blocks inside
// a fragment shader interlock, on the bytes of the surfaces in their memory
// layout. So the results are the bytes the software renderer writes, and
// a flush writes back exactly the bytes that changed.
//
// Surfaces (render targets, depth buffers) live in a cache of storage
// buffers that hold the address range of the surface, with a table of the
// byte offset of every element and sample. Emulated memory stays the
// authority: the first use of a surface in a batch compares its address
// range with a snapshot of the memory that the buffer matched last, and
// loads it again if anything changed. Textures are decoded on the CPU into
// a device buffer per texture (the pixel shader filters them like
// GPUTextureUnit), which is used again while the memory they were read from
// is unchanged; a dirty surface that overlaps them is written back first. The software renderer stays the reference: in compare mode the
// results are not written back but compared with emulated memory, which the
// software renderer has updated.
//
// Draws are recorded into one command buffer, which is submitted and waited
// for at flush().
class GPUVulkanRenderer : public GPUBackend {
public:
	GPUVulkanRenderer(PhysicalMemory *physmem, const GPUTiling *tiling, bool compare);
	~GPUVulkanRenderer();

	void reset();
	void draw(const uint32_t *regs, const Draw &draw);
	void flush();
	void log_draws(uint32_t count);
	uint64_t zpass_count(int rb) { return zpass_total[rb & 1]; }

	struct DeviceBuffer {
		VkBuffer buffer;
		VkDeviceMemory memory;
		VkDeviceSize size;
	};

	// A render target or depth buffer in emulated memory and its buffers
	struct Surface {
		bool depth;
		GPUTiling::Surface layout;
		uint32_t slice;
		uint32_t format; // CB format or DB_DEPTH_INFO FORMAT
		uint32_t endian;
		uint32_t element_bytes; // color element or depth value
		uint32_t samples; // >= 1
		uint32_t addr_min, addr_max; // dword aligned, max exclusive
		std::vector<uint32_t> offsets; // per element and sample (depth: depth and stencil offset), from addr_min
		DeviceBuffer data;
		DeviceBuffer offset_buffer;
		std::vector<uint8_t> snapshot; // memory when the buffer matched it last
		bool checked; // compared with memory in this batch
		uint64_t last_flush; // last use
		bool dirty;
		GPURenderState::Scissor dirty_rect;
	};

private:
	// Host visible memory for uploads and the draw data, or for readbacks
	struct HostBuffer {
		VkBuffer buffer;
		VkDeviceMemory memory;
		uint8_t *data;
		VkDeviceSize size;
		VkDeviceSize used;
	};

	struct Allocation {
		VkBuffer buffer;
		VkDeviceSize offset;
		uint8_t *data;
	};

	struct Readback {
		Surface *surface;
		Allocation memory;
	};

	struct VertexBuffer {
		uint32_t base;
		uint32_t size;
		uint32_t stride;
	};

	// Decoded texels of a texture resource (GPUTextureUnit::read_texels),
	// valid while the bytes of memory they come from are unchanged
	struct CachedTexture {
		std::vector<uint32_t> texels; // empty once they are in the buffer
		std::vector<GPUTextureUnit::TexelLevel> levels;
		DeviceBuffer buffer; // the texels for the shader (BINDING_TEXELS)
		uint32_t range[2]; // memory that was read
		bool device; // the range includes device memory: not compared, read again
		std::vector<uint8_t> snapshot; // its bytes
		uint64_t last_use;
	};

	struct Program {
		GPUShaderTranslator::Config config;
		GPUShaderTranslator::Program code;
		VkShaderModule ps;
		VkPipeline pipeline;
	};

	void init();
	void destroy();

	// Command buffer of the current batch
	void begin_batch();
	void submit_and_wait();
	void barrier();

	Allocation allocate_upload(VkDeviceSize size);
	Allocation allocate_readback(VkDeviceSize size);
	Allocation allocate(std::vector<HostBuffer> &buffers, VkDeviceSize size, bool readback);
	void create_buffer(DeviceBuffer *buffer, VkDeviceSize size);
	void destroy_buffer(DeviceBuffer *buffer);
	void upload_buffer(const DeviceBuffer &buffer, VkDeviceSize offset, const void *data, VkDeviceSize size);
	void destroy_surface(Surface *surface);

	// Surface cache
	Surface *find_color(const GPURenderState::Target &target);
	Surface *find_depth(const GPURenderState::DepthBuffer &depth);
	Surface *add_surface(Surface *surface);
	Surface *use_surface(Surface *surface);
	void compare(const Surface *surface, const uint8_t *expected, const uint8_t *result);
	void flush_overlapping(uint32_t start, uint32_t end);

	// Draw inputs
	void make_config(GPUShaderTranslator::Config *config);
	Program *program(const uint32_t *regs, const GPUShaderTranslator::Config &config);
	void write_record(uint32_t *words, const GPUPrimitiveAssembler::Setup &setup);
	const CachedTexture *texels(const uint32_t *regs, uint32_t resource);
	void init_srgb_tables();

	void warn_once(uint32_t key, const std::string &message);

	PhysicalMemory *physmem;
	const GPUTiling *tiling;
	bool compare_mode;

	VulkanDevice vk;
	VkCommandPool command_pool;
	VkCommandBuffer command_buffer;
	VkFence fence;
	VkDescriptorSetLayout set_layout;
	VkPipelineLayout pipeline_layout;
	VkDescriptorPool descriptor_pool;
	VkShaderModule raster_vs;
	DeviceBuffer dummy; // bound to the surface bindings a draw does not use
	uint32_t descriptor_sets; // allocated in this batch
	bool recording;

	std::vector<HostBuffer> uploads;
	std::vector<HostBuffer> readbacks;
	std::vector<std::unique_ptr<Surface>> surfaces;
	std::unordered_multimap<uint64_t, std::unique_ptr<Program>> programs;
	std::map<std::vector<uint32_t>, CachedTexture> texture_cache; // by resource words 0-6
	uint64_t texture_cache_bytes;
	std::vector<DeviceBuffer> retired; // destroyed when the batch that may use them is done
	uint64_t texture_hits, texture_misses;

	GPURenderState state;
	GPUWarnings warnings;
	GPUTextureUnit textures; // of the vertex shader; decodes the texels of the pixel shader
	GPUShader shader;
	GPUPrimitiveAssembler assembler;
	GPUShaderTranslator translator;
	std::vector<GPUPrimitiveAssembler::Triangle> triangles;
	std::vector<GPUPrimitiveAssembler::Setup> setups;
	uint32_t srgb_decode[256];
	uint32_t srgb_encode[256];

	uint32_t draw_count;
	uint32_t log_budget;
	uint64_t flush_count;
	uint64_t zpass_total[2]; // zpass_count()
	std::vector<const uint32_t *> zpass_pending; // the counters of the draws of the batch (host memory)
	uint64_t compared; // surfaces
	uint64_t mismatched; // surfaces with differences
	uint64_t upload_count; // surfaces
	double upload_time; // seconds, statistics
	double download_time;
};
