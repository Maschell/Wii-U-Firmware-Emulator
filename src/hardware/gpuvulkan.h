#pragma once

#include "hardware/gpubackend.h"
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
// The register state of a draw becomes a graphics pipeline (blend, depth,
// culling, formats) and a pair of shaders from GPUShaderTranslator. Render
// targets and depth buffers live in a surface cache: a surface is loaded
// from emulated memory (detiled with GPUTiling and converted with the
// element formats of GPUTextureUnit) and written back (converted and tiled
// again) when flush() is called. Emulated memory stays the authority: the
// first use of a surface in a batch compares its address range with a
// snapshot of the memory that the image matched last, and loads it again if
// anything changed. Textures and vertex buffers are read from emulated
// memory for every draw; a dirty surface that overlaps them is written back
// first. The software renderer stays the reference: in compare mode the
// results are not written back but compared with emulated memory, which the
// software renderer has updated.
//
// Draws are recorded into one command buffer, which is submitted and waited
// for at flush(). Not implemented, like in the software renderer: stencil,
// lines and points, multisampling, mip maps, stream out, geometry shaders.
class GPUVulkanRenderer : public GPUBackend {
public:
	GPUVulkanRenderer(PhysicalMemory *physmem, const GPUTiling *tiling, bool compare);
	~GPUVulkanRenderer();

	void reset();
	void draw(const uint32_t *regs, const Draw &draw);
	void flush();
	void log_draws(uint32_t count);

	struct Image {
		VkImage image;
		VkDeviceMemory memory;
		VkImageView view;
		VkFormat format;
		uint32_t width;
		uint32_t height;
		uint32_t layers;
		uint32_t texel_size; // bytes
	};

	// A render target or depth buffer in emulated memory and its image
	struct Surface {
		bool depth;
		GPUTiling::Surface layout;
		uint32_t slice;
		uint32_t format; // CB format or DB_DEPTH_INFO FORMAT
		uint32_t number_type;
		uint32_t comp_swap;
		uint32_t endian;
		GPUTextureUnit::Element element; // in memory
		GPUTextureUnit::Element image_element; // in the image
		uint32_t addr_min, addr_max; // bytes, max exclusive
		std::vector<uint32_t> offsets; // of every element, from addr_min
		std::vector<uint8_t> snapshot; // memory when the image matched it last
		bool exact; // the image holds exactly the values in memory
		bool copy; // RGBA8 in memory and in the image: no conversion
		bool checked; // compared with memory in this batch
		uint64_t last_flush; // last use
		Image image;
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

	struct Texture {
		uint32_t dim;
		uint32_t tile_mode;
		bool tile_thick;
		uint32_t pitch;
		uint32_t width;
		uint32_t height;
		uint32_t depth;
		uint32_t layers;
		uint32_t base;
		uint32_t base_array;
		uint32_t last_level;
		uint32_t endian;
		GPUTextureUnit::Element element;
	};

	struct VertexBuffer {
		uint32_t base;
		uint32_t size;
		uint32_t stride;
	};

	struct Program {
		GPUShaderTranslator::Program code;
		VkShaderModule vs;
		VkShaderModule ps;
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
	void create_image(Image *image, VkFormat format, uint32_t width, uint32_t height, uint32_t layers, bool depth, bool texture);
	void destroy_image(Image *image);

	// Surface cache
	Surface *find_color(const GPURenderState::Target &target);
	Surface *find_depth(const GPURenderState::DepthBuffer &depth);
	Surface *add_surface(Surface *surface);
	Surface *use_surface(Surface *surface);
	void upload_surface(Surface *surface, const uint8_t *memory);
	void convert_back(const Surface *surface, const uint8_t *pixels, uint8_t *memory);
	bool compare(const Surface *surface, const uint8_t *expected, const uint8_t *result);
	void flush_overlapping(uint32_t start, uint32_t end);
	static VkFormat color_format(uint32_t format, uint32_t number_type, GPUTextureUnit::Element *element);
	void color_texel(const Surface *surface, const uint8_t *element, uint8_t *texel);
	void memory_texel(const Surface *surface, const uint8_t *texel, uint8_t *element);

	// Draw inputs
	bool read_texture(const uint32_t *regs, uint32_t resource, Texture *texture);
	VkImageView upload_texture(const uint32_t *regs, uint32_t resource, const Texture &texture);
	VkSampler sampler(const uint32_t *regs, uint32_t index);
	bool build_indices(const uint32_t *regs, const Draw &draw, uint32_t prim, std::vector<uint32_t> &indices);
	Program *program(const uint32_t *regs, const GPUShaderTranslator::Config &config);
	// Depth clamp range of the pipeline if it is not 0 - 1
	bool depth_clamp_range(const GPURenderState &state, VkDepthClampRangeEXT *range);
	VkPipeline pipeline(Program *program, const GPUShaderTranslator::Config &config, const Surface *const *colors,
		const Surface *depth, bool rect);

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
	uint32_t descriptor_sets; // allocated in this batch
	bool recording;

	std::vector<HostBuffer> uploads;
	std::vector<HostBuffer> readbacks;
	std::vector<std::unique_ptr<Surface>> surfaces;
	std::vector<Image> batch_images; // textures, destroyed after the batch
	std::map<std::vector<uint32_t>, VkImageView> batch_textures; // resource words -> view
	std::map<uint32_t, VkSampler> samplers;
	std::unordered_multimap<uint64_t, std::unique_ptr<Program>> programs;
	std::map<std::vector<uint32_t>, VkPipeline> pipelines;

	GPURenderState state;
	GPUShaderTranslator translator;
	GPUWarnings warnings;

	uint32_t draw_count;
	uint32_t log_budget;
	uint64_t flush_count;
	uint64_t compared; // surfaces
	uint64_t rounding; // surfaces with differences of one unit only
	uint64_t mismatched; // surfaces with larger differences
	uint64_t upload_count; // surfaces
	double upload_time; // seconds, statistics
	double download_time;
};
