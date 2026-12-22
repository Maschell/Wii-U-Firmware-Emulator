#pragma once

#include "hardware/gpubackend.h"
#include "hardware/gpuprimitive.h"
#include "hardware/gpushader.h"
#include "hardware/gpuspirv.h"
#include "hardware/gputexture.h"
#include "hardware/gputiling.h"

#include "common/threadpool.h"
#include "common/vulkan.h"

#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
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
// buffers, with a table of the byte offset of every element and sample.
// Surfaces with overlapping addresses share one buffer, a region of memory,
// so they see what the others wrote. Emulated memory stays the authority:
// the first use of a region in a batch or after a sync() compares it with a
// snapshot of the memory that the buffer matched last, and loads it again if
// anything changed. Textures are decoded on the CPU into
// a device buffer per texture (the pixel shader filters them like
// GPUTextureUnit), which is used again while the memory they were read from
// is unchanged; a dirty surface that overlaps them is written back first. A
// texture inside of a region (a rendered image) is decoded from the region on
// the host GPU instead, by a compute shader per element format.
// The software renderer stays the reference: in compare mode the
// results are not written back but compared with emulated memory, which the
// software renderer has updated.
//
// Draws are recorded into a batch. A flush() submits it, waits for it and
// writes the results to memory. A fence() submits it too, but the next batch
// is recorded while the host GPU works: the results go to memory, and the
// fence retires, when the batch is done (poll). A sync() (cache flush of the
// guest) keeps the results in the regions.
class GPUVulkanRenderer : public GPUBackend {
public:
	GPUVulkanRenderer(PhysicalMemory *physmem, const GPUTiling *tiling, bool compare);
	~GPUVulkanRenderer();

	void reset();
	void draw(const uint32_t *regs, const Draw &draw);
	void flush();
	void sync();
	void fence(const std::function<void()> &retire);
	void poll();
	void log_draws(uint32_t count);
	uint64_t zpass_count(int rb) { return zpass_total[rb & 1]; }

	struct DeviceBuffer {
		VkBuffer buffer;
		VkDeviceMemory memory;
		VkDeviceSize size;
	};

	// A range of emulated memory with surfaces and its copy on the host GPU
	struct Region {
		uint32_t start, end; // aligned to 256 bytes
		DeviceBuffer data;
		std::vector<uint8_t> snapshot; // memory when the buffer matched it last
		bool checked; // compared with memory since the last flush or sync
		std::vector<std::pair<uint32_t, uint32_t>> dirty; // addresses written since the last flush, sorted, disjoint
		uint64_t serial; // of the last write to the buffer, unique over all regions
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
		uint32_t addr_min, addr_max; // aligned to 256 bytes and to dwords, max exclusive
		std::vector<uint32_t> offsets; // per element and sample (depth: depth and stencil offset), from addr_min
		Region *region; // holds the bytes
		DeviceBuffer offset_buffer;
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
		Region *region;
		uint32_t start, end; // addresses
		Allocation memory;
	};

	// GPU_VULKAN_PROFILE (config.h)
	struct ProfileEntry {
		uint32_t shader; // address of the pixel shader, 0 = texture decoder
		uint64_t pixels; // of the bounding box
	};

	// Command buffers that are submitted one after the other, and everything
	// that is in use until the host GPU is done with them
	struct Batch {
		VkCommandPool command_pool;
		std::vector<VkCommandBuffer> command_buffers;
		size_t submitted; // command buffers that the host GPU has
		VkFence fence;
		VkDescriptorPool descriptor_pool;
		uint32_t descriptor_sets; // allocated
		std::vector<HostBuffer> uploads;
		std::vector<HostBuffer> readbacks;
		std::vector<DeviceBuffer> retired; // destroyed when the batch is done
		std::vector<const uint32_t *> zpass; // occlusion counters of the draws (host memory)
		std::vector<Readback> results; // go to memory when the batch is done
		std::vector<std::function<void()>> fences; // called after that
		VkQueryPool query_pool;
		std::vector<ProfileEntry> profile_entries; // two queries each
		bool done; // with watch_lock: the fence is signaled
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

	// A texture that is decoded from a region, valid while the serial of the
	// region is unchanged
	struct RegionTexture {
		std::vector<GPUTextureUnit::TexelLevel> levels;
		uint32_t range[2]; // addresses of the texels
		uint32_t count; // texels
		DeviceBuffer addresses; // of every texel
		DeviceBuffer buffer; // the decoded texels (BINDING_TEXELS)
		uint64_t serial;
		uint64_t last_use;
	};

	// Compute shader that decodes the texels of an element format
	struct Decoder {
		bool supported;
		DeviceBuffer table; // value and integer code of every code of the components
		VkShaderModule module;
		VkPipeline pipeline;
	};

	// Decoded texels of a texture of a draw
	struct BoundTexture {
		const std::vector<GPUTextureUnit::TexelLevel> *levels = nullptr; // null: no texture
		const DeviceBuffer *buffer = nullptr;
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
	void begin_commands();
	void submit(VkFence signal);
	void submit_early(uint64_t pixels);
	void create_batch(Batch *batch);
	void destroy_batch(Batch *batch);
	void end_batch();
	void finish_batch();
	void finish_all();
	bool batch_done(const Batch *batch);
	void write_results(const Batch *batch);
	void drop_unused();
	void watch();
	void flush_for(const char *cause);
	void wait_overlapping(uint32_t start, uint32_t end);
	bool unfinished(const Region *region);
	void barrier();

	Allocation allocate_upload(VkDeviceSize size);
	Allocation allocate_readback(VkDeviceSize size);
	Allocation allocate(std::vector<HostBuffer> &buffers, VkDeviceSize size, bool readback);
	void create_buffer(DeviceBuffer *buffer, VkDeviceSize size);
	void destroy_buffer(DeviceBuffer *buffer);
	VkDescriptorSet allocate_set();
	void upload_buffer(const DeviceBuffer &buffer, VkDeviceSize offset, const void *data, VkDeviceSize size);
	void destroy_surface(Surface *surface);

	// Surface cache
	Surface *find_color(const GPURenderState::Target &target);
	Surface *find_depth(const GPURenderState::DepthBuffer &depth);
	Surface *add_surface(Surface *surface);
	Surface *use_surface(Surface *surface);
	Region *find_region(uint32_t start, uint32_t end);
	Region *containing_region(uint32_t start, uint32_t end);
	void check_region(Region *region);
	void mark_dirty(Region *region, uint32_t start, uint32_t end);
	void clear_regions();
	void compare(const Surface *surface, const uint8_t *expected, const uint8_t *result);
	void flush_overlapping(uint32_t start, uint32_t end);

	// Draw inputs
	void make_config(GPUShaderTranslator::Config *config);
	Program *program(const uint32_t *regs, const GPUShaderTranslator::Config &config);
	void write_record(uint32_t *words, const GPUPrimitiveAssembler::Setup &setup);
	const CachedTexture *texels(const uint32_t *regs, uint32_t resource);
	const RegionTexture *region_texels(const uint32_t *regs, uint32_t resource, const GPUTextureUnit::Texture &texture);
	const Decoder &decoder(const GPUTextureUnit::Texture &texture);
	void flush_inputs(const uint32_t *regs, const Draw &draw);
	void init_srgb_tables();
	bool test_fma();

	void warn_once(uint32_t key, const std::string &message);

	PhysicalMemory *physmem;
	const GPUTiling *tiling;
	bool compare_mode;

	VulkanDevice vk;
	std::vector<std::unique_ptr<Batch>> free_batches;
	std::unique_ptr<Batch> batch; // the one that is recorded
	std::deque<std::unique_ptr<Batch>> running; // on the host GPU, oldest first
	uint32_t unsubmitted_draws; // in the current command buffer
	uint64_t unsubmitted_pixels;
	VkCommandBuffer command_buffer; // the one that is recorded
	VkDescriptorSetLayout set_layout;
	VkPipelineLayout pipeline_layout;
	VkShaderModule raster_vs;
	DeviceBuffer dummy; // bound to the surface bindings a draw does not use
	bool recording;

	// Waits for the fences of the running batches in their order
	std::thread watcher;
	std::mutex watch_lock;
	std::condition_variable watch_wake; // watching or watch_stop changed
	std::condition_variable watch_done; // a batch is done
	std::deque<Batch *> watching;
	uint32_t stress_count = 0; // GPU_VULKAN_STRESS
	bool watch_stop;

	std::vector<std::unique_ptr<Surface>> surfaces;
	std::vector<std::unique_ptr<Region>> regions; // disjoint
	uint64_t region_serial;
	std::map<std::vector<uint32_t>, RegionTexture> region_textures; // by resource words 0-6
	uint64_t region_texture_bytes;
	std::map<std::vector<uint32_t>, Decoder> decoders; // by element format and endian
	std::unordered_multimap<uint64_t, std::unique_ptr<Program>> programs;
	std::map<std::vector<uint32_t>, CachedTexture> texture_cache; // by resource words 0-6
	uint64_t texture_cache_bytes;
	uint64_t texture_hits, texture_misses;

	GPURenderState state;
	GPUWarnings warnings;
	GPUTextureUnit textures; // of the vertex shader; decodes the texels of the pixel shader
	GPUShader shader;
	ThreadPool pool; // before the assembler, which uses it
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
	uint64_t compared; // surfaces
	uint64_t mismatched; // surfaces with differences
	uint64_t upload_count; // surfaces
	double upload_time; // seconds, statistics
	double download_time;

	struct ProfileTotal {
		double time; // seconds on the host GPU
		uint64_t pixels;
		uint32_t draws;
	};
	void profile_begin(uint32_t shader, uint64_t pixels);
	void profile_end();
	void profile_collect(Batch *batch);
	void profile_log();
	std::map<uint32_t, ProfileTotal> profile_totals;
	uint64_t profile_vertices, profile_triangles;
	double profile_shade;
	double profile_wait, profile_write, profile_front, profile_texture, profile_draw, profile_compile; // seconds of the CPU
	uint32_t profile_programs; // compiled
	uint64_t profile_bytes; // read back
	const char *flush_cause; // of the next flush
	std::map<std::string, uint32_t> profile_causes;
	std::chrono::steady_clock::time_point profile_start;
};
