#pragma once

#include "hardware/gputiling.h"

#include <mutex>
#include <vector>

#include <cstdint>


class PhysicalMemory;


// Texture and vertex fetch unit: reads vertex buffers and textures that are
// described by the resource and sampler registers (SQ_TEX_RESOURCE_WORD0-6,
// SQ_TEX_SAMPLER_WORD0-2).
//
// [R] AMD "R700-Family Instruction Set Architecture" and the public R6xx/R7xx
// register reference for the resource words, formats and number formats.
// Results are 32 bit floats for normalized and scaled formats, and raw
// integers for integer formats.
class GPUTextureUnit {
public:
	// FMT_* of DATA_FORMAT (resources, vertex fetch) and CB_COLOR*_INFO
	enum Format {
		FMT_INVALID = 0x00,
		FMT_8 = 0x01,
		FMT_4_4 = 0x02,
		FMT_3_3_2 = 0x03,
		FMT_16 = 0x05,
		FMT_16_FLOAT = 0x06,
		FMT_8_8 = 0x07,
		FMT_5_6_5 = 0x08,
		FMT_6_5_5 = 0x09,
		FMT_1_5_5_5 = 0x0A,
		FMT_4_4_4_4 = 0x0B,
		FMT_5_5_5_1 = 0x0C,
		FMT_32 = 0x0D,
		FMT_32_FLOAT = 0x0E,
		FMT_16_16 = 0x0F,
		FMT_16_16_FLOAT = 0x10,
		FMT_8_24 = 0x11,
		FMT_8_24_FLOAT = 0x12,
		FMT_24_8 = 0x13,
		FMT_24_8_FLOAT = 0x14,
		FMT_10_11_11 = 0x15,
		FMT_10_11_11_FLOAT = 0x16,
		FMT_11_11_10 = 0x17,
		FMT_11_11_10_FLOAT = 0x18,
		FMT_2_10_10_10 = 0x19,
		FMT_8_8_8_8 = 0x1A,
		FMT_10_10_10_2 = 0x1B,
		FMT_X24_8_32_FLOAT = 0x1C,
		FMT_32_32 = 0x1D,
		FMT_32_32_FLOAT = 0x1E,
		FMT_16_16_16_16 = 0x1F,
		FMT_16_16_16_16_FLOAT = 0x20,
		FMT_32_32_32_32 = 0x22,
		FMT_32_32_32_32_FLOAT = 0x23,
		FMT_8_8_8 = 0x2C,
		FMT_16_16_16 = 0x2D,
		FMT_16_16_16_FLOAT = 0x2E,
		FMT_32_32_32 = 0x2F,
		FMT_32_32_32_FLOAT = 0x30,
		FMT_BC1 = 0x31,
		FMT_BC2 = 0x32,
		FMT_BC3 = 0x33,
		FMT_BC4 = 0x34,
		FMT_BC5 = 0x35
	};

	// NUM_FORMAT_ALL
	enum NumFormat {
		NUM_NORM = 0,
		NUM_INT = 1,
		NUM_SCALED = 2
	};

	struct VertexFetch {
		uint32_t buffer; // resource index
		uint32_t index; // element index
		uint32_t offset; // bytes
		bool use_const_fields; // take the format from the resource
		uint32_t format;
		uint32_t num_format;
		bool format_signed;
		uint32_t endian;
	};

	struct TextureFetch {
		uint32_t inst; // TEX_INST
		uint32_t resource;
		uint32_t sampler;
		float coord[4];
		uint32_t coord_bits[4]; // the same, as raw bits (LD)
		bool normalized[4]; // COORD_TYPE
		bool interpolated; // the coordinates are an unchanged interpolated pixel shader input
		int32_t offset[3]; // texels
		float gradients[2][4]; // SAMPLE_G*: derivatives of the coordinate in x and y
		float derivatives[2][4]; // of the coordinate in the quad (SAMPLE, SAMPLE_LB, SAMPLE_C*, GET_LOD)
		bool quad; // a pixel shader that runs per quad: derivatives are valid
	};

	// Description of a surface in memory with its element format, as used
	// by textures and render targets
	struct Element {
		uint32_t format;
		uint32_t num_format;
		bool format_signed[4];
		bool srgb;
	};

	GPUTextureUnit(PhysicalMemory *physmem, const GPUTiling *tiling);

	void reset();

	// A vertex buffer with the format of its elements
	struct VertexElement {
		Element element;
		uint32_t endian;
		uint32_t bits[4]; // of the components
		uint32_t bytes;
		uint32_t align;
		uint32_t base, size, stride;
		bool raw32; // 32 bit integer components without conversion
	};

	// The parts of fetch_vertex. vertex_element: false if the resource is not a
	// buffer or the format is unknown. vertex_offset: the offset of an element
	// in the buffer, false if it is out of bounds. read_vertex: the bytes of
	// the element (16 at most) after the endian swap.
	static bool vertex_element(const uint32_t *regs, const VertexFetch &fetch, VertexElement *e);
	static bool vertex_offset(const VertexElement &e, uint32_t index, uint32_t offset, uint32_t *result);
	static void read_vertex(PhysicalMemory *physmem, const VertexElement &e, uint32_t offset, uint8_t *data);
	static bool decode_vertex(const VertexElement &e, const uint8_t *data, uint32_t *result);

	bool fetch_vertex(const uint32_t *regs, const VertexFetch &fetch, uint32_t *result);
	bool fetch_texture(const uint32_t *regs, const TextureFetch &fetch, uint32_t *result);

	// Size of one element in bits, 0 if the format is not supported. The
	// element of a block compressed format is a block of 4x4 texels.
	static uint32_t format_bits(uint32_t format);
	static bool is_compressed(uint32_t format);

	// Bits of the components x-w (x from the lowest bit, 0 = not in the
	// format) and whether they are floats. False for unknown and block
	// compressed formats.
	static bool format_components(uint32_t format, uint32_t *bits, bool *is_float);

	// Converts one element (little endian bytes) to four values
	static bool decode(const Element &element, const uint8_t *data, uint32_t *result);

	// Converts four values (as returned by decode) to one element, as the
	// color block writes them; blended: the values come from the blender
	static bool encode(const Element &element, const uint32_t *values, uint8_t *data, bool blended = false);

	// Texel (x, y) of a BC1-BC5 block, as floats. snorm: signed BC4/BC5.
	static void decode_block(uint32_t format, const uint8_t *data, uint32_t x, uint32_t y, uint32_t *result,
		bool snorm = false);

	// A texture resource as fetch_texture uses it
	struct Texture {
		uint32_t dim;
		uint32_t tile_mode;
		bool tile_thick;
		uint32_t pitch;
		uint32_t width;
		uint32_t height;
		uint32_t depth;
		uint32_t base;
		uint32_t mip_base;
		uint32_t slice_height; // elements between two slices, 0: height
		uint32_t base_level;
		uint32_t last_level;
		uint32_t base_array;
		uint32_t samples = 1;
		uint32_t endian;
		uint32_t swizzle[4];
		Element element;
	};

	// One mip level of the texels that read_texels returns
	struct TexelLevel {
		uint32_t width;
		uint32_t height;
		uint32_t slices; // array slices or 3D depth
		uint32_t offset; // index of the first dword in the texel data
	};

	// The fields of the resource words res[0-6] (SQ_TEX_RESOURCE_WORD0-6);
	// false if they do not describe a texture of a supported format
	static bool parse_resource(const uint32_t *res, Texture *texture);

	// Number of components a texture fetch of the format returns before they
	// are repeated (0 = unknown format)
	static uint32_t fetch_components(uint32_t format);

	// Whether bilinear filtering works on the integer codes of the texels of
	// an uncompressed format (see sample_level)
	static bool filters_codes(const Element &element);

	// The border color of a sampler for a texture of the element format, as
	// sample_level uses it: the values and the integer codes of the unsigned
	// normalized components
	static void sampler_border(const uint32_t *regs, uint32_t sampler, const Element &element, uint32_t *values,
		uint32_t *codes);

	// For the Vulkan renderer: the texels of every level of the view of a
	// texture resource, as read_texel_raw returns them (4 dwords per texel
	// and sample; slices from the first slice of the view), followed by their
	// integer codes (4 more dwords) if filters_codes. Texel (x, y) of slice s,
	// sample i is at offset + (((s * height + y) * width + x) * samples + i) *
	// stride, stride 4 or 8. range (optional): the bytes of memory that were
	// read, [range[0], range[1]).
	bool read_texels(const uint32_t *regs, uint32_t resource, std::vector<uint32_t> *data,
		std::vector<TexelLevel> *levels, uint32_t *range = nullptr);

	// The byte address of every texel that read_texels decodes, in the same
	// order (one per texel and sample), and the levels (offsets as there).
	// Not for block compressed formats.
	bool texel_addresses(const uint32_t *regs, uint32_t resource, std::vector<uint32_t> *addresses,
		std::vector<TexelLevel> *levels);

	// The four values of an element as read_texel_raw returns them. False if
	// the format is not supported.
	static bool decode_texel(const Element &element, const uint8_t *data, uint32_t *result);

private:
	std::vector<Texture> texel_levels(const Texture &texture, std::vector<TexelLevel> *levels, uint64_t *total);
	static GPUTiling::Surface texel_surface(const Texture &texture);
	bool read_texture(const uint32_t *regs, uint32_t index, Texture *texture);
	void select_level(const Texture &texture, uint32_t level, Texture *result);
	void sample_level(const uint32_t *regs, const TextureFetch &fetch, const Texture &texture, float u, float v,
		uint32_t slice, bool bilinear, uint32_t *raw);
	void read_texel(const Texture &texture, int32_t x, int32_t y, uint32_t slice, float *result);
	void read_texel_raw(const Texture &texture, uint32_t x, uint32_t y, uint32_t slice, uint32_t *result, uint32_t sample = 0,
		uint32_t *range = nullptr);

	void warn_once(uint32_t key, const char *message);

	PhysicalMemory *physmem;
	const GPUTiling *tiling;

	std::mutex warn_mutex; // draws are shaded by several threads
	std::vector<uint32_t> warned;
};
