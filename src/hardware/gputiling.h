#pragma once

#include <cstdint>


// Surface addressing of the GPU (R7xx tiling: linear, 1D micro tiled and
// 2D/3D macro tiled surfaces). It is used by everything inside the GPU that
// reads or writes a surface (render targets, textures, scanout).
//
// [RE] tcl.rpl R600AddrLib (same addresses in the debug and retail build):
// HwlInitGlobalParams 0x0200A488, ComputePixelIndexWithinMicroTile
// 0x020057D0, ComputePipeFromCoordWoRotation 0x02008094,
// ComputeBankFromCoordWoRotation 0x02008120, ComputeSurfaceRotationFromTileMode
// 0x020064F0, ComputeSurfaceAddrFromCoordMicroTiled 0x02007F38,
// ComputeSurfaceAddrFromCoordMacroTiled 0x02008210, bank swap order at
// 0x10001A20. Multisampled surfaces: the samples of an element follow each
// other inside the micro tile (colour: one block of elements per sample,
// depth: the samples of an element together); a micro tile bigger than the
// sample split is spread over sample slices (ComputeSurfaceAddrFromCoord-
// MacroTiled 0x02008210, macro tiled modes only) [V console, gx2t_msaa tri_*
// expanded images].
class GPUTiling {
public:
	// ARRAY_MODE of CB_COLOR*_INFO, SQ_TEX_RESOURCE and D1GRPH_CONTROL
	enum TileMode {
		LINEAR_GENERAL = 0,
		LINEAR_ALIGNED = 1,
		TILED_1D_THIN1 = 2,
		TILED_1D_THICK = 3,
		TILED_2D_THIN1 = 4,
		TILED_2D_THIN2 = 5,
		TILED_2D_THIN4 = 6,
		TILED_2D_THICK = 7,
		TILED_2B_THIN1 = 8,
		TILED_2B_THIN2 = 9,
		TILED_2B_THIN4 = 10,
		TILED_2B_THICK = 11,
		TILED_3D_THIN1 = 12,
		TILED_3D_THICK = 13,
		TILED_3B_THIN1 = 14,
		TILED_3B_THICK = 15
	};

	// Order of the pixels inside a micro tile (AddrTileType)
	enum TileType {
		TILE_DISPLAYABLE,
		TILE_NON_DISPLAYABLE,
		TILE_DEPTH_SAMPLE_ORDER,
		TILE_THICK
	};

	struct Surface {
		// Byte address. For macro tiled modes bits 8-10 are the pipe/bank
		// swizzle (pipe + pipes * bank), not part of the address.
		uint32_t base;
		uint32_t pitch; // in elements
		uint32_t height; // in elements
		uint32_t bpp; // bits per element
		uint32_t tile_mode;
		TileType tile_type;
		uint32_t samples = 1; // MSAA samples per element (macro tiled modes)
	};

	GPUTiling();

	void reset();

	// GB_TILING_CONFIG: PIPE_TILING (3-1), BANK_TILING (5-4), GROUP_SIZE
	// (7-6), BANK_SWAPS (13-11), SAMPLE_SPLIT (15-14) [RE HwlInitGlobalParams]
	void set_config(uint32_t value);

	// Byte address of the element at (x, y) in the given slice
	uint32_t address(const Surface &surface, uint32_t x, uint32_t y, uint32_t slice = 0, uint32_t sample = 0) const;

	// Index of the element at (x, y) inside its micro tile (tiled modes)
	uint32_t micro_tile_index(const Surface &surface, uint32_t x, uint32_t y) const;

	// Address of byte offset of the micro tile that holds (x, y), slice 0
	// (tiled modes). For blocks with their own layout inside a micro tile:
	// the depth block (GPUDepthLayout). Like the elements, the bytes of a
	// micro tile need not be contiguous in memory (pipe interleave).
	uint32_t micro_tile_address(const Surface &surface, uint32_t x, uint32_t y, uint32_t offset) const;

	// Mip level of a texture: the levels from 1 follow each other from the
	// mip address on (see level). The geometry of one level:
	struct Level {
		uint32_t offset; // bytes from the mip address (level 0: from the base)
		uint32_t tile_mode;
		uint32_t pitch; // in elements
		uint32_t height; // in elements, aligned
		uint32_t width; // in texels
		uint32_t texel_height; // in texels
		uint32_t depth; // slices of a 3D texture at this level
	};

	// Geometry of mip level n of a surface with the given level 0. Elements of
	// block compressed formats are 4x4 blocks (block = true). depth: slices
	// of the surface (3D: the depth, cube: 6, array: the count); is_3d: the
	// depth gets smaller with the level.
	Level level(uint32_t tile_mode, uint32_t bpp, bool block, uint32_t width, uint32_t height, uint32_t depth,
		bool is_3d, bool is_cube, uint32_t n) const;

	static bool is_macro_tiled(uint32_t tile_mode);
	static uint32_t thickness(uint32_t tile_mode);

private:
	static const uint32_t NO_TILE_OFFSET = 0xFFFFFFFF;

	uint32_t pixel_index(uint32_t x, uint32_t y, uint32_t z, uint32_t bpp, uint32_t tile_mode, TileType type) const;
	uint32_t pipe_from_coord(uint32_t x, uint32_t y) const;
	uint32_t bank_from_coord(uint32_t x, uint32_t y) const;
	uint32_t rotation(uint32_t tile_mode) const;
	uint32_t bank_swapped_width(uint32_t tile_mode, uint32_t bpp, uint32_t pitch) const;

	uint32_t linear_address(const Surface &surface, uint32_t x, uint32_t y, uint32_t slice) const;
	// tile_offset: byte offset inside the micro tile, or NO_TILE_OFFSET for the
	// element at (x, y)
	uint32_t micro_tiled_address(const Surface &surface, uint32_t x, uint32_t y, uint32_t slice, uint32_t tile_offset) const;
	uint32_t macro_tiled_address(const Surface &surface, uint32_t x, uint32_t y, uint32_t slice, uint32_t sample, uint32_t tile_offset) const;

	uint32_t num_pipes;
	uint32_t num_banks;
	uint32_t group_bytes; // pipe interleave
	uint32_t row_size;
	uint32_t swap_size;
	uint32_t split_size;
};
