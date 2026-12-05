#include "hardware/gputiling.h"


// [RE] tcl.rpl 0x10001A20
static const uint32_t BANK_SWAP_ORDER[] = {0, 1, 3, 2, 6, 7, 5, 4};


static uint32_t log2(uint32_t value) {
	uint32_t bits = 0;
	while (value > 1) {
		value >>= 1;
		bits++;
	}
	return bits;
}

static uint32_t bit(uint32_t value, int index) {
	return (value >> index) & 1;
}


GPUTiling::GPUTiling() {
	reset();
}

void GPUTiling::reset() {
	set_config(0);
}

void GPUTiling::set_config(uint32_t value) {
	static const uint32_t PIPES[] = {1, 2, 4, 8, 1, 1, 1, 1};
	num_pipes = PIPES[(value >> 1) & 7];
	num_banks = (value & 0x10) ? 8 : 4;
	group_bytes = (value & 0x40) ? 512 : 256;
	row_size = 1024 << ((value >> 8) & 3);
	swap_size = 128 << ((value >> 11) & 3);
	split_size = 1024 << ((value >> 14) & 3);
}

bool GPUTiling::is_macro_tiled(uint32_t tile_mode) {
	return tile_mode >= TILED_2D_THIN1 && tile_mode <= TILED_3B_THICK;
}

uint32_t GPUTiling::thickness(uint32_t tile_mode) {
	switch (tile_mode) {
		case TILED_1D_THICK:
		case TILED_2D_THICK:
		case TILED_2B_THICK:
		case TILED_3D_THICK:
		case TILED_3B_THICK:
			return 4;
	}
	return 1;
}

static bool is_bank_swapped(uint32_t tile_mode) {
	return (tile_mode >= GPUTiling::TILED_2B_THIN1 && tile_mode <= GPUTiling::TILED_2B_THICK) ||
		tile_mode == GPUTiling::TILED_3B_THIN1 || tile_mode == GPUTiling::TILED_3B_THICK;
}

// Macro tile aspect ratio: THIN2 tiles are half as wide and twice as high,
// THIN4 tiles a quarter as wide and four times as high
static uint32_t aspect_ratio(uint32_t tile_mode) {
	switch (tile_mode) {
		case GPUTiling::TILED_2D_THIN2:
		case GPUTiling::TILED_2B_THIN2:
			return 2;
		case GPUTiling::TILED_2D_THIN4:
		case GPUTiling::TILED_2B_THIN4:
			return 4;
	}
	return 1;
}

// Bit n of the result is the coordinate bit named in the table
uint32_t GPUTiling::pixel_index(uint32_t x, uint32_t y, uint32_t z, uint32_t bpp, uint32_t tile_mode, TileType type) const {
	uint32_t thick = thickness(tile_mode);
	uint32_t b[9] = {0};
	if (type == TILE_THICK) {
		b[0] = bit(x, 0); b[1] = bit(y, 0); b[2] = bit(z, 0);
		b[3] = bit(x, 1); b[4] = bit(y, 1); b[5] = bit(z, 1);
		b[6] = bit(x, 2); b[7] = bit(y, 2);
	}
	else {
		if (type == TILE_DISPLAYABLE) {
			switch (bpp) {
				case 8:
					b[0] = bit(x, 0); b[1] = bit(x, 1); b[2] = bit(x, 2);
					b[3] = bit(y, 1); b[4] = bit(y, 0); b[5] = bit(y, 2);
					break;
				case 16:
					b[0] = bit(x, 0); b[1] = bit(x, 1); b[2] = bit(x, 2);
					b[3] = bit(y, 0); b[4] = bit(y, 1); b[5] = bit(y, 2);
					break;
				case 64:
					b[0] = bit(x, 0); b[1] = bit(y, 0); b[2] = bit(x, 1);
					b[3] = bit(x, 2); b[4] = bit(y, 1); b[5] = bit(y, 2);
					break;
				case 128:
					b[0] = bit(y, 0); b[1] = bit(x, 0); b[2] = bit(x, 1);
					b[3] = bit(x, 2); b[4] = bit(y, 1); b[5] = bit(y, 2);
					break;
				default: // 32, 96
					b[0] = bit(x, 0); b[1] = bit(x, 1); b[2] = bit(y, 0);
					b[3] = bit(x, 2); b[4] = bit(y, 1); b[5] = bit(y, 2);
					break;
			}
		}
		else {
			b[0] = bit(x, 0); b[1] = bit(y, 0); b[2] = bit(x, 1);
			b[3] = bit(y, 1); b[4] = bit(x, 2); b[5] = bit(y, 2);
		}
		if (thick > 1) {
			b[6] = bit(z, 0);
			b[7] = bit(z, 1);
		}
	}
	if (thick == 8) {
		b[8] = bit(z, 2);
	}

	uint32_t index = 0;
	for (int i = 0; i < 9; i++) {
		index |= b[i] << i;
	}
	return index;
}

uint32_t GPUTiling::pipe_from_coord(uint32_t x, uint32_t y) const {
	switch (num_pipes) {
		case 2:
			return bit(x, 3) ^ bit(y, 3);
		case 4:
			return (bit(x, 4) ^ bit(y, 3)) | ((bit(x, 3) ^ bit(y, 4)) << 1);
		case 8:
			return (bit(x, 5) ^ bit(y, 3)) | ((bit(x, 4) ^ bit(x, 5) ^ bit(y, 4)) << 1) |
				((bit(x, 3) ^ bit(y, 5)) << 2);
	}
	return 0;
}

uint32_t GPUTiling::bank_from_coord(uint32_t x, uint32_t y) const {
	if (num_banks == 4) {
		uint32_t b0 = ((x >> 3) ^ (y / (16 * num_pipes))) & 1;
		uint32_t b1 = ((x >> 4) ^ (y / (8 * num_pipes))) & 1;
		return b0 | (b1 << 1);
	}
	if (num_banks == 8) {
		uint32_t b0 = ((x >> 3) ^ (y / (32 * num_pipes))) & 1;
		uint32_t b1 = ((x >> 4) ^ (y / (16 * num_pipes)) ^ (y / (32 * num_pipes))) & 1;
		uint32_t b2 = ((x >> 5) ^ (y / (8 * num_pipes))) & 1;
		return b0 | (b1 << 1) | (b2 << 2);
	}
	return 0;
}

uint32_t GPUTiling::rotation(uint32_t tile_mode) const {
	if (tile_mode >= TILED_2D_THIN1 && tile_mode <= TILED_2B_THICK) {
		return num_pipes * ((num_banks >> 1) - 1);
	}
	if (tile_mode >= TILED_3D_THIN1 && tile_mode <= TILED_3B_THICK) {
		return num_pipes < 4 ? 1 : (num_pipes >> 1) - 1;
	}
	return 0;
}

// [RE] ComputeSurfaceBankSwappedWidth 0x02007340, one sample
uint32_t GPUTiling::bank_swapped_width(uint32_t tile_mode, uint32_t bpp, uint32_t pitch) const {
	uint32_t bytes_per_sample = 8 * bpp;
	uint32_t samples = thickness(tile_mode) > 1 ? 4 : 1;
	uint32_t bytes_per_tile_slice = samples * bytes_per_sample;

	uint32_t swap_tiles = (swap_size >> 1) / bpp;
	if (!swap_tiles) swap_tiles = 1;
	uint32_t swap_width = swap_tiles * 8 * num_banks;
	uint32_t height_bytes = samples * aspect_ratio(tile_mode) * num_pipes * bpp;
	uint32_t swap_max = num_pipes * num_banks * row_size / height_bytes;
	uint32_t swap_min = group_bytes * 8 * num_banks / bytes_per_tile_slice;

	uint32_t width = swap_width < swap_min ? swap_min : swap_width;
	if (width > swap_max) width = swap_max;
	while (width >= 2 * pitch) width >>= 1;
	return width;
}

uint32_t GPUTiling::linear_address(const Surface &surface, uint32_t x, uint32_t y, uint32_t slice) const {
	uint32_t slice_bytes = surface.pitch * surface.height * surface.bpp / 8;
	return surface.base + slice * slice_bytes + (y * surface.pitch + x) * surface.bpp / 8;
}

uint32_t GPUTiling::micro_tiled_address(const Surface &surface, uint32_t x, uint32_t y, uint32_t slice, uint32_t tile_offset) const {
	uint32_t thick = thickness(surface.tile_mode);
	uint32_t micro_tile_bytes = (64 * thick * surface.bpp + 7) / 8;
	uint32_t micro_tile_index = (y >> 3) * (surface.pitch >> 3) + (x >> 3);
	uint32_t slice_bytes = (surface.pitch * surface.height * thick * surface.bpp + 7) / 8;
	uint32_t slice_offset = slice_bytes * (slice / thick);
	uint32_t pixel_offset = surface.bpp * pixel_index(x, y, slice, surface.bpp, surface.tile_mode, surface.tile_type) / 8;
	if (tile_offset != NO_TILE_OFFSET) pixel_offset = tile_offset;
	return surface.base + slice_offset + micro_tile_index * micro_tile_bytes + pixel_offset;
}

uint32_t GPUTiling::macro_tiled_address(const Surface &surface, uint32_t x, uint32_t y, uint32_t slice, uint32_t tile_offset) const {
	uint32_t group_bits = log2(group_bytes);
	uint32_t pipe_bits = log2(num_pipes);
	uint32_t bank_bits = log2(num_banks);
	uint32_t thick = thickness(surface.tile_mode);
	uint32_t bpp = surface.bpp;

	// The swizzle in the low bits of the base address [V]. Macro tiled
	// surfaces are aligned to at least 2 KiB, so the bits are free.
	uint32_t swizzle = (surface.base >> 8) & 7;
	uint32_t pipe_swizzle = swizzle % num_pipes;
	uint32_t bank_swizzle = swizzle / num_pipes;
	uint32_t base = surface.base & ~0x7FF;

	uint32_t elem_offset = bpp * pixel_index(x, y, slice, bpp, surface.tile_mode, surface.tile_type) / 8;
	if (tile_offset != NO_TILE_OFFSET) elem_offset = tile_offset;

	uint32_t pipe = pipe_from_coord(x, y);
	uint32_t bank = bank_from_coord(x, y);
	uint32_t bank_pipe = pipe + num_pipes * bank;
	uint32_t slice_in = thick > 1 ? slice >> 2 : slice;
	bank_pipe ^= (pipe_swizzle + num_pipes * bank_swizzle) + slice_in * rotation(surface.tile_mode);
	bank_pipe %= num_pipes * num_banks;
	pipe = bank_pipe % num_pipes;
	bank = bank_pipe / num_pipes;

	uint32_t slice_bytes = (surface.pitch * surface.height * thick * bpp + 7) / 8;
	uint32_t slice_offset = slice_bytes * (slice / thick);

	uint32_t ratio = aspect_ratio(surface.tile_mode);
	uint32_t macro_tile_pitch = 8 * num_banks / ratio;
	uint32_t macro_tile_height = 8 * num_pipes * ratio;
	uint32_t macro_tiles_per_row = surface.pitch / macro_tile_pitch;
	uint32_t macro_tile_bytes = (thick * bpp * macro_tile_height * macro_tile_pitch + 7) / 8;
	uint32_t macro_tile_x = x / macro_tile_pitch;
	uint32_t macro_tile_y = y / macro_tile_height;
	uint32_t macro_tile_offset = (macro_tile_x + macro_tiles_per_row * macro_tile_y) * macro_tile_bytes;

	if (is_bank_swapped(surface.tile_mode)) {
		uint32_t swap_index = macro_tile_pitch * macro_tile_x / bank_swapped_width(surface.tile_mode, bpp, surface.pitch);
		bank ^= BANK_SWAP_ORDER[swap_index & (num_banks - 1)];
	}

	uint32_t group_mask = (1 << group_bits) - 1;
	uint32_t total_offset = elem_offset + ((macro_tile_offset + slice_offset) >> (bank_bits + pipe_bits));
	uint32_t offset_high = (total_offset & ~group_mask) << (bank_bits + pipe_bits);
	uint32_t offset_low = total_offset & group_mask;
	return base + (offset_high | offset_low | (pipe << group_bits) | (bank << (group_bits + pipe_bits)));
}

uint32_t GPUTiling::address(const Surface &surface, uint32_t x, uint32_t y, uint32_t slice) const {
	if (surface.tile_mode <= LINEAR_ALIGNED) return linear_address(surface, x, y, slice);
	if (surface.tile_mode <= TILED_1D_THICK) return micro_tiled_address(surface, x, y, slice, NO_TILE_OFFSET);
	return macro_tiled_address(surface, x, y, slice, NO_TILE_OFFSET);
}

uint32_t GPUTiling::micro_tile_index(const Surface &surface, uint32_t x, uint32_t y) const {
	return pixel_index(x, y, 0, surface.bpp, surface.tile_mode, surface.tile_type);
}

uint32_t GPUTiling::micro_tile_address(const Surface &surface, uint32_t x, uint32_t y, uint32_t offset) const {
	if (surface.tile_mode <= TILED_1D_THICK) return micro_tiled_address(surface, x, y, 0, offset);
	return macro_tiled_address(surface, x, y, 0, offset);
}
