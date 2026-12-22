
#include "hardware/uvdh264.h"

#include "physicalmemory.h"

#include "common/logger.h"

#include <algorithm>

#include <cstdlib>
#include <cstring>


// Motion vector prediction and direct modes (ITU-T H.264, 8.4.1). The
// firmware passes only the reference indices and the vector differences.

static int median(int a, int b, int c) {
	return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

// Entry of a reference list: bits 0-4 surface number, 5-6 fields, 7 long
// term reference [RE: 0x600063FC]
uint32_t UVDH264Decoder::list_entry(int list, int ref) {
	uint32_t value = reg((list ? INTER_REF_LIST1 : INTER_REF_LIST0) + (ref >> 1) * 4);
	return (value >> ((ref & 1) * 8)) & 0xFF;
}

int32_t UVDH264Decoder::reference_poc(int list, int ref) {
	int index = list * 0x20 + (ref & 15) * 2;
	return std::min(ref_poc[index], ref_poc[index + 1]);
}

int32_t UVDH264Decoder::current_poc() {
	return std::min((int32_t)reg(INTER_POC_TOP), (int32_t)reg(INTER_POC_BOTTOM));
}

// DistScaleFactor (8-197 to 8-202), returns false if there is no scaling
bool UVDH264Decoder::distance_scale(int ref0, int ref1, int *scale) {
	int poc0 = reference_poc(0, ref0);
	int td = std::min(std::max(reference_poc(1, ref1) - poc0, -128), 127);
	if (td == 0 || (list_entry(0, ref0) & 0x80)) return false;
	int tb = std::min(std::max(current_poc() - poc0, -128), 127);
	int tx = (16384 + std::abs(td / 2)) / td;
	*scale = std::min(std::max((tb * tx + 32) >> 6, -1024), 1023);
	return true;
}

void UVDH264Decoder::set_reference(int list, int block8, int ref) {
	mb->ref[list][block8] = ref;
	mb->surface[list][block8] = ref < 0 ? -1 : (int)(list_entry(list, ref) & 0x1F);
}

void UVDH264Decoder::fill_motion(int list, int x, int y, int w, int h, Vector mv) {
	for (int j = y; j < y + h; j++) {
		for (int i = x; i < x + w; i++) {
			mb->mv[list][j * 4 + i] = mv;
			motion_done[list] |= 1 << (j * 4 + i);
		}
	}
}

// Returns false if the block is not available
bool UVDH264Decoder::motion_neighbor(int list, int x, int y, int *ref, Vector *mv) {
	Macroblock *other = mb;
	int index = (y & 3) * 4 + (x & 3);
	if (x >= 0 && x < 4 && y >= 0) {
		if (!(motion_done[list] & (1 << index))) return false;
	}
	else {
		if (x > 3 && y >= 0) return false;
		other = neighbor(x < 0 ? -1 : x > 3 ? 1 : 0, y < 0 ? -1 : 0);
		if (!other) return false;
	}
	*ref = other->ref[list][(index >> 3) * 2 + ((index >> 1) & 1)];
	*mv = *ref < 0 ? Vector{0, 0} : other->mv[list][index];
	return true;
}

// Position and size in 4x4 blocks
UVDH264Decoder::Vector UVDH264Decoder::predict_vector(int list, int ref, int x, int y, int w, int h) {
	int refs[3] = {-1, -1, -1};
	Vector mvs[3] = {};
	bool a = motion_neighbor(list, x - 1, y, &refs[0], &mvs[0]);
	bool b = motion_neighbor(list, x, y - 1, &refs[1], &mvs[1]);
	bool c = motion_neighbor(list, x + w, y - 1, &refs[2], &mvs[2]);
	if (!c) c = motion_neighbor(list, x - 1, y - 1, &refs[2], &mvs[2]);

	if (w == 4 && h == 2) {
		int n = y == 0 ? 1 : 0;
		if (refs[n] == ref) return mvs[n];
	}
	else if (w == 2 && h == 4) {
		int n = x == 0 ? 0 : 2;
		if (refs[n] == ref) return mvs[n];
	}

	if (a && !b && !c) return mvs[0];
	int same = 0;
	Vector found = {0, 0};
	for (int i = 0; i < 3; i++) {
		if (refs[i] == ref) {
			same++;
			found = mvs[i];
		}
	}
	if (same == 1) return found;
	return {
		(int16_t)median(mvs[0].x, mvs[1].x, mvs[2].x),
		(int16_t)median(mvs[0].y, mvs[1].y, mvs[2].y)
	};
}

UVDH264Decoder::Vector UVDH264Decoder::skip_vector() {
	int ref_a, ref_b;
	Vector mv_a, mv_b;
	Vector zero = {0, 0};
	if (!motion_neighbor(0, -1, 0, &ref_a, &mv_a)) return zero;
	if (!motion_neighbor(0, 0, -1, &ref_b, &mv_b)) return zero;
	if (ref_a == 0 && mv_a == zero) return zero;
	if (ref_b == 0 && mv_b == zero) return zero;
	return predict_vector(0, 0, 0, 0, 4, 4);
}

uint8_t *UVDH264Decoder::motion_pointer(uint32_t base) {
	int size = motion_format() == MOTION_8X8 ? 0x80 : 0xC0;
	return (uint8_t *)physmem->hostPointer(base + mb_index * size);
}

// The order of the values in memory is our own [V]: reference indices,
// surface numbers, vectors
UVDH264Decoder::StoredMotion UVDH264Decoder::load_motion() {
	StoredMotion motion;
	const uint8_t *data = motion_pointer(reg(MB_COL_MOTION_BASE));
	memcpy(motion.ref, data, 8);
	memcpy(motion.surface, data + 8, 8);
	data += 16;
	if (motion_format() == MOTION_8X8) {
		for (int i = 0; i < 32; i++) {
			int block = ((i >> 3) & 1) * 2 + ((i >> 1) & 1);
			memcpy(&motion.mv[i >> 4][i & 15], data + ((i >> 4) * 4 + block) * sizeof(Vector), sizeof(Vector));
		}
	}
	else memcpy(motion.mv, data, sizeof(motion.mv));
	return motion;
}

void UVDH264Decoder::store_motion() {
	// Not needed without B slices
	if (motion_format() == MOTION_BASELINE) return;

	uint8_t *data = motion_pointer(reg(MB_MOTION_BASE));
	memcpy(data, mb->ref, 8);
	memcpy(data + 8, mb->surface, 8);
	data += 16;
	if (motion_format() == MOTION_8X8) {
		static const uint8_t CORNERS[4] = {0, 3, 12, 15};
		for (int i = 0; i < 8; i++) {
			memcpy(data + i * sizeof(Vector), &mb->mv[i >> 2][CORNERS[i & 3]], sizeof(Vector));
		}
	}
	else memcpy(data, mb->mv, sizeof(mb->mv));
}

// 8.4.1.2.2, blocks is a mask of the 8x8 blocks
void UVDH264Decoder::spatial_direct(int blocks) {
	int refs[2];
	Vector vectors[2] = {};
	for (int list = 0; list < 2; list++) {
		// The neighbors are those of the whole macroblock
		int ref[3] = {-1, -1, -1};
		Vector mv;
		motion_neighbor(list, -1, 0, &ref[0], &mv);
		motion_neighbor(list, 0, -1, &ref[1], &mv);
		if (!motion_neighbor(list, 4, -1, &ref[2], &mv)) motion_neighbor(list, -1, -1, &ref[2], &mv);
		refs[list] = -1;
		for (int i = 0; i < 3; i++) {
			if (ref[i] >= 0 && (refs[list] < 0 || ref[i] < refs[list])) refs[list] = ref[i];
		}
		if (refs[list] >= 0) vectors[list] = predict_vector(list, refs[list], 0, 0, 4, 4);
	}
	bool zero = refs[0] < 0 && refs[1] < 0;
	if (zero) refs[0] = refs[1] = 0;

	StoredMotion col = load_motion();
	bool long_term = list_entry(1, 0) & 0x80;
	bool inference = reg(INTER_PICTURE) & 0x40000000;
	for (int block = 0; block < 4; block++) {
		if (!(blocks & (1 << block))) continue;
		set_reference(0, block, refs[0]);
		set_reference(1, block, refs[1]);
		int col_list = col.ref[0][block] >= 0 ? 0 : 1;
		bool col_zero = !long_term && col.ref[col_list][block] == 0;
		for (int sub = 0; sub < 4; sub++) {
			int x = (block & 1) * 2 + (sub & 1);
			int y = (block >> 1) * 2 + (sub >> 1);
			int corner = inference ? (block >> 1) * 12 + (block & 1) * 3 : y * 4 + x;
			Vector mv_col = col.mv[col_list][corner];
			bool still = col_zero && std::abs(mv_col.x) <= 1 && std::abs(mv_col.y) <= 1;
			for (int list = 0; list < 2; list++) {
				Vector mv = vectors[list];
				if (refs[list] < 0 || zero || (refs[list] == 0 && still)) mv = {0, 0};
				fill_motion(list, x, y, 1, 1, mv);
			}
		}
	}
}

// 8.4.1.2.3
void UVDH264Decoder::temporal_direct(int blocks) {
	StoredMotion col = load_motion();
	bool inference = reg(INTER_PICTURE) & 0x40000000;
	int ref_count = (reg(INTER_SLICE) >> 2) & 0x3F;
	for (int block = 0; block < 4; block++) {
		if (!(blocks & (1 << block))) continue;
		int col_list = col.ref[0][block] >= 0 ? 0 : 1;
		bool intra = col.ref[col_list][block] < 0;
		int ref0 = 0;
		if (!intra) {
			for (int i = 0; i < std::min(ref_count, 32); i++) {
				if ((int)(list_entry(0, i) & 0x1F) == col.surface[col_list][block]) {
					ref0 = i;
					break;
				}
			}
		}
		set_reference(0, block, ref0);
		set_reference(1, block, 0);
		int scale;
		bool scaled = distance_scale(ref0, 0, &scale);
		for (int sub = 0; sub < 4; sub++) {
			int x = (block & 1) * 2 + (sub & 1);
			int y = (block >> 1) * 2 + (sub >> 1);
			int corner = inference ? (block >> 1) * 12 + (block & 1) * 3 : y * 4 + x;
			Vector mv_col = intra ? Vector{0, 0} : col.mv[col_list][corner];
			Vector mv0 = mv_col;
			Vector mv1 = {0, 0};
			if (scaled) {
				mv0.x = (scale * mv_col.x + 128) >> 8;
				mv0.y = (scale * mv_col.y + 128) >> 8;
				mv1.x = mv0.x - mv_col.x;
				mv1.y = mv0.y - mv_col.y;
			}
			fill_motion(0, x, y, 1, 1, mv0);
			fill_motion(1, x, y, 1, 1, mv1);
		}
	}
}

UVDH264Decoder::Vector UVDH264Decoder::read_vector() {
	uint32_t value = inter_pos < inter_data.size() ? inter_data[inter_pos++] : 0;
	return {(int16_t)((int32_t)(value << 17) >> 17), (int16_t)((int32_t)(value << 3) >> 18)};
}

// INTER_MB receives a header, the reference indices of the lists (6 bits for
// each 8x8 block, list 1 also in P slices) and the differences of the coded
// vectors: for each partition the blocks of list 0, then those of list 1
// [RE: 0x6000AA4C, 0x6000E580]. Skipped and direct macroblocks have only the
// header.
void UVDH264Decoder::read_motion() {
	uint32_t type = reg(MB_TYPE);
	motion_done[0] = motion_done[1] = 0;

	bool b_slice = slice_type() == SLICE_B;
	bool spatial = reg(INTER_WEIGHTS) & 0x200;
	if (b_slice && ((reg(MB_MODE) >> 1) & 15) != 6) {
		unsupported("colocated picture", reg(MB_MODE));
	}

	if (mb->type == MB_DIRECT) {
		if (!b_slice) {
			for (int i = 0; i < 4; i++) set_reference(0, i, 0);
			fill_motion(0, 0, 0, 4, 4, skip_vector());
		}
		else if (spatial) spatial_direct(15);
		else temporal_direct(15);
		return;
	}

	uint32_t ref_data[2] = {};
	inter_pos = 1;
	for (int list = 0; list < 2; list++) {
		if (inter_pos < inter_data.size()) ref_data[list] = inter_data[inter_pos++];
	}

	int w = mb->type == MB_16X16 || mb->type == MB_16X8 ? 4 : 2;
	int h = mb->type == MB_16X16 || mb->type == MB_8X16 ? 4 : 2;
	for (int y = 0; y < 4; y += h) {
		for (int x = 0; x < 4; x += w) {
			int block = y + x / 2;
			int prediction = (type >> (block * 2)) & 3;
			int shape = mb->type == MB_8X8 ? (type >> (8 + block * 2)) & 3 : (int)SHAPE_8X8;
			if (prediction == PRED_DIRECT) {
				if (spatial) {
					// The neighbors are those of the macroblock
					uint32_t done[2] = {motion_done[0], motion_done[1]};
					motion_done[0] = motion_done[1] = 0;
					spatial_direct(1 << block);
					motion_done[0] |= done[0];
					motion_done[1] |= done[1];
				}
				else temporal_direct(1 << block);
				continue;
			}

			for (int list = 0; list < 2; list++) {
				bool used = prediction == PRED_BI || prediction == list;
				int ref = used ? (int)((ref_data[list] >> (block * 6)) & 0x1F) : -1;
				for (int j = y / 2; j < (y + h) / 2; j++) {
					for (int i = x / 2; i < (x + w) / 2; i++) set_reference(list, j * 2 + i, ref);
				}
				if (!used) {
					fill_motion(list, x, y, w, h, {0, 0});
					continue;
				}
				int sw = shape == SHAPE_4X8 || shape == SHAPE_4X4 ? 1 : w;
				int sh = shape == SHAPE_8X4 || shape == SHAPE_4X4 ? 1 : h;
				for (int sy = y; sy < y + h; sy += sh) {
					for (int sx = x; sx < x + w; sx += sw) {
						Vector mv = predict_vector(list, ref, sx, sy, sw, sh);
						Vector difference = read_vector();
						mv.x += difference.x;
						mv.y += difference.y;
						fill_motion(list, sx, sy, sw, sh, mv);
					}
				}
			}
		}
	}
	if (inter_pos != inter_data.size()) {
		Logger::warning("UVD: %i values for a macroblock, %i used", (int)inter_data.size(), (int)inter_pos);
	}
}
