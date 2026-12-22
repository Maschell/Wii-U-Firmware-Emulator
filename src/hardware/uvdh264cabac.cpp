
#include "hardware/uvdh264.h"
#include "hardware/uvdh264tables.h"

#include <algorithm>

#include <cstdlib>


// Syntax elements with arithmetic coding (ITU-T H.264, 9.3.2 and 9.3.3).
// The firmware requests them one by one.

uint32_t UVDH264Decoder::cabac_skip() {
	Macroblock *a = neighbor(-1, 0);
	Macroblock *b = neighbor(0, -1);
	int context = (a && !a->skip) + (b && !b->skip);
	return cabac.decode((slice_type() == SLICE_B ? 24 : 11) + context);
}

int UVDH264Decoder::cabac_intra_type(int context, bool intra_slice) {
	if (intra_slice) {
		Macroblock *a = neighbor(-1, 0);
		Macroblock *b = neighbor(0, -1);
		int inc = (a && a->type != MB_INTRA4 && a->type != MB_INTRA8);
		inc += (b && b->type != MB_INTRA4 && b->type != MB_INTRA8);
		if (!cabac.decode(context + inc)) return 0;
		context += 2;
	}
	else if (!cabac.decode(context)) return 0;

	if (cabac.terminate()) return 25;
	int step = intra_slice ? 1 : 0;
	int type = 1 + 12 * cabac.decode(context + 1);
	if (cabac.decode(context + 2)) type += 4 + 4 * cabac.decode(context + 2 + step);
	type += 2 * cabac.decode(context + 3 + step);
	type += cabac.decode(context + 3 + 2 * step);
	return type;
}

// The numbers are those of ue(v) coded types: in P and B slices the intra
// types follow after the inter types
uint32_t UVDH264Decoder::cabac_mb_type() {
	if (slice_type() == SLICE_I) return cabac_intra_type(3, true);
	if (slice_type() == SLICE_P) {
		if (cabac.decode(14)) return 5 + cabac_intra_type(17, false);
		if (cabac.decode(15)) return 2 - cabac.decode(17);
		return 3 * cabac.decode(16);
	}

	Macroblock *a = neighbor(-1, 0);
	Macroblock *b = neighbor(0, -1);
	int context = 27 + (a && a->type != MB_DIRECT) + (b && b->type != MB_DIRECT);
	if (!cabac.decode(context)) return 0;
	if (!cabac.decode(27 + 3)) return 1 + cabac.decode(27 + 5);
	int bits = cabac.decode(27 + 4) << 3;
	bits |= cabac.decode(27 + 5) << 2;
	bits |= cabac.decode(27 + 5) << 1;
	bits |= cabac.decode(27 + 5);
	if (bits < 8) return bits + 3;
	if (bits == 13) return 23 + cabac_intra_type(32, false);
	if (bits == 14) return 11;
	if (bits == 15) return 22;
	bits = (bits << 1) | cabac.decode(27 + 5);
	return bits - 4;
}

uint32_t UVDH264Decoder::cabac_sub_type() {
	if (slice_type() == SLICE_P) {
		if (cabac.decode(21)) return 0;
		if (!cabac.decode(22)) return 1;
		return cabac.decode(23) ? 2 : 3;
	}
	if (!cabac.decode(36)) return 0;
	if (!cabac.decode(37)) return 1 + cabac.decode(39);
	int type = 3;
	if (cabac.decode(38)) {
		if (cabac.decode(39)) return 11 + cabac.decode(39);
		type += 4;
	}
	type += 2 * cabac.decode(39);
	type += cabac.decode(39);
	return type;
}

int UVDH264Decoder::cabac_qp_delta() {
	int context = last_qp_delta != 0;
	int value = 0;
	while (value < 255 && cabac.decode(60 + context)) {
		context = value == 0 ? 2 : 3;
		value++;
	}
	last_qp_delta = value & 1 ? (value + 1) / 2 : -(value / 2);
	return last_qp_delta;
}

uint32_t UVDH264Decoder::cabac_chroma_mode() {
	Macroblock *others[2] = {neighbor(-1, 0), neighbor(0, -1)};
	int context = 0;
	for (Macroblock *other : others) {
		if (other && other->intra() && other->type != MB_PCM && other->chroma_mode) context++;
	}
	int mode = 0;
	if (cabac.decode(64 + context)) {
		mode = 1;
		while (mode < 3 && cabac.decode(67)) mode++;
	}
	mb->chroma_mode = mode;
	return mode;
}

uint32_t UVDH264Decoder::cabac_transform8() {
	Macroblock *a = neighbor(-1, 0);
	Macroblock *b = neighbor(0, -1);
	return cabac.decode(399 + (a && a->transform8) + (b && b->transform8));
}

uint32_t UVDH264Decoder::cabac_cbp() {
	Macroblock *a = neighbor(-1, 0);
	Macroblock *b = neighbor(0, -1);
	int cbp_a = a ? a->cbp : 0x0F;
	int cbp_b = b ? b->cbp : 0x0F;
	int cbp = 0;
	for (int i = 0; i < 4; i++) {
		int left = i & 1 ? (cbp >> (i - 1)) & 1 : (cbp_a >> (i + 1)) & 1;
		int top = i & 2 ? (cbp >> (i - 2)) & 1 : (cbp_b >> (i + 2)) & 1;
		cbp |= cabac.decode(73 + !left + 2 * !top) << i;
	}
	if (reg(ENTROPY_CHROMA_FORMAT)) {
		int chroma_a = cbp_a >> 4;
		int chroma_b = cbp_b >> 4;
		if (cabac.decode(77 + (chroma_a != 0) + 2 * (chroma_b != 0))) {
			cbp |= 0x10 << cabac.decode(77 + 4 + (chroma_a == 2) + 2 * (chroma_b == 2));
		}
	}
	return cbp;
}

uint32_t UVDH264Decoder::cabac_ref(int list, int block8) {
	int x = (block8 & 1) * 2;
	int y = (block8 >> 1) * 2;
	int index;
	Macroblock *a = block_at(x - 1, y, &index);
	bool left = a && a->ref_positive[list][(index >> 3) * 2 + ((index >> 1) & 1)];
	Macroblock *b = block_at(x, y - 1, &index);
	bool top = b && b->ref_positive[list][(index >> 3) * 2 + ((index >> 1) & 1)];

	int context = left + 2 * top;
	int value = 0;
	while (value < 32 && cabac.decode(54 + context)) {
		context = value == 0 ? 4 : 5;
		value++;
	}

	bool *positive = mb->ref_positive[list];
	positive[block8] = value > 0;
	if (mb->type == MB_16X16) positive[1] = positive[2] = positive[3] = value > 0;
	else if (mb->type == MB_16X8) positive[block8 | 1] = value > 0;
	else if (mb->type == MB_8X16) positive[block8 | 2] = value > 0;
	return value;
}

int UVDH264Decoder::cabac_mvd_component(int context, int sum) {
	int inc = sum < 3 ? 0 : sum > 32 ? 2 : 1;
	if (!cabac.decode(context + inc)) return 0;
	int value = 1;
	inc = 3;
	while (value < 9 && cabac.decode(context + inc)) {
		if (inc < 6) inc++;
		value++;
	}
	if (value == 9) {
		int k = 3;
		while (k < 24 && cabac.bypass()) value += 1 << k++;
		while (k--) value += cabac.bypass() << k;
	}
	return cabac.bypass() ? -value : value;
}

// The answer has the horizontal part in bits 0-14, the vertical in 15-28
uint32_t UVDH264Decoder::cabac_mvd(int list, int block8, int sub) {
	int x = (block8 & 1) * 2 + (sub & 1);
	int y = (block8 >> 1) * 2 + (sub >> 1);
	int index_a, index_b;
	Macroblock *a = block_at(x - 1, y, &index_a);
	Macroblock *b = block_at(x, y - 1, &index_b);

	int mvd[2];
	for (int i = 0; i < 2; i++) {
		int sum = (a ? a->mvd[list][index_a][i] : 0) + (b ? b->mvd[list][index_b][i] : 0);
		mvd[i] = cabac_mvd_component(i == 0 ? 40 : 47, sum);
	}

	int w = 1;
	int h = 1;
	if (mb->type == MB_16X16) w = h = 4;
	else if (mb->type == MB_16X8) { w = 4; h = 2; }
	else if (mb->type == MB_8X16) { w = 2; h = 4; }
	else {
		int shape = sub_shape[block8];
		if (shape == SHAPE_8X8 || shape == SHAPE_8X4) w = 2;
		if (shape == SHAPE_8X8 || shape == SHAPE_4X8) h = 2;
	}
	for (int j = y; j < std::min(y + h, 4); j++) {
		for (int i = x; i < std::min(x + w, 4); i++) {
			mb->mvd[list][j * 4 + i][0] = std::min(std::abs(mvd[0]), 255);
			mb->mvd[list][j * 4 + i][1] = std::min(std::abs(mvd[1]), 255);
		}
	}
	return (mvd[0] & 0x7FFF) | (mvd[1] & 0x3FFF) << 15;
}

// Categories as in read_block, 5 is a luma block with 8x8 transform. Its
// coded_block_flag is not in the stream (only in 4:4:4).
int UVDH264Decoder::cabac_block(int category, int coded_context, int max_coeffs, int32_t *levels) {
	static const int CODED[5] = {85, 89, 93, 97, 101};
	static const int SIGNIFICANT[6] = {105, 120, 134, 149, 152, 402};
	static const int LAST[6] = {166, 181, 195, 210, 213, 417};
	static const int ABSOLUTE[6] = {227, 237, 247, 257, 266, 426};

	if (category != 5 && !cabac.decode(CODED[category] + coded_context)) return 0;

	int positions[64];
	int count = 0;
	int i = 0;
	for (; i < max_coeffs - 1; i++) {
		int significant = category == 5 ? SIGNIFICANT_CONTEXT_8X8[i] : i;
		int last = category == 5 ? LAST_CONTEXT_8X8[i] : i;
		if (!cabac.decode(SIGNIFICANT[category] + significant)) continue;
		positions[count++] = i;
		if (cabac.decode(LAST[category] + last)) break;
	}
	if (i == max_coeffs - 1) positions[count++] = i;

	int ones = 0;
	int greater = 0;
	for (int n = count - 1; n >= 0; n--) {
		int context = ABSOLUTE[category] + (greater ? 0 : std::min(4, 1 + ones));
		int value = 1;
		if (cabac.decode(context)) {
			context = ABSOLUTE[category] + 5 + std::min(4 - (category == 3), greater);
			value = 2;
			while (value < 15 && cabac.decode(context)) value++;
			if (value == 15) {
				int k = 0;
				while (k < 24 && cabac.bypass()) value += 1 << k++;
				while (k--) value += cabac.bypass() << k;
			}
			greater++;
		}
		else ones++;
		levels[positions[n]] = cabac.bypass() ? -value : value;
	}
	return count;
}
