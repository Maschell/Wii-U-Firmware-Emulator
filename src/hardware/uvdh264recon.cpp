
#include "hardware/uvdh264.h"

#include "physicalmemory.h"

#include "common/logger.h"

#include <algorithm>

#include <cstdlib>
#include <cstring>


// Prediction, transform, deblocking filter and output of the pictures
// (ITU-T H.264, chapters 8.3 to 8.7)

static const uint8_t ZIGZAG4[16] = {0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15};
static const uint8_t ZIGZAG8[64] = {
	0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
	12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
};

// normAdjust (8-315 and 8-318)
static const uint8_t NORM4[6][3] = {
	{10, 16, 13}, {11, 18, 14}, {13, 20, 16}, {14, 23, 18}, {16, 25, 20}, {18, 29, 23}
};
static const uint8_t NORM8[6][6] = {
	{20, 18, 32, 19, 25, 24}, {22, 19, 35, 21, 28, 26}, {26, 23, 42, 24, 33, 31},
	{28, 25, 45, 26, 35, 33}, {32, 28, 51, 30, 40, 38}, {36, 32, 58, 34, 46, 43}
};

// Tables 8-16 and 8-17
static const uint8_t ALPHA[52] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 4, 5, 6, 7, 8, 9, 10, 12, 13,
	15, 17, 20, 22, 25, 28, 32, 36, 40, 45, 50, 56, 63, 71, 80, 90, 101, 113, 127, 144, 162, 182, 203, 226, 255, 255
};
static const uint8_t BETA[52] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4,
	6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14, 14, 15, 15, 16, 16, 17, 17, 18, 18
};
static const uint8_t CLIP_LIMIT[52][3] = {
	{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0},
	{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0},
	{0, 0, 0}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}, {0, 1, 1}, {0, 1, 1}, {1, 1, 1},
	{1, 1, 1}, {1, 1, 1}, {1, 1, 1}, {1, 1, 2}, {1, 1, 2}, {1, 1, 2}, {1, 1, 2}, {1, 2, 3},
	{1, 2, 3}, {2, 2, 3}, {2, 2, 4}, {2, 3, 4}, {2, 3, 4}, {3, 3, 5}, {3, 4, 6}, {3, 4, 6},
	{4, 5, 7}, {4, 5, 8}, {4, 6, 9}, {5, 7, 10}, {6, 8, 11}, {6, 8, 13}, {7, 10, 14}, {8, 11, 16},
	{9, 12, 18}, {10, 13, 20}, {11, 15, 23}, {13, 17, 25}
};


static inline int clip(int value, int low, int high) {
	return value < low ? low : value > high ? high : value;
}

static inline uint8_t pixel(int value) {
	return clip(value, 0, 255);
}

// Fields of MB_QUANT
static int quant_qp(uint32_t quant, int plane) {
	static const int SHIFTS[3] = {4, 10, 16};
	return std::min((quant >> SHIFTS[plane]) & 0x3F, 51u);
}


// Planes of a surface in the decoded picture buffer: luma, then Cb and Cr
UVDH264Decoder::Plane UVDH264Decoder::surface_plane(uint32_t address, int plane) {
	uint8_t *base = (uint8_t *)physmem->hostPointer(address);
	int pitch = reg(OUTPUT_PITCH) & 0xFFFF;
	Plane result = {base, pitch, width * 16, height * 16};
	if (plane) {
		result.data += pitch * height * 16 + (plane - 1) * (pitch / 2) * height * 8;
		result.pitch /= 2;
		result.width /= 2;
		result.height /= 2;
	}
	return result;
}

void UVDH264Decoder::reconstruct(uint32_t position) {
	if (!mb) return;
	if ((position & 0xFFFF) != (uint32_t)(mb_x | mb_y << 8)) {
		Logger::warning("UVD: macroblock %i, %i expected, got 0x%X", mb_x, mb_y, position);
	}
	mb->quant = reg(MB_QUANT);

	if (mb->type == MB_PCM) {
		for (int y = 0; y < 16; y++) memcpy(current(0, mb_x * 16, mb_y * 16 + y), pcm + y * 16, 16);
		if (reg(ENTROPY_CHROMA_FORMAT)) {
			for (int plane = 1; plane <= 2; plane++) {
				for (int y = 0; y < 8; y++) {
					memcpy(current(plane, mb_x * 8, mb_y * 8 + y), pcm + 192 + plane * 64 + y * 8, 8);
				}
			}
		}
	}
	else if (mb->intra()) {
		mb->chroma_mode = (reg(INTRA_MB) >> 20) & 3;
		if (mb->type == MB_INTRA16) intra16_luma();
		else if (mb->type == MB_INTRA8) {
			for (int i = 0; i < 4; i++) intra8_block(i);
		}
		else {
			for (int i = 0; i < 16; i++) {
				intra4_block((i & 1) + ((i >> 2) & 1) * 2, ((i >> 1) & 1) + (i >> 3) * 2);
			}
		}
		if (reg(ENTROPY_CHROMA_FORMAT)) {
			intra_chroma();
			add_chroma();
		}
	}
	else {
		read_motion();
		inter_prediction();
		add_luma();
		if (reg(ENTROPY_CHROMA_FORMAT)) add_chroma();
	}

	store_motion();
}

void UVDH264Decoder::finish_picture() {
	if (!picture_started) return;
	deblock_picture();
	write_target();
}


// Inter prediction (8.4.2)

void UVDH264Decoder::fetch_block(int list, int ref, Vector mv, int x, int y, int w, int h, Samples *out) {
	uint32_t address = surfaces[list_entry(list, ref) & 0x1F];

	// Luma: 6 tap filter for half samples, averages for quarter samples
	Plane plane = surface_plane(address, 0);
	int fx = mv.x & 3;
	int fy = mv.y & 3;
	int px = mb_x * 16 + x + (mv.x >> 2);
	int py = mb_y * 16 + y + (mv.y >> 2);
	uint8_t source[21 * 21];
	for (int j = 0; j < h + 5; j++) {
		const uint8_t *line = plane.data + clip(py + j - 2, 0, plane.height - 1) * plane.pitch;
		if (px >= 2 && px + w + 3 <= plane.width) memcpy(source + j * 21, line + px - 2, w + 5);
		else for (int i = 0; i < w + 5; i++) source[j * 21 + i] = line[clip(px + i - 2, 0, plane.width - 1)];
	}
	const uint8_t *s = source + 2 * 21 + 2;
	#define TAP6(p, d) ((p)[-2 * (d)] - 5 * (p)[-(d)] + 20 * (p)[0] + 20 * (p)[d] - 5 * (p)[2 * (d)] + (p)[3 * (d)])

	uint8_t half_h[17 * 17], half_v[17 * 17], center[17 * 17];
	if ((fx && fy != 2) || (fy == 2 && fx == 0)) {
		// rows 0 to h: the row below is needed for fy = 3
		for (int j = 0; j <= h; j++) {
			if (j == h && fy != 3) break;
			for (int i = 0; i < w; i++) half_h[j * 17 + i] = pixel((TAP6(s + j * 21 + i, 1) + 16) >> 5);
		}
	}
	if (fy && fx != 2) {
		for (int j = 0; j < h; j++) {
			for (int i = 0; i <= w; i++) half_v[j * 17 + i] = pixel((TAP6(s + j * 21 + i, 21) + 16) >> 5);
		}
	}
	if ((fx == 2 && fy) || (fy == 2 && fx)) {
		int sums[21 * 17];
		for (int j = 0; j < h + 5; j++) {
			for (int i = 0; i < w; i++) sums[j * 17 + i] = TAP6(s + (j - 2) * 21 + i, 1);
		}
		for (int j = 0; j < h; j++) {
			for (int i = 0; i < w; i++) center[j * 17 + i] = pixel((TAP6(sums + (j + 2) * 17 + i, 17) + 512) >> 10);
		}
	}
	for (int j = 0; j < h; j++) {
		uint8_t *o = out->plane[0] + j * 16;
		for (int i = 0; i < w; i++) {
			int full = j * 21 + i;
			int n = j * 17 + i;
			int a, b;
			if (!fx && !fy) { o[i] = s[full]; continue; }
			else if (!fy) { a = half_h[n]; b = fx == 2 ? a : s[full + (fx == 3)]; }
			else if (!fx) { a = half_v[n]; b = fy == 2 ? a : s[full + (fy == 3 ? 21 : 0)]; }
			else if (fx == 2 && fy == 2) a = b = center[n];
			else if (fx == 2) { a = center[n]; b = half_h[n + (fy == 3 ? 17 : 0)]; }
			else if (fy == 2) { a = center[n]; b = half_v[n + (fx == 3)]; }
			else { a = half_h[n + (fy == 3 ? 17 : 0)]; b = half_v[n + (fx == 3)]; }
			o[i] = (a + b + 1) >> 1;
		}
	}
	#undef TAP6

	if (!reg(ENTROPY_CHROMA_FORMAT)) return;
	fx = mv.x & 7;
	fy = mv.y & 7;
	px = mb_x * 8 + x / 2 + (mv.x >> 3);
	py = mb_y * 8 + y / 2 + (mv.y >> 3);
	for (int p = 1; p <= 2; p++) {
		plane = surface_plane(address, p);
		for (int j = 0; j < h / 2; j++) {
			const uint8_t *line0 = plane.data + clip(py + j, 0, plane.height - 1) * plane.pitch;
			const uint8_t *line1 = plane.data + clip(py + j + 1, 0, plane.height - 1) * plane.pitch;
			for (int i = 0; i < w / 2; i++) {
				int x0 = clip(px + i, 0, plane.width - 1);
				int x1 = clip(px + i + 1, 0, plane.width - 1);
				out->plane[p][j * 16 + i] = (
					(8 - fx) * (8 - fy) * line0[x0] + fx * (8 - fy) * line0[x1] +
					(8 - fx) * fy * line1[x0] + fx * fy * line1[x1] + 32
				) >> 6;
			}
		}
	}
}

// 8.4.2.3.1, weighted_bipred_idc 2
void UVDH264Decoder::implicit_weights(int ref0, int ref1, int *w0, int *w1) {
	*w0 = *w1 = 32;
	int scale;
	if ((list_entry(1, ref1) & 0x80) || !distance_scale(ref0, ref1, &scale)) return;
	scale >>= 2;
	if (scale < -64 || scale > 128) return;
	*w0 = 64 - scale;
	*w1 = scale;
}

// Position in samples inside of the macroblock. The block has one vector.
void UVDH264Decoder::predict_block(int x, int y, int w, int h) {
	int block8 = (y >> 3) * 2 + (x >> 3);
	int block4 = (y >> 2) * 4 + (x >> 2);
	int refs[2] = {mb->ref[0][block8], mb->ref[1][block8]};
	bool both = refs[0] >= 0 && refs[1] >= 0;

	Samples samples[2];
	for (int list = 0; list < 2; list++) {
		if (refs[list] >= 0) fetch_block(list, refs[list], mb->mv[list][block4], x, y, w, h, &samples[list]);
	}

	// INTER_SLICE bit 1: weights of the slice header. Bits 7-8 of
	// INTER_WEIGHTS are weighted_bipred_idc [RE: 0x600063FC, 0x60007348]
	uint32_t inter_weights = reg(INTER_WEIGHTS);
	bool is_explicit = reg(INTER_SLICE) & 2;
	bool implicit = slice_type() == SLICE_B && ((inter_weights >> 7) & 3) == 2 && both;
	int implicit0 = 32;
	int implicit1 = 32;
	if (implicit) implicit_weights(refs[0], refs[1], &implicit0, &implicit1);

	int planes_used = reg(ENTROPY_CHROMA_FORMAT) ? 3 : 1;
	for (int plane = 0; plane < planes_used; plane++) {
		int shift = plane ? 1 : 0;
		uint8_t *out = current(plane, (mb_x * 16 + x) >> shift, (mb_y * 16 + y) >> shift);
		int pitch = planes[plane].pitch;
		int pw = w >> shift;
		int ph = h >> shift;

		int weight[2] = {implicit0, implicit1};
		int offset[2] = {0, 0};
		int log2_denom = 5;
		if (is_explicit) {
			log2_denom = (inter_weights >> (plane ? 4 : 1)) & 7;
			for (int list = 0; list < 2; list++) {
				if (refs[list] < 0) continue;
				int index = list * 0x40 + (refs[list] & 31) * 2;
				weight[list] = (int32_t)(weights[index] << (23 - plane * 9)) >> 23;
				offset[list] = (int32_t)(weights[index + 1] << (23 - plane * 9)) >> 23;
			}
		}

		for (int j = 0; j < ph; j++) {
			const uint8_t *s0 = samples[0].plane[plane] + j * 16;
			const uint8_t *s1 = samples[1].plane[plane] + j * 16;
			if (both) {
				if (!is_explicit && !implicit) {
					for (int i = 0; i < pw; i++) out[i] = (s0[i] + s1[i] + 1) >> 1;
				}
				else {
					int round = 1 << log2_denom;
					int bias = (offset[0] + offset[1] + 1) >> 1;
					for (int i = 0; i < pw; i++) {
						out[i] = pixel(((s0[i] * weight[0] + s1[i] * weight[1] + round) >> (log2_denom + 1)) + bias);
					}
				}
			}
			else {
				int list = refs[0] >= 0 ? 0 : 1;
				const uint8_t *s = list ? s1 : s0;
				if (!is_explicit) memcpy(out, s, pw);
				else {
					int round = log2_denom ? 1 << (log2_denom - 1) : 0;
					for (int i = 0; i < pw; i++) {
						out[i] = pixel(((s[i] * weight[list] + round) >> log2_denom) + offset[list]);
					}
				}
			}
			out += pitch;
		}
	}
}

void UVDH264Decoder::inter_prediction() {
	auto uniform = [this](int x, int y, int size) {
		int first = y * 4 + x;
		for (int list = 0; list < 2; list++) {
			for (int j = y; j < y + size; j++) {
				for (int i = x; i < x + size; i++) {
					if (!(mb->mv[list][j * 4 + i] == mb->mv[list][first])) return false;
				}
			}
		}
		return true;
	};
	auto same_refs = [this](int list) {
		const int8_t *ref = mb->ref[list];
		return ref[0] == ref[1] && ref[0] == ref[2] && ref[0] == ref[3];
	};

	if (same_refs(0) && same_refs(1) && uniform(0, 0, 4)) {
		predict_block(0, 0, 16, 16);
		return;
	}
	for (int block = 0; block < 4; block++) {
		int x = (block & 1) * 2;
		int y = (block >> 1) * 2;
		if (uniform(x, y, 2)) predict_block(x * 4, y * 4, 8, 8);
		else for (int i = 0; i < 4; i++) predict_block((x + (i & 1)) * 4, (y + (i >> 1)) * 4, 4, 4);
	}
}


// Intra prediction (8.3)

bool UVDH264Decoder::intra_available(int dx, int dy) {
	Macroblock *other = dx || dy ? neighbor(dx, dy) : mb;
	if (!other) return false;
	return other->intra() || !(reg(INTRA_PICTURE) & 1); // constrained_intra_pred
}

void UVDH264Decoder::intra4_block(int x, int y) {
	int pitch = planes[0].pitch;
	uint8_t *out = current(0, mb_x * 16 + x * 4, mb_y * 16 + y * 4);
	bool left = intra_available(x ? 0 : -1, 0);
	bool top = intra_available(0, y ? 0 : -1);
	bool right;
	if (y == 0) right = intra_available(x == 3 ? 1 : 0, -1);
	else right = x != 3 && !(x == 1 && (y & 1));

	// Samples from the lower left over the corner to the upper right,
	// e[4] is the corner
	int samples[13];
	int *e = samples;
	if (left) for (int i = 0; i < 4; i++) e[3 - i] = out[i * pitch - 1];
	bool corner = intra_available(x ? 0 : -1, y ? 0 : -1);
	if (corner) e[4] = out[-pitch - 1];
	if (top) {
		for (int i = 0; i < 4; i++) e[5 + i] = out[i - pitch];
		for (int i = 4; i < 8; i++) e[5 + i] = right ? out[i - pitch] : out[3 - pitch];
	}
	const int *t = e + 5;
	#define L(i) e[3 - (i)]
	#define AVG2(a, b) (((a) + (b) + 1) >> 1)
	#define AVG3(a, b, c) (((a) + 2 * (b) + (c) + 2) >> 2)

	int mode = mb->intra_modes[y * 4 + x];
	int dc = 128;
	if (mode == 2) {
		int sum = 0;
		if (top) sum += t[0] + t[1] + t[2] + t[3];
		if (left) sum += L(0) + L(1) + L(2) + L(3);
		if (top && left) dc = (sum + 4) >> 3;
		else if (top || left) dc = (sum + 2) >> 2;
	}
	else {
		bool needs_top = mode != 1 && mode != 8;
		bool needs_left = mode != 0 && mode != 3 && mode != 7;
		if ((needs_top && !top) || (needs_left && !left)) mode = 2; // broken stream
	}

	for (int j = 0; j < 4; j++) {
		for (int i = 0; i < 4; i++) {
			int value = dc;
			switch (mode) {
				case 0: value = t[i]; break;
				case 1: value = L(j); break;
				case 3: value = i + j == 6 ? AVG3(t[6], t[7], t[7]) : AVG3(t[i + j], t[i + j + 1], t[i + j + 2]); break;
				case 4: value = AVG3(e[3 + i - j], e[4 + i - j], e[5 + i - j]); break;
				case 5: {
					int z = 2 * i - j;
					if (z >= 0 && !(z & 1)) value = AVG2(e[4 + i - (j >> 1)], e[5 + i - (j >> 1)]);
					else if (z >= 0) value = AVG3(e[3 + i - (j >> 1)], e[4 + i - (j >> 1)], e[5 + i - (j >> 1)]);
					else if (z == -1) value = AVG3(e[3], e[4], e[5]);
					else value = AVG3(e[4 - j], e[5 - j], e[6 - j]);
					break;
				}
				case 6: {
					int z = 2 * j - i;
					if (z >= 0 && !(z & 1)) value = AVG2(e[4 - j + (i >> 1)], e[3 - j + (i >> 1)]);
					else if (z >= 0) value = AVG3(e[5 - j + (i >> 1)], e[4 - j + (i >> 1)], e[3 - j + (i >> 1)]);
					else if (z == -1) value = AVG3(e[3], e[4], e[5]);
					else value = AVG3(e[4 + i], e[3 + i], e[2 + i]);
					break;
				}
				case 7: {
					int k = i + (j >> 1);
					value = j & 1 ? AVG3(t[k], t[k + 1], t[k + 2]) : AVG2(t[k], t[k + 1]);
					break;
				}
				case 8: {
					int z = i + 2 * j;
					int k = j + (i >> 1);
					if (z > 5) value = L(3);
					else if (z == 5) value = AVG3(L(2), L(3), L(3));
					else if (z & 1) value = AVG3(L(k), L(k + 1), L(k + 2));
					else value = AVG2(L(k), L(k + 1));
					break;
				}
			}
			out[j * pitch + i] = value;
		}
	}
	#undef L

	int index = y * 4 + x;
	if (mb->coeffs[0][index]) transform4(luma[index], 0, quant_qp(mb->quant, 0), nullptr, out, pitch);
}

void UVDH264Decoder::intra8_block(int index) {
	int x = index & 1;
	int y = index >> 1;
	int pitch = planes[0].pitch;
	uint8_t *out = current(0, mb_x * 16 + x * 8, mb_y * 16 + y * 8);
	bool left = intra_available(x ? 0 : -1, 0);
	bool top = intra_available(0, y ? 0 : -1);
	bool corner = intra_available(x ? 0 : -1, y ? 0 : -1);
	bool right = index == 0 ? intra_available(0, -1) : index == 1 ? intra_available(1, -1) : index == 2;

	// Neighbor samples and the filtered ones (8.3.2.2.1): lower left to
	// upper right, e[8] is the corner
	int raw[25] = {};
	int filtered[25] = {};
	int *e = filtered;
	if (left) for (int i = 0; i < 8; i++) raw[7 - i] = out[i * pitch - 1];
	if (corner) raw[8] = out[-pitch - 1];
	if (top) {
		for (int i = 0; i < 8; i++) raw[9 + i] = out[i - pitch];
		for (int i = 8; i < 16; i++) raw[9 + i] = right ? out[i - pitch] : out[7 - pitch];
		for (int i = 1; i < 15; i++) e[9 + i] = AVG3(raw[8 + i], raw[9 + i], raw[10 + i]);
		e[9] = corner ? AVG3(raw[8], raw[9], raw[10]) : (3 * raw[9] + raw[10] + 2) >> 2;
		e[24] = (raw[23] + 3 * raw[24] + 2) >> 2;
	}
	if (left) {
		for (int i = 1; i < 7; i++) e[7 - i] = AVG3(raw[8 - i], raw[7 - i], raw[6 - i]);
		e[7] = corner ? AVG3(raw[8], raw[7], raw[6]) : (3 * raw[7] + raw[6] + 2) >> 2;
		e[0] = (raw[1] + 3 * raw[0] + 2) >> 2;
	}
	if (corner) {
		if (left && top) e[8] = AVG3(raw[7], raw[8], raw[9]);
		else if (top) e[8] = (3 * raw[8] + raw[9] + 2) >> 2;
		else if (left) e[8] = (3 * raw[8] + raw[7] + 2) >> 2;
		else e[8] = raw[8];
	}
	const int *t = e + 9;
	#define L(i) e[7 - (i)]

	int mode = mb->intra_modes[y * 8 + x * 2];
	int dc = 128;
	if (mode == 2) {
		int sum = 0;
		for (int i = 0; i < 8; i++) sum += (top ? t[i] : 0) + (left ? L(i) : 0);
		if (top && left) dc = (sum + 8) >> 4;
		else if (top || left) dc = (sum + 4) >> 3;
	}

	for (int j = 0; j < 8; j++) {
		for (int i = 0; i < 8; i++) {
			int value = dc;
			switch (mode) {
				case 0: value = t[i]; break;
				case 1: value = L(j); break;
				case 3: value = i + j == 14 ? AVG3(t[14], t[15], t[15]) : AVG3(t[i + j], t[i + j + 1], t[i + j + 2]); break;
				case 4: value = AVG3(e[7 + i - j], e[8 + i - j], e[9 + i - j]); break;
				case 5: {
					int z = 2 * i - j;
					int k = i - (j >> 1);
					if (z >= 0 && !(z & 1)) value = AVG2(e[8 + k], e[9 + k]);
					else if (z >= 0) value = AVG3(e[7 + k], e[8 + k], e[9 + k]);
					else if (z == -1) value = AVG3(e[7], e[8], e[9]);
					// p[-1, y - 2x - 1] and the two above
					else value = AVG3(L(j - 2 * i - 1), e[9 - j + 2 * i], e[10 - j + 2 * i]);
					break;
				}
				case 6: {
					int z = 2 * j - i;
					int k = j - (i >> 1);
					if (z >= 0 && !(z & 1)) value = AVG2(e[8 - k], e[7 - k]);
					else if (z >= 0) value = AVG3(e[9 - k], e[8 - k], e[7 - k]);
					else if (z == -1) value = AVG3(e[7], e[8], e[9]);
					else value = AVG3(e[8 + i - 2 * j], e[7 + i - 2 * j], e[6 + i - 2 * j]);
					break;
				}
				case 7: {
					int k = i + (j >> 1);
					value = j & 1 ? AVG3(t[k], t[k + 1], t[k + 2]) : AVG2(t[k], t[k + 1]);
					break;
				}
				case 8: {
					int z = i + 2 * j;
					int k = j + (i >> 1);
					if (z > 13) value = L(7);
					else if (z == 13) value = AVG3(L(6), L(7), L(7));
					else if (z & 1) value = AVG3(L(k), L(k + 1), L(k + 2));
					else value = AVG2(L(k), L(k + 1));
					break;
				}
			}
			out[j * pitch + i] = value;
		}
	}
	#undef L

	if (mb->cbp & (1 << index)) transform8(luma8[index], 0, quant_qp(mb->quant, 0), out, pitch);
}

// Plane prediction of 16x16 luma and 8x8 chroma blocks
static void predict_plane(uint8_t *out, int pitch, int size) {
	int half = size / 2;
	int h = 0;
	int v = 0;
	for (int i = 1; i <= half; i++) {
		h += i * (out[half - 1 + i - pitch] - out[half - 1 - i - pitch]);
		v += i * (out[(half - 1 + i) * pitch - 1] - out[(half - 1 - i) * pitch - 1]);
	}
	int b = size == 16 ? (5 * h + 32) >> 6 : (34 * h + 32) >> 6;
	int c = size == 16 ? (5 * v + 32) >> 6 : (34 * v + 32) >> 6;
	int a = 16 * (out[(size - 1) * pitch - 1] + out[size - 1 - pitch]);
	for (int j = 0; j < size; j++) {
		for (int i = 0; i < size; i++) {
			out[j * pitch + i] = pixel((a + b * (i - half + 1) + c * (j - half + 1) + 16) >> 5);
		}
	}
}

void UVDH264Decoder::intra16_luma() {
	int pitch = planes[0].pitch;
	uint8_t *out = current(0, mb_x * 16, mb_y * 16);
	bool left = intra_available(-1, 0);
	bool top = intra_available(0, -1);

	if (intra16_mode == 3 && left && top) predict_plane(out, pitch, 16);
	else {
		int dc = 128;
		int sum = 0;
		for (int i = 0; i < 16; i++) sum += (top ? out[i - pitch] : 0) + (left ? out[i * pitch - 1] : 0);
		if (top && left) dc = (sum + 16) >> 5;
		else if (top || left) dc = (sum + 8) >> 4;
		for (int j = 0; j < 16; j++) {
			if (intra16_mode == 0 && top) memcpy(out + j * pitch, out - pitch, 16);
			else if (intra16_mode == 1 && left) memset(out + j * pitch, out[j * pitch - 1], 16);
			else memset(out + j * pitch, dc, 16);
		}
	}

	// DC coefficients (8.5.10)
	int qp = quant_qp(mb->quant, 0);
	int32_t c[16];
	int32_t dc[16];
	for (int i = 0; i < 16; i++) c[ZIGZAG4[i]] = luma_dc[i];
	for (int pass = 0; pass < 2; pass++) {
		int step = pass ? 4 : 1;
		int next = pass ? 1 : 4;
		for (int i = 0; i < 4; i++) {
			int32_t *p = c + i * next;
			int s0 = p[0] + p[step];
			int s1 = p[0] - p[step];
			int s2 = p[2 * step] + p[3 * step];
			int s3 = p[2 * step] - p[3 * step];
			p[0] = s0 + s2;
			p[step] = s0 - s2;
			p[2 * step] = s1 - s3;
			p[3 * step] = s1 + s3;
		}
	}
	int scale = scaling4[0][0] * NORM4[qp % 6][0];
	for (int i = 0; i < 16; i++) {
		if (qp >= 36) dc[i] = (c[i] * scale) << (qp / 6 - 6);
		else dc[i] = (c[i] * scale + (1 << (5 - qp / 6))) >> (6 - qp / 6);
		transform4(luma[i], 0, qp, &dc[i], out + (i >> 2) * 4 * pitch + (i & 3) * 4, pitch);
	}
}

void UVDH264Decoder::intra_chroma() {
	bool left = intra_available(-1, 0);
	bool top = intra_available(0, -1);
	int mode = mb->chroma_mode;
	for (int plane = 1; plane <= 2; plane++) {
		int pitch = planes[plane].pitch;
		uint8_t *out = current(plane, mb_x * 8, mb_y * 8);
		if (mode == 3 && left && top) predict_plane(out, pitch, 8);
		else if (mode == 1 && left) {
			for (int j = 0; j < 8; j++) memset(out + j * pitch, out[j * pitch - 1], 8);
		}
		else if (mode == 2 && top) {
			for (int j = 0; j < 8; j++) memcpy(out + j * pitch, out - pitch, 8);
		}
		else for (int block = 0; block < 4; block++) {
			int x = (block & 1) * 4;
			int y = (block >> 1) * 4;
			int sum_top = 0;
			int sum_left = 0;
			for (int i = 0; i < 4; i++) {
				if (top) sum_top += out[x + i - pitch];
				if (left) sum_left += out[(y + i) * pitch - 1];
			}
			// The blocks beside the diagonal prefer one side
			bool use_top = top && !(block == 2 && left);
			bool use_left = left && !(block == 1 && top);
			int dc = 128;
			if (use_top && use_left) dc = (sum_top + sum_left + 4) >> 3;
			else if (use_top) dc = (sum_top + 2) >> 2;
			else if (use_left) dc = (sum_left + 2) >> 2;
			for (int j = 0; j < 4; j++) memset(out + (y + j) * pitch + x, dc, 4);
		}
	}
}

#undef AVG2
#undef AVG3


// Transform (8.5)

void UVDH264Decoder::transform4(const int32_t *levels, int list, int qp, const int32_t *dc, uint8_t *out, int pitch) {
	int32_t d[16];
	bool any = false;
	for (int i = 0; i < 16; i++) {
		int position = ZIGZAG4[i];
		if (i == 0 && dc) {
			d[0] = *dc;
			any |= d[0] != 0;
			continue;
		}
		if (!levels[i]) {
			d[position] = 0;
			continue;
		}
		any = true;
		int row = position >> 2;
		int column = position & 3;
		int norm = NORM4[qp % 6][(row & 1) && (column & 1) ? 1 : (row & 1) || (column & 1) ? 2 : 0];
		int scale = scaling4[list][position] * norm;
		if (qp >= 24) d[position] = (levels[i] * scale) << (qp / 6 - 4);
		else d[position] = (levels[i] * scale + (1 << (3 - qp / 6))) >> (4 - qp / 6);
	}
	if (!any) return;

	for (int pass = 0; pass < 2; pass++) {
		int step = pass ? 4 : 1;
		int next = pass ? 1 : 4;
		for (int i = 0; i < 4; i++) {
			int32_t *p = d + i * next;
			int e0 = p[0] + p[2 * step];
			int e1 = p[0] - p[2 * step];
			int e2 = (p[step] >> 1) - p[3 * step];
			int e3 = p[step] + (p[3 * step] >> 1);
			p[0] = e0 + e3;
			p[step] = e1 + e2;
			p[2 * step] = e1 - e2;
			p[3 * step] = e0 - e3;
		}
	}
	for (int j = 0; j < 4; j++) {
		for (int i = 0; i < 4; i++) {
			out[j * pitch + i] = pixel(out[j * pitch + i] + ((d[j * 4 + i] + 32) >> 6));
		}
	}
}

void UVDH264Decoder::transform8(const int32_t *levels, int list, int qp, uint8_t *out, int pitch) {
	int32_t d[64];
	for (int i = 0; i < 64; i++) {
		int position = ZIGZAG8[i];
		if (!levels[i]) {
			d[position] = 0;
			continue;
		}
		int row = position >> 3;
		int column = position & 7;
		int kind;
		if ((row & 1) && (column & 1)) kind = 1;
		else if ((row & 1) || (column & 1)) kind = (row & 3) == 0 || (column & 3) == 0 ? 3 : 5;
		else kind = (row & 3) == 0 && (column & 3) == 0 ? 0 : (row & 3) && (column & 3) ? 2 : 4;
		int scale = scaling8[list][position] * NORM8[qp % 6][kind];
		if (qp >= 36) d[position] = (levels[i] * scale) << (qp / 6 - 6);
		else d[position] = (levels[i] * scale + (1 << (5 - qp / 6))) >> (6 - qp / 6);
	}

	for (int pass = 0; pass < 2; pass++) {
		int step = pass ? 8 : 1;
		int next = pass ? 1 : 8;
		for (int i = 0; i < 8; i++) {
			int32_t *p = d + i * next;
			int p1 = p[step], p2 = p[2 * step], p3 = p[3 * step], p5 = p[5 * step];
			int p6 = p[6 * step], p7 = p[7 * step];
			int a0 = p[0] + p[4 * step];
			int a2 = p[0] - p[4 * step];
			int a4 = (p2 >> 1) - p6;
			int a6 = p2 + (p6 >> 1);
			int a1 = -p3 + p5 - p7 - (p7 >> 1);
			int a3 = p1 + p7 - p3 - (p3 >> 1);
			int a5 = -p1 + p7 + p5 + (p5 >> 1);
			int a7 = p3 + p5 + p1 + (p1 >> 1);
			int b0 = a0 + a6;
			int b2 = a2 + a4;
			int b4 = a2 - a4;
			int b6 = a0 - a6;
			int b1 = a1 + (a7 >> 2);
			int b7 = a7 - (a1 >> 2);
			int b3 = a3 + (a5 >> 2);
			int b5 = (a3 >> 2) - a5;
			p[0] = b0 + b7;
			p[step] = b2 + b5;
			p[2 * step] = b4 + b3;
			p[3 * step] = b6 + b1;
			p[4 * step] = b6 - b1;
			p[5 * step] = b4 - b3;
			p[6 * step] = b2 - b5;
			p[7 * step] = b0 - b7;
		}
	}
	for (int j = 0; j < 8; j++) {
		for (int i = 0; i < 8; i++) {
			out[j * pitch + i] = pixel(out[j * pitch + i] + ((d[j * 8 + i] + 32) >> 6));
		}
	}
}

// Residual of inter macroblocks
void UVDH264Decoder::add_luma() {
	int qp = quant_qp(mb->quant, 0);
	int pitch = planes[0].pitch;
	uint8_t *out = current(0, mb_x * 16, mb_y * 16);
	if (mb->transform8) {
		for (int i = 0; i < 4; i++) {
			if (mb->cbp & (1 << i)) transform8(luma8[i], 1, qp, out + (i >> 1) * 8 * pitch + (i & 1) * 8, pitch);
		}
		return;
	}
	for (int i = 0; i < 16; i++) {
		if (mb->coeffs[0][i]) transform4(luma[i], 3, qp, nullptr, out + (i >> 2) * 4 * pitch + (i & 3) * 4, pitch);
	}
}

void UVDH264Decoder::add_chroma() {
	if (!(mb->cbp & 0x30)) return;
	for (int plane = 1; plane <= 2; plane++) {
		int qp = quant_qp(mb->quant, plane);
		int list = (mb->intra() ? 0 : 3) + plane;
		int pitch = planes[plane].pitch;
		uint8_t *out = current(plane, mb_x * 8, mb_y * 8);
		const int32_t *c = chroma_dc[plane - 1];
		int32_t f[4] = {
			c[0] + c[1] + c[2] + c[3], c[0] - c[1] + c[2] - c[3],
			c[0] + c[1] - c[2] - c[3], c[0] - c[1] - c[2] + c[3]
		};
		int scale = scaling4[list][0] * NORM4[qp % 6][0];
		for (int i = 0; i < 4; i++) {
			int32_t dc = ((f[i] * scale) << (qp / 6)) >> 5;
			transform4(chroma_ac[plane - 1][i], list, qp, &dc, out + (i >> 1) * 4 * pitch + (i & 1) * 4, pitch);
		}
	}
}


// Deblocking filter (8.7). The hardware filters while it decodes and keeps
// the lines it still needs for the prediction in a work buffer [RE: register
// 0xFF1C]. Here the filter runs over the finished picture.

int UVDH264Decoder::edge_strength(const Macroblock &p, int pi, const Macroblock &q, int qi, bool mb_edge) {
	if (p.intra() || q.intra()) return mb_edge ? 4 : 3;

	auto coded = [](const Macroblock &m, int i) {
		if (!m.transform8) return m.coeffs[0][i] != 0;
		int first = (i & 8) + (i & 2);
		return (m.coeffs[0][first] | m.coeffs[0][first + 1] | m.coeffs[0][first + 4] | m.coeffs[0][first + 5]) != 0;
	};
	if (coded(p, pi) || coded(q, qi)) return 2;

	int p8 = (pi >> 3) * 2 + ((pi >> 1) & 1);
	int q8 = (qi >> 3) * 2 + ((qi >> 1) & 1);
	int p0 = p.surface[0][p8], p1 = p.surface[1][p8];
	int q0 = q.surface[0][q8], q1 = q.surface[1][q8];
	if (!((p0 == q0 && p1 == q1) || (p0 == q1 && p1 == q0))) return 1;

	auto differs = [&](int list_p, int list_q) {
		if (p.surface[list_p][p8] < 0) return false;
		Vector a = p.mv[list_p][pi];
		Vector b = q.mv[list_q][qi];
		return std::abs(a.x - b.x) >= 4 || std::abs(a.y - b.y) >= 4;
	};
	bool straight = differs(0, 0) || differs(1, 1);
	bool crossed = differs(0, 1) || differs(1, 0);
	if (p0 == p1) return straight && crossed;
	return p0 == q0 ? straight : crossed;
}

// Filters one line of samples across an edge, step leads from p to q
static void filter_luma(uint8_t *q, int step, int strength, int alpha, int beta, int limit) {
	int p0 = q[-step], p1 = q[-2 * step], p2 = q[-3 * step];
	int q0 = q[0], q1 = q[step], q2 = q[2 * step];
	if (std::abs(p0 - q0) >= alpha || std::abs(p1 - p0) >= beta || std::abs(q1 - q0) >= beta) return;
	bool ap = std::abs(p2 - p0) < beta;
	bool aq = std::abs(q2 - q0) < beta;
	if (strength < 4) {
		int tc = limit + ap + aq;
		int delta = clip((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc);
		q[-step] = pixel(p0 + delta);
		q[0] = pixel(q0 - delta);
		if (ap) q[-2 * step] = p1 + clip((p2 + ((p0 + q0 + 1) >> 1) - 2 * p1) >> 1, -limit, limit);
		if (aq) q[step] = q1 + clip((q2 + ((p0 + q0 + 1) >> 1) - 2 * q1) >> 1, -limit, limit);
		return;
	}
	bool strong = std::abs(p0 - q0) < (alpha >> 2) + 2;
	if (ap && strong) {
		int p3 = q[-4 * step];
		q[-step] = (p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3;
		q[-2 * step] = (p2 + p1 + p0 + q0 + 2) >> 2;
		q[-3 * step] = (2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3;
	}
	else q[-step] = (2 * p1 + p0 + q1 + 2) >> 2;
	if (aq && strong) {
		int q3 = q[3 * step];
		q[0] = (p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3;
		q[step] = (p0 + q0 + q1 + q2 + 2) >> 2;
		q[2 * step] = (2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3;
	}
	else q[0] = (2 * q1 + q0 + p1 + 2) >> 2;
}

static void filter_chroma(uint8_t *q, int step, int strength, int alpha, int beta, int limit) {
	int p0 = q[-step], p1 = q[-2 * step];
	int q0 = q[0], q1 = q[step];
	if (std::abs(p0 - q0) >= alpha || std::abs(p1 - p0) >= beta || std::abs(q1 - q0) >= beta) return;
	if (strength < 4) {
		int delta = clip((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -limit - 1, limit + 1);
		q[-step] = pixel(p0 + delta);
		q[0] = pixel(q0 - delta);
	}
	else {
		q[-step] = (2 * p1 + p0 + q1 + 2) >> 2;
		q[0] = (2 * q1 + q0 + p1 + 2) >> 2;
	}
}

// Bits 22-25 and 26-29 of MB_QUANT are the offsets / 2, 30-31
// disable_deblocking_filter_idc [RE: 0x60009E58]
void UVDH264Decoder::deblock_macroblock(int index) {
	const Macroblock &q = mbs[index];
	int mode = q.quant >> 30;
	if (q.slice < 0 || mode == 1) return;
	int offset_a = ((int32_t)(q.quant << 6) >> 28) * 2;
	int offset_b = ((int32_t)(q.quant << 2) >> 28) * 2;
	int x = index % width;
	int y = index / width;
	int plane_count = reg(ENTROPY_CHROMA_FORMAT) ? 3 : 1;

	for (int direction = 0; direction < 2; direction++) {
		bool vertical = direction == 0; // the edge
		for (int edge = 0; edge < 4; edge++) {
			const Macroblock *p = &q;
			if (edge == 0) {
				if (vertical ? x == 0 : y == 0) continue;
				p = &mbs[index - (vertical ? 1 : width)];
				if (p->slice < 0 || (mode == 2 && p->slice != q.slice)) continue;
			}
			bool filter_luma_edge = !(q.transform8 && (edge & 1));

			int strengths[4];
			bool any = false;
			for (int i = 0; i < 4; i++) {
				int qi = vertical ? i * 4 + edge : edge * 4 + i;
				int pi = vertical ? i * 4 + ((edge - 1) & 3) : ((edge - 1) & 3) * 4 + i;
				strengths[i] = edge_strength(*p, pi, q, qi, edge == 0);
				any |= strengths[i] != 0;
			}
			if (!any) continue;

			for (int plane = 0; plane < plane_count; plane++) {
				if (plane == 0 ? !filter_luma_edge : (edge & 1) != 0) continue;
				int qp = (quant_qp(p->quant, plane) + quant_qp(q.quant, plane) + 1) >> 1;
				int index_a = clip(qp + offset_a, 0, 51);
				int alpha = ALPHA[index_a];
				int beta = BETA[clip(qp + offset_b, 0, 51)];
				if (!alpha || !beta) continue;

				int size = plane ? 8 : 16;
				int pitch = planes[plane].pitch;
				uint8_t *line = current(plane, x * size, y * size);
				line += edge * (size / 4) * (vertical ? 1 : pitch);
				int step = vertical ? 1 : pitch;
				int next = vertical ? pitch : 1;
				for (int i = 0; i < size; i++) {
					int strength = strengths[i * 4 / size];
					if (strength) {
						int limit = strength < 4 ? CLIP_LIMIT[index_a][strength - 1] : 0;
						if (plane) filter_chroma(line, step, strength, alpha, beta, limit);
						else filter_luma(line, step, strength, alpha, beta, limit);
					}
					line += next;
				}
			}
		}
	}
}

void UVDH264Decoder::deblock_picture() {
	for (int i = 0; i < width * height; i++) deblock_macroblock(i);
}


// The finished picture also goes to the decode target: luma, then Cb and Cr
// interleaved. Bits 2-3 of the format are the array mode [RE: uvd.rpl
// compose_decode_msg, 0 = linear, 2 = tiled]
void UVDH264Decoder::write_target() {
	uint32_t format = reg(TARGET_FORMAT);
	if (format & 0xC) {
		unsupported("tiled decode target", format);
		return;
	}
	uint32_t pitch = reg(TARGET_PITCH);
	uint32_t luma_address = reg(TARGET_LUMA);
	uint32_t chroma_address = reg(TARGET_CHROMA);
	int line_size = std::min((uint32_t)width * 16, pitch);
	for (int y = 0; y < height * 16; y++) {
		memcpy(physmem->hostPointer(luma_address + y * pitch), current(0, 0, y), line_size);
	}
	bool has_chroma = reg(ENTROPY_CHROMA_FORMAT) != 0;
	for (int y = 0; y < height * 8; y++) {
		uint8_t *out = (uint8_t *)physmem->hostPointer(chroma_address + y * pitch);
		if (!has_chroma) {
			memset(out, 128, line_size);
			continue;
		}
		const uint8_t *cb = current(1, 0, y);
		const uint8_t *cr = current(2, 0, y);
		for (int x = 0; x < line_size / 2; x++) {
			out[x * 2] = cb[x];
			out[x * 2 + 1] = cr[x];
		}
	}
}
