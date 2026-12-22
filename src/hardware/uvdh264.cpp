
#include "hardware/uvdh264.h"

#include "physicalmemory.h"

#include "common/logger.h"

#include <algorithm>

#include <cstdlib>
#include <cstring>


// Position of the 4x4 blocks in the order of the stream
static const uint8_t BLOCK_X[16] = {0, 1, 0, 1, 2, 3, 2, 3, 0, 1, 0, 1, 2, 3, 2, 3};
static const uint8_t BLOCK_Y[16] = {0, 0, 1, 1, 0, 0, 1, 1, 2, 2, 3, 3, 2, 2, 3, 3};


UVDH264Decoder::UVDH264Decoder(PhysicalMemory *physmem) {
	this->physmem = physmem;
	reset();
}

void UVDH264Decoder::reset() {
	memset(regs, 0, sizeof(regs));
	answers.clear();
	stream.load({});
	memset(weights, 0, sizeof(weights));
	memset(ref_poc, 0, sizeof(ref_poc));
	memset(surfaces, 0, sizeof(surfaces));
	memset(scaling4, 16, sizeof(scaling4));
	memset(scaling8, 16, sizeof(scaling8));
	picture_started = false;
	slice_started = false;
	warned = false;
	width = height = 0;
	slice_number = 0;
	mbs.clear();
	mb = nullptr;
	mb_index = mb_x = mb_y = 0;
	inter_data.clear();
	last_qp_delta = 0;
}

void UVDH264Decoder::unsupported(const char *text, uint32_t value) {
	if (!warned) Logger::error("UVD: %s is not supported (0x%X)", text, value);
	warned = true;
}


// Registers

bool UVDH264Decoder::read(uint32_t offset, uint32_t *value) {
	switch (offset) {
		// The blocks are always done and never report errors
		case ERROR_STATUS:
		case MB_STATUS:
		case MB_SLOTS:
		case ENTROPY_STATUS:
		case INTRA_STATUS:
		case INTER_STATUS:
		case OUTPUT_STATUS:
			*value = 0;
			return true;
		// Bits 22-29: the firmware stops when there is no data left
		// [RE: 0x60003380]
		case ENTROPY_FILL:
			*value = std::min(stream.bytes_left(), 0xFFu) << 22;
			return true;
		// The firmware compares the bits that mb_qp_delta needed with the
		// bits that were left in the buffer before, to find the end of a
		// broken stream [RE: 0x600119CC]. Here the buffer never runs empty.
		case ENTROPY_BITS_PENDING:
			*value = 0x7F;
			return true;
		case ENTROPY_BITS_READ:
			*value = stream.position() & 0x7FFFFFF;
			return true;
	}
	return false;
}

void UVDH264Decoder::write(uint32_t offset, uint32_t value) {
	if (offset < 0xF000) return;
	reg(offset) = value;

	switch (offset) {
		case BITSTREAM_CNTL: {
			// [RE: 0x600012BC writes 0x4000003D after base and size]
			std::vector<uint8_t> data(reg(BITSTREAM_SIZE));
			physmem->read(reg(BITSTREAM_BASE) & ~3, data.data(), data.size());
			stream.load(std::move(data));
			answers.clear();
			break;
		}

		case OUTPUT_SURFACE: picture_started = false; break;
		case ENTROPY_SLICE: slice_started = true; break; // [RE: 0x60006428]

		case INTRA_TABLE_DATA: {
			uint32_t index = reg(INTRA_TABLE_INDEX)++;
			if (reg(INTRA_TABLE_SELECT) == 0x41 && index < 96) scaling4[index / 16][index % 16] = value;
			else if (reg(INTRA_TABLE_SELECT) == 0x43 && index < 128) scaling8[index / 64][index % 64] = value;
			else Logger::warning("Unknown UVD table write: %X[%X] = 0x%08X", reg(INTRA_TABLE_SELECT), index, value);
			break;
		}

		case INTER_MB: inter_data.push_back(value); break;
		case INTER_TABLE_DATA: write_inter_table(value); break;

		case OUTPUT_START:
			// Bits 0-15 position. The write at the end of the picture has
			// bits 18 and 21 set [RE: 0x60003634]
			if (value & 0x200000) finish_picture();
			else reconstruct(value);
			break;
	}
}

// The index increments with every write
void UVDH264Decoder::write_inter_table(uint32_t value) {
	uint32_t index = reg(INTER_TABLE_INDEX)++;
	switch (reg(INTER_TABLE_SELECT)) {
		case 0x41: if (index < 0x80) { weights[index] = value; return; } break;
		case 0x43: if (index < 0x40) { ref_poc[index] = value; return; } break;
		case 0x45: if (index < 0x40) { surfaces[index] = value; return; } break;
	}
	Logger::warning("Unknown UVD table write: %X[%X] = 0x%08X", reg(INTER_TABLE_SELECT), index, value);
}


// Command queue

uint32_t UVDH264Decoder::pop() {
	uint32_t value = answers.front();
	answers.pop_front();
	return value;
}

void UVDH264Decoder::push(uint32_t command) {
	uint32_t type = command & 0xFF;
	if (type >= CMD_MB_TYPE && !mb) {
		Logger::warning("UVD: macroblock command 0x%X without a macroblock", command);
		answer(0);
		return;
	}

	int bits = std::min((command >> 8) & 0x3F, 32u);
	int block8 = (command >> 28) & 3;
	int sub = command >> 30;

	switch (type) {
		case CMD_UE: answer(stream.read_ue()); break;
		case CMD_SE: answer(stream.read_se()); break;
		case CMD_BITS: answer(stream.read(bits)); break;
		case CMD_PEEK: answer(stream.peek(bits)); break;
		case CMD_NEXT_UNIT: answer(stream.next_unit()); break;
		case CMD_CAVLC_SLICE_END: answer(!stream.more_data()); break;
		case CMD_START_CABAC:
			// The slice registers with the quantizer follow later, the
			// contexts are set up with the first macroblock
			cabac.init_engine(&stream);
			answer(0);
			break;
		case CMD_START_MB: start_macroblock(); break;
		case CMD_MB_TYPE: set_type(command); break;
		case CMD_INTRA_MODES: read_intra_modes(command); break;
		case CMD_RESIDUAL: read_residual(command); break;
		case CMD_CABAC_SLICE_END: answer(cabac.terminate()); break;
		case CMD_CABAC_SUB_TYPE: answer(cabac_sub_type()); break;
		case CMD_CABAC_QP_DELTA: answer(cabac_qp_delta()); break;
		case CMD_CABAC_SKIP: answer(cabac_skip()); break;
		case CMD_CABAC_MB_TYPE: answer(cabac_mb_type()); break;
		case CMD_CABAC_CHROMA_MODE: answer(cabac_chroma_mode()); break;
		case CMD_CABAC_TRANSFORM_8X8: answer(cabac_transform8()); break;
		case CMD_CABAC_CBP: answer(cabac_cbp()); break;
		case CMD_CABAC_REF0: answer(cabac_ref(0, block8)); break;
		case CMD_CABAC_REF1: answer(cabac_ref(1, block8)); break;
		case CMD_CABAC_MVD0: answer(cabac_mvd(0, block8, sub)); break;
		case CMD_CABAC_MVD1: answer(cabac_mvd(1, block8, sub)); break;
		default:
			Logger::warning("Unknown UVD command: 0x%08X", command);
			answer(0);
	}
}


// Macroblock layer

void UVDH264Decoder::start_picture() {
	picture_started = true;
	slice_number = -1;
	width = std::max(reg(MB_PICTURE_SIZE) & 0xFF, 1u);
	height = std::max((reg(MB_PICTURE_SIZE) >> 8) & 0xFF, 1u);
	Macroblock empty = {};
	empty.slice = -1;
	mbs.assign(width * height, empty);

	uint32_t chroma = reg(ENTROPY_CHROMA_FORMAT);
	if (chroma > 1) unsupported("chroma format", chroma);
	if (reg(ENTROPY_SLICE) & 8) unsupported("MBAFF", reg(ENTROPY_SLICE));
	if (reg(INTER_SLICE) & 0x10000) unsupported("field decoding", reg(INTER_SLICE));
	for (int i = 0; i < 3; i++) planes[i] = surface_plane(reg(OUTPUT_SURFACE), i);
}

void UVDH264Decoder::start_macroblock() {
	if (!picture_started) start_picture();

	// Bit 15 of the command is only set at the start of the picture
	if (slice_started) {
		slice_started = false;
		slice_number++;
		mb_index = reg(MB_FIRST) >> 16;
		last_qp_delta = 0;
		if (reg(ENTROPY_PICTURE) & 1) {
			uint32_t slice = reg(ENTROPY_SLICE);
			int table = slice_type() == SLICE_I ? 3 : std::min((slice >> 4) & 3, 2u);
			cabac.init_contexts(table, (slice >> 8) & 0xFF);
		}
	}
	else mb_index++;

	if (mb_index >= width * height) {
		Logger::warning("UVD: macroblock %i is outside of the picture", mb_index);
		mb_index = 0;
	}
	mb_x = mb_index % width;
	mb_y = mb_index / width;
	mb = &mbs[mb_index];
	*mb = {};
	mb->slice = slice_number;
	memset(mb->intra_modes, 2, sizeof(mb->intra_modes));
	memset(mb->ref, -1, sizeof(mb->ref));
	memset(mb->surface, -1, sizeof(mb->surface));
	inter_data.clear();

	// Bit 0 field macroblock, bits 17 and up go to MB_QUANT for the
	// availability of the neighbors [V], which is known here
	answer((mb_x << 1) | (mb_y << 9));
}

// Neighbor macroblock in the same slice
UVDH264Decoder::Macroblock *UVDH264Decoder::neighbor(int dx, int dy) {
	int x = mb_x + dx;
	int y = mb_y + dy;
	if (x < 0 || x >= width || y < 0) return nullptr;
	Macroblock *other = &mbs[y * width + x];
	return other->slice == mb->slice ? other : nullptr;
}

// Macroblock and block with the 4x4 block at x, y (-1 to 3) of this one
UVDH264Decoder::Macroblock *UVDH264Decoder::block_at(int x, int y, int *index) {
	*index = (y & 3) * 4 + (x & 3);
	if (x >= 0 && y >= 0) return mb;
	return neighbor(x < 0 ? -1 : 0, y < 0 ? -1 : 0);
}

// Command 8: bits 8-13 mb_type of the stream, 14 field picture, 15 skipped,
// then 4 bits for each sub_mb_type (for intra macroblocks bit 16 is the
// transform size). The answer has the prediction of the four 8x8 blocks in
// bits 0-7 and their shape in bits 8-15.
void UVDH264Decoder::set_type(uint32_t command) {
	uint32_t type = (command >> 8) & 0x3F;
	mb->skip = (command >> 15) & 1;

	int prediction[4] = {};
	int shape[4] = {};
	int intra = -1;
	int slice = slice_type();
	if (slice == SLICE_I) intra = type;
	else if (slice == SLICE_P) {
		if (mb->skip) mb->type = MB_DIRECT;
		else if (type >= 5) intra = type - 5;
		else if (type >= 3) {
			mb->type = MB_8X8;
			for (int i = 0; i < 4; i++) shape[i] = (command >> (16 + i * 4)) & 3;
		}
		else mb->type = type == 0 ? MB_16X16 : type == 1 ? MB_16X8 : MB_8X16;
	}
	else if (type >= 23) intra = type - 23;
	else if (type == 0) {
		mb->type = MB_DIRECT;
		for (int i = 0; i < 4; i++) {
			prediction[i] = PRED_DIRECT;
			shape[i] = SHAPE_4X4;
		}
	}
	else if (type == 22) {
		static const uint8_t PREDICTIONS[13] = {3, 0, 1, 2, 0, 0, 1, 1, 2, 2, 0, 1, 2};
		static const uint8_t SHAPES[13] = {3, 0, 0, 0, 1, 2, 1, 2, 1, 2, 3, 3, 3};
		mb->type = MB_8X8;
		for (int i = 0; i < 4; i++) {
			int sub = std::min((command >> (16 + i * 4)) & 15, 12u);
			prediction[i] = PREDICTIONS[sub];
			shape[i] = SHAPES[sub];
		}
	}
	else if (type <= 3) {
		mb->type = MB_16X16;
		for (int i = 0; i < 4; i++) prediction[i] = type - 1;
	}
	else {
		static const uint8_t FIRST[9] = {0, 1, 0, 1, 0, 1, 2, 2, 2};
		static const uint8_t SECOND[9] = {0, 1, 1, 0, 2, 2, 0, 1, 2};
		int index = (type - 4) / 2;
		bool wide = !(type & 1);
		mb->type = wide ? MB_16X8 : MB_8X16;
		for (int i = 0; i < 4; i++) {
			prediction[i] = (wide ? i >> 1 : i & 1) ? SECOND[index] : FIRST[index];
		}
	}

	if (intra >= 0) {
		mb->transform8 = intra == 0 && ((command >> 16) & 1);
		if (intra == 0) mb->type = mb->transform8 ? MB_INTRA8 : MB_INTRA4;
		else mb->type = intra == 25 ? MB_PCM : MB_INTRA16;
	}

	uint32_t result = 0;
	for (int i = 0; i < 4; i++) {
		sub_shape[i] = shape[i];
		result |= prediction[i] << (i * 2) | shape[i] << (8 + i * 2);
	}
	answer(result);
}

// Command 10: bits 8-9 have the mode of 16x16 macroblocks, the modes of the
// smaller blocks are in the stream (8.3.1.1 and 8.3.2.1)
void UVDH264Decoder::read_intra_modes(uint32_t command) {
	intra16_mode = (command >> 8) & 3;
	answer(0);
	if (mb->type != MB_INTRA4 && mb->type != MB_INTRA8) return;

	bool constrained = reg(INTRA_PICTURE) & 1;
	bool use_cabac = reg(ENTROPY_PICTURE) & 1;
	int step = mb->type == MB_INTRA8 ? 4 : 1;
	for (int i = 0; i < 16; i += step) {
		int x = BLOCK_X[i];
		int y = BLOCK_Y[i];
		int mode = 8;
		for (int n = 0; n < 2; n++) {
			int index;
			Macroblock *other = block_at(n == 0 ? x - 1 : x, n == 0 ? y : y - 1, &index);
			if (!other || (!other->intra() && constrained)) {
				mode = 2;
				break;
			}
			bool has_mode = other->type == MB_INTRA4 || other->type == MB_INTRA8;
			mode = std::min(mode, has_mode ? (int)other->intra_modes[index] : 2);
		}

		bool predicted = use_cabac ? cabac.decode(68) : stream.read(1);
		if (!predicted) {
			int rest;
			if (use_cabac) {
				rest = cabac.decode(69);
				rest |= cabac.decode(69) << 1;
				rest |= cabac.decode(69) << 2;
			}
			else rest = stream.read(3);
			mode = rest < mode ? rest : rest + 1;
		}

		for (int j = 0; j < step; j++) {
			mb->intra_modes[(y + (j >> 1)) * 4 + x + (j & 1)] = mode;
		}
	}
}

void UVDH264Decoder::read_pcm() {
	stream.align();
	int count = reg(ENTROPY_CHROMA_FORMAT) ? 384 : 256;
	for (int i = 0; i < count; i++) pcm[i] = stream.read(8);
	if (reg(ENTROPY_PICTURE) & 1) cabac.init_engine(&stream);
	mb->cbp = 0x2F;
	mb->coded_dc = 7;
	memset(mb->coeffs, 16, sizeof(mb->coeffs));
}

// Context of coded_block_flag (9.3.3.1.1.9) or, without arithmetic coding,
// nC (9.2.1). Planes: 0 luma, 1 and 2 chroma
int UVDH264Decoder::coded_context(int category, int plane, int x, int y) {
	int value[2];
	bool available[2];
	for (int n = 0; n < 2; n++) {
		int bx = n == 0 ? x - 1 : x;
		int by = n == 0 ? y : y - 1;
		Macroblock *other;
		if (category == 0 || category == 3) {
			other = neighbor(n == 0 ? -1 : 0, n == 0 ? 0 : -1);
			value[n] = other ? (other->coded_dc >> plane) & 1 : 0;
		}
		else if (plane == 0) {
			int index;
			other = block_at(bx, by, &index);
			value[n] = other ? other->coeffs[0][index] : 0;
		}
		else {
			other = bx >= 0 && by >= 0 ? mb : neighbor(bx < 0 ? -1 : 0, by < 0 ? -1 : 0);
			value[n] = other ? other->coeffs[plane][(by & 1) * 2 + (bx & 1)] : 0;
		}
		available[n] = other != nullptr;
	}

	if (reg(ENTROPY_PICTURE) & 1) {
		for (int n = 0; n < 2; n++) {
			value[n] = available[n] ? value[n] != 0 : mb->intra();
		}
		return value[0] + 2 * value[1];
	}
	if (available[0] && available[1]) return (value[0] + value[1] + 1) >> 1;
	return value[0] + value[1];
}

// Reads a block with 4x4 transform. Categories as in table 9-42: 0 Intra16x16
// DC, 1 Intra16x16 AC, 2 luma, 3 chroma DC, 4 chroma AC
int UVDH264Decoder::read_block(int category, int plane, int x, int y, int max_coeffs, int32_t *levels) {
	if (reg(ENTROPY_PICTURE) & 1) {
		return cabac_block(category, coded_context(category, plane, x, y), max_coeffs, levels);
	}
	int nc = category == 3 ? -1 : coded_context(category == 0 ? 2 : category, plane, x, y);
	return uvd_read_cavlc_block(stream, nc, max_coeffs, levels);
}

// Command 11: bit 8 transform size, bits 9 and up the coded block pattern
void UVDH264Decoder::read_residual(uint32_t command) {
	// Read by the firmware at the end of the macroblock, it ignores the value
	answer(0);

	memset(luma_dc, 0, sizeof(luma_dc));
	memset(luma, 0, sizeof(luma));
	memset(luma8, 0, sizeof(luma8));
	memset(chroma_dc, 0, sizeof(chroma_dc));
	memset(chroma_ac, 0, sizeof(chroma_ac));

	if (mb->type == MB_PCM) {
		read_pcm();
		last_qp_delta = 0;
		return;
	}

	mb->transform8 = mb->type == MB_INTRA8 || ((command >> 8) & 1);
	mb->cbp = (command >> 9) & 0x3F;
	if (mb->cbp == 0 && mb->type != MB_INTRA16) {
		last_qp_delta = 0;
		return;
	}
	bool use_cabac = reg(ENTROPY_PICTURE) & 1;

	if (mb->type == MB_INTRA16) {
		if (read_block(0, 0, 0, 0, 16, luma_dc)) mb->coded_dc |= 1;
	}
	for (int i = 0; i < 16; i++) {
		int block8 = i >> 2;
		if (!(mb->cbp & (1 << block8))) continue;
		int x = BLOCK_X[i];
		int y = BLOCK_Y[i];
		uint8_t *coeffs = &mb->coeffs[0][y * 4 + x];
		if (!mb->transform8) {
			int32_t *levels = luma[y * 4 + x];
			if (mb->type == MB_INTRA16) *coeffs = read_block(1, 0, x, y, 15, levels + 1);
			else *coeffs = read_block(2, 0, x, y, 16, levels);
		}
		else if (use_cabac) {
			if (i & 3) continue;
			int count = cabac_block(5, 0, 64, luma8[block8]);
			coeffs[0] = coeffs[1] = coeffs[4] = coeffs[5] = count;
		}
		else {
			int32_t levels[16] = {};
			*coeffs = read_block(2, 0, x, y, 16, levels);
			for (int k = 0; k < 16; k++) luma8[block8][k * 4 + (i & 3)] = levels[k];
		}
	}

	if (!reg(ENTROPY_CHROMA_FORMAT)) return;
	if (mb->cbp & 0x30) {
		for (int plane = 1; plane <= 2; plane++) {
			if (read_block(3, plane, 0, 0, 4, chroma_dc[plane - 1])) mb->coded_dc |= 1 << plane;
		}
	}
	if (mb->cbp & 0x20) {
		for (int plane = 1; plane <= 2; plane++) {
			for (int i = 0; i < 4; i++) {
				mb->coeffs[plane][i] = read_block(4, plane, i & 1, i >> 1, 15, chroma_ac[plane - 1][i] + 1);
			}
		}
	}
}
