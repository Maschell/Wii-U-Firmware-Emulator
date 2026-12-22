
#pragma once

#include "hardware/uvdentropy.h"

#include <cstdint>
#include <deque>
#include <vector>


class PhysicalMemory;


// The H.264 blocks of the UVD: bitstream parser, inter and intra prediction,
// transform, deblocking filter and output. The firmware decodes the syntax
// with commands in a queue whose answers it reads back, computes reference
// indices, motion vector differences and quantizers, and writes them to the
// registers of the blocks for each macroblock.
//
// On the console these blocks work side by side. Here every command is
// executed at once, so all of them are always idle for the firmware.
//
// Only progressive pictures (no fields, no macroblock adaptive frame/field
// decoding) with 4:2:0 or no chroma are supported.
//
// Commands and registers [RE: uvdfirm.bin]. The layout of the surfaces and
// motion vectors in the decoded picture buffer is only seen by these blocks,
// it is our own [V].
class UVDH264Decoder {
public:
	UVDH264Decoder(PhysicalMemory *physmem);

	void reset();

	// Command queue and answers
	void push(uint32_t command);
	bool ready() { return !answers.empty(); }
	uint32_t pop();

	// Registers by offset, read returns false if it is only storage
	bool read(uint32_t offset, uint32_t *value);
	void write(uint32_t offset, uint32_t value);

private:
	enum Register {
		TARGET_FORMAT = 0xF5C0,
		BITSTREAM_BASE = 0xF728,
		BITSTREAM_SIZE = 0xF730,
		BITSTREAM_CNTL = 0xF738,
		TARGET_LUMA = 0xF73C,
		TARGET_PITCH = 0xF748,
		TARGET_CHROMA = 0xF76C,

		ERROR_STATUS = 0xF904,

		MB_CONTROL = 0xFB08,
		MB_STATUS = 0xFB0C,
		MB_FIRST = 0xFB20,
		MB_SLOTS = 0xFB34,
		MB_MOTION_BASE = 0xFB38,
		MB_COL_MOTION_BASE = 0xFB48,
		MB_PICTURE_SIZE = 0xFB4C,
		MB_MODE = 0xFB50,
		MB_QUANT = 0xFB54,
		MB_TYPE = 0xFB58,

		ENTROPY_STATUS = 0xFC0C,
		ENTROPY_FILL = 0xFC18,
		ENTROPY_CHROMA_FORMAT = 0xFC2C,
		ENTROPY_PICTURE = 0xFC30,
		ENTROPY_SLICE = 0xFC34,
		ENTROPY_BITS_PENDING = 0xFC38,
		ENTROPY_BITS_READ = 0xFC6C,

		INTRA_STATUS = 0xFD0C,
		INTRA_PICTURE = 0xFD1C,
		INTRA_MB = 0xFD24,
		INTRA_TABLE_SELECT = 0xFD28,
		INTRA_TABLE_INDEX = 0xFD2C,
		INTRA_TABLE_DATA = 0xFD30,

		INTER_STATUS = 0xFE0C,
		INTER_PICTURE = 0xFE20,
		INTER_SLICE = 0xFE24,
		INTER_WEIGHTS = 0xFE28,
		INTER_MB = 0xFE30,
		INTER_TABLE_SELECT = 0xFE34,
		INTER_TABLE_INDEX = 0xFE38,
		INTER_TABLE_DATA = 0xFE3C,
		INTER_POC_TOP = 0xFE40,
		INTER_POC_BOTTOM = 0xFE44,
		INTER_REF_LIST0 = 0xFE54,
		INTER_REF_LIST1 = 0xFE94,

		OUTPUT_STATUS = 0xFF0C,
		OUTPUT_SURFACE = 0xFF10,
		OUTPUT_PITCH = 0xFF18,
		OUTPUT_START = 0xFF30
	};

	enum Command {
		CMD_UE = 0,
		CMD_SE = 1,
		CMD_BITS = 2,
		CMD_PEEK = 3,
		CMD_NEXT_UNIT = 4,
		CMD_CAVLC_SLICE_END = 5,
		CMD_START_CABAC = 6,
		CMD_START_MB = 7,
		CMD_MB_TYPE = 8,
		CMD_INTRA_MODES = 10,
		CMD_RESIDUAL = 11,
		CMD_CABAC_SLICE_END = 0x10,
		CMD_CABAC_SUB_TYPE = 0x11,
		CMD_CABAC_QP_DELTA = 0x12,
		CMD_CABAC_SKIP = 0x13,
		CMD_CABAC_MB_TYPE = 0x15,
		CMD_CABAC_CHROMA_MODE = 0x16,
		CMD_CABAC_TRANSFORM_8X8 = 0x17,
		CMD_CABAC_CBP = 0x18,
		CMD_CABAC_REF0 = 0x19,
		CMD_CABAC_REF1 = 0x1A,
		CMD_CABAC_MVD0 = 0x1B,
		CMD_CABAC_MVD1 = 0x1C
	};

	enum SliceType { SLICE_P = 0, SLICE_B = 1, SLICE_I = 2 };

	// Shape of a macroblock in MB_TYPE, bits 21-24
	enum MBClass {
		MB_DIRECT = 0, MB_16X16 = 1, MB_16X8 = 2, MB_8X16 = 3, MB_8X8 = 8,
		MB_INTRA4 = 12, MB_INTRA16 = 13, MB_INTRA8 = 14, MB_PCM = 15
	};

	enum Prediction { PRED_L0 = 0, PRED_L1 = 1, PRED_BI = 2, PRED_DIRECT = 3 };
	enum Shape { SHAPE_8X8 = 0, SHAPE_8X4 = 1, SHAPE_4X8 = 2, SHAPE_4X4 = 3 };

	struct Vector {
		int16_t x, y;
		bool operator ==(const Vector &other) const { return x == other.x && y == other.y; }
	};

	// What later macroblocks and the deblocking filter need. 4x4 blocks are
	// in raster order, 8x8 blocks from left to right and top to bottom.
	struct Macroblock {
		int slice; // -1 if not decoded
		uint8_t type; // MBClass
		bool skip;
		bool transform8;
		uint8_t cbp; // bits 0-3 luma, 4-5 chroma
		uint8_t chroma_mode;
		uint8_t coded_dc; // bit per plane
		uint8_t coeffs[3][16]; // number of coefficients (chroma: 4 blocks)
		int8_t intra_modes[16];
		uint8_t mvd[2][16][2];
		bool ref_positive[2][4]; // reference index > 0 in the stream
		int8_t ref[2][4]; // -1 if not used
		int8_t surface[2][4]; // -1 if not used
		Vector mv[2][16];
		uint32_t quant; // MB_QUANT
		bool intra() const { return type >= MB_INTRA4; }
	};

	// Bits 6-7 of MB_CONTROL [RE: 0x60006A44, 0x60003226]: size of the motion
	// vectors of a macroblock in memory. Baseline profile has no B slices,
	// from level 3.1 on direct prediction uses only the vectors of the
	// corners (direct_8x8_inference_flag).
	enum MotionFormat {
		MOTION_BASELINE = 0, // 0x60 bytes
		MOTION_4X4 = 1, // 0xC0 bytes
		MOTION_8X8 = 2 // 0x80 bytes
	};

	// Motion vectors of a colocated macroblock for direct prediction
	struct StoredMotion {
		Vector mv[2][16];
		int8_t ref[2][4];
		int8_t surface[2][4];
	};

	struct Plane {
		uint8_t *data;
		int pitch, width, height;
	};

	struct Samples {
		uint8_t plane[3][256];
	};

	uint32_t &reg(uint32_t offset) { return regs[(offset - 0xF000) / 4]; }
	void answer(uint32_t value) { answers.push_back(value); }
	void unsupported(const char *text, uint32_t value);

	// Bitstream (uvdh264.cpp)
	void start_picture();
	void start_macroblock();
	void set_type(uint32_t command);
	void read_intra_modes(uint32_t command);
	void read_residual(uint32_t command);
	void read_pcm();
	void write_inter_table(uint32_t value);

	Macroblock *neighbor(int dx, int dy);
	Macroblock *block_at(int x, int y, int *index);
	int slice_type() { return reg(ENTROPY_SLICE) & 7; }

	uint32_t cabac_mb_type();
	int cabac_intra_type(int context, bool intra_slice);
	uint32_t cabac_sub_type();
	int cabac_qp_delta();
	uint32_t cabac_skip();
	uint32_t cabac_chroma_mode();
	uint32_t cabac_transform8();
	uint32_t cabac_cbp();
	uint32_t cabac_ref(int list, int block8);
	uint32_t cabac_mvd(int list, int block8, int sub);
	int cabac_mvd_component(int context, int sum);
	int cabac_block(int category, int coded_context, int max_coeffs, int32_t *levels);
	int coded_context(int category, int plane, int x, int y);
	int read_block(int category, int plane, int x, int y, int max_coeffs, int32_t *levels);

	// Motion vectors (uvdh264motion.cpp)
	void read_motion();
	Vector read_vector();
	void set_reference(int list, int block8, int ref);
	void fill_motion(int list, int x, int y, int w, int h, Vector mv);
	bool motion_neighbor(int list, int x, int y, int *ref, Vector *mv);
	Vector predict_vector(int list, int ref, int x, int y, int w, int h);
	Vector skip_vector();
	void spatial_direct(int blocks);
	void temporal_direct(int blocks);
	int motion_format() { return (reg(MB_CONTROL) >> 6) & 3; }
	uint8_t *motion_pointer(uint32_t base);
	StoredMotion load_motion();
	void store_motion();
	uint32_t list_entry(int list, int ref);
	int32_t reference_poc(int list, int ref);
	int32_t current_poc();
	bool distance_scale(int ref0, int ref1, int *scale);

	// Reconstruction (uvdh264recon.cpp)
	void reconstruct(uint32_t position);
	void finish_picture();

	Plane surface_plane(uint32_t address, int plane);
	void inter_prediction();
	void predict_block(int x, int y, int w, int h);
	void fetch_block(int list, int ref, Vector mv, int x, int y, int w, int h, Samples *out);
	void implicit_weights(int ref0, int ref1, int *w0, int *w1);

	bool intra_available(int dx, int dy);
	void intra4_block(int x, int y);
	void intra8_block(int index);
	void intra16_luma();
	void intra_chroma();
	void add_luma();
	void add_chroma();
	void transform4(const int32_t *levels, int list, int qp, const int32_t *dc, uint8_t *out, int pitch);
	void transform8(const int32_t *levels, int list, int qp, uint8_t *out, int pitch);

	void deblock_picture();
	void deblock_macroblock(int index);
	int edge_strength(const Macroblock &p, int pi, const Macroblock &q, int qi, bool mb_edge);
	void write_target();

	uint8_t *current(int plane, int x, int y) {
		return planes[plane].data + y * planes[plane].pitch + x;
	}

	PhysicalMemory *physmem;

	uint32_t regs[0x400]; // 0xF000 - 0xFFFF
	std::deque<uint32_t> answers;
	bool warned;

	UVDBitstream stream;
	UVDCabac cabac;

	uint32_t weights[0x80]; // INTER_TABLE_SELECT 0x41
	int32_t ref_poc[0x40]; // 0x43: top and bottom of 16 references per list
	uint32_t surfaces[0x40]; // 0x45: address by surface number
	uint8_t scaling4[6][16]; // in raster order
	uint8_t scaling8[2][64];

	// Picture
	bool picture_started;
	bool slice_started;
	int width, height; // macroblocks
	int slice_number;
	std::vector<Macroblock> mbs;
	Plane planes[3];

	// Current macroblock
	Macroblock *mb;
	int mb_index, mb_x, mb_y;
	uint8_t sub_shape[4];
	uint32_t intra16_mode;
	int last_qp_delta;
	std::vector<uint32_t> inter_data; // written to INTER_MB
	size_t inter_pos;
	uint32_t motion_done[2]; // 4x4 blocks whose vectors are known

	int32_t luma_dc[16]; // all coefficients are in scan order
	int32_t luma[16][16]; // by raster position of the 4x4 block
	int32_t luma8[4][64];
	int32_t chroma_dc[2][4];
	int32_t chroma_ac[2][4][16];
	uint8_t pcm[384];
};
