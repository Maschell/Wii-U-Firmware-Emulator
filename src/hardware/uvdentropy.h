
#pragma once

#include <cstdint>
#include <vector>


// Reads the bits of a NAL unit without the emulation prevention bytes
class UVDBitstream {
public:
	void load(std::vector<uint8_t> data);

	// Goes to the next start code, returns false if there is none
	bool next_unit();
	uint32_t bytes_left() { return data.size() - next; }

	uint32_t peek(int bits);
	uint32_t read(int bits);
	void skip(int bits) { pos += bits; }
	uint32_t read_ue();
	int32_t read_se();

	bool aligned() { return (pos & 7) == 0; }
	void align() { pos = (pos + 7) & ~7; }
	bool more_data(); // more_rbsp_data() of the standard
	uint32_t position() { return pos; }
	uint32_t size() { return unit.size() * 8; }

private:
	std::vector<uint8_t> data;
	std::vector<uint8_t> unit;
	uint32_t next; // where the search for a start code goes on
	uint32_t pos; // in bits
};


// Arithmetic decoder of H.264 (chapter 9.3)
class UVDCabac {
public:
	void init_contexts(int table, int qp);
	void init_engine(UVDBitstream *stream);

	int decode(int context);
	int bypass();
	int terminate();

private:
	UVDBitstream *stream;
	uint32_t range;
	uint32_t offset;
	uint8_t state[1024];
	uint8_t mps[1024];
};


// Coefficients of a block with variable length codes (chapter 9.2). The
// levels are stored at their position in the scan. Returns their number.
// nc is the context, -1 for chroma DC blocks.
int uvd_read_cavlc_block(UVDBitstream &stream, int nc, int max_coeffs, int32_t *levels);
