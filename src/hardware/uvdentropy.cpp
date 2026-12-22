
#include "hardware/uvdentropy.h"
#include "hardware/uvdh264tables.h"

#include <algorithm>

#include <cstring>


void UVDBitstream::load(std::vector<uint8_t> data) {
	this->data = std::move(data);
	unit.clear();
	next = 0;
	pos = 0;
}

bool UVDBitstream::next_unit() {
	uint32_t size = data.size();
	uint32_t start = next;
	while (start + 3 <= size && !(data[start] == 0 && data[start + 1] == 0 && data[start + 2] == 1)) start++;

	unit.clear();
	pos = 0;
	if (start + 3 > size) {
		next = size;
		return false;
	}

	uint32_t i = start + 3;
	int zeros = 0;
	while (i < size) {
		// The unit ends at the next start code or at trailing zeros
		if (i + 3 <= size && data[i] == 0 && data[i + 1] == 0 && data[i + 2] <= 1) break;
		if (zeros >= 2 && data[i] == 3) {
			zeros = 0;
			i++;
			continue;
		}
		zeros = data[i] == 0 ? zeros + 1 : 0;
		unit.push_back(data[i++]);
	}
	next = i;
	return true;
}

uint32_t UVDBitstream::peek(int bits) {
	uint64_t value = 0;
	uint32_t byte = pos >> 3;
	for (uint32_t i = 0; i < 5; i++) {
		value = (value << 8) | (byte + i < unit.size() ? unit[byte + i] : 0);
	}
	return bits ? (value >> (40 - (pos & 7) - bits)) & (0xFFFFFFFFull >> (32 - bits)) : 0;
}

uint32_t UVDBitstream::read(int bits) {
	uint32_t value = peek(bits);
	pos += bits;
	return value;
}

uint32_t UVDBitstream::read_ue() {
	int zeros = 0;
	while (zeros < 32 && pos < size() && !read(1)) zeros++;
	if (zeros == 0) return 0;
	return (uint32_t)((1ull << zeros) - 1 + read(zeros));
}

int32_t UVDBitstream::read_se() {
	uint32_t value = read_ue();
	return value & 1 ? (int32_t)((value + 1) >> 1) : -(int32_t)(value >> 1);
}

bool UVDBitstream::more_data() {
	uint32_t last = unit.size();
	while (last > 0 && unit[last - 1] == 0) last--;
	if (last == 0) return false;
	int stop = __builtin_ctz(unit[last - 1]);
	return pos < last * 8 - 1 - stop;
}


void UVDCabac::init_contexts(int table, int qp) {
	qp = std::min(std::max(qp, 0), 51);
	for (int i = 0; i < 1024; i++) {
		int value = ((CABAC_CONTEXTS[table][i][0] * qp) >> 4) + CABAC_CONTEXTS[table][i][1];
		value = std::min(std::max(value, 1), 126);
		mps[i] = value >= 64;
		state[i] = value >= 64 ? value - 64 : 63 - value;
	}
}

void UVDCabac::init_engine(UVDBitstream *stream) {
	this->stream = stream;
	stream->align();
	range = 510;
	offset = stream->read(9);
}

int UVDCabac::decode(int context) {
	int current = state[context];
	uint32_t lps = RANGE_LPS[current][(range >> 6) & 3];
	int bin = mps[context];
	range -= lps;
	if (offset >= range) {
		offset -= range;
		range = lps;
		bin ^= 1;
		if (current == 0) mps[context] ^= 1;
		state[context] = NEXT_STATE_LPS[current];
	}
	else if (current < 62) state[context]++;

	if (range < 256) {
		int shift = __builtin_clz(range) - 23;
		range <<= shift;
		offset = (offset << shift) | stream->read(shift);
	}
	return bin;
}

int UVDCabac::bypass() {
	offset = (offset << 1) | stream->read(1);
	if (offset < range) return 0;
	offset -= range;
	return 1;
}

int UVDCabac::terminate() {
	range -= 2;
	// The bits read so far end with the stop bit or, before the samples of
	// an I_PCM macroblock, with the last bit before the alignment
	if (offset >= range) return 1;
	if (range < 256) {
		range <<= 1;
		offset = (offset << 1) | stream->read(1);
	}
	return 0;
}


static int read_code(UVDBitstream &stream, const uint8_t *lengths, const uint8_t *bits, int count) {
	uint32_t value = stream.peek(16);
	for (int i = 0; i < count; i++) {
		if (lengths[i] && (value >> (16 - lengths[i])) == bits[i]) {
			stream.skip(lengths[i]);
			return i;
		}
	}
	return -1;
}

int uvd_read_cavlc_block(UVDBitstream &stream, int nc, int max_coeffs, int32_t *levels) {
	int token;
	if (nc < 0) token = read_code(stream, CHROMA_DC_TOKEN_LENGTH[0], CHROMA_DC_TOKEN_BITS[0], 20);
	else {
		int table = nc < 2 ? 0 : nc < 4 ? 1 : nc < 8 ? 2 : 3;
		token = read_code(stream, COEFF_TOKEN_LENGTH[table][0], COEFF_TOKEN_BITS[table][0], 68);
	}
	if (token < 0) return 0; // broken stream
	int total = token >> 2;
	int ones = token & 3;
	if (total == 0 || total > max_coeffs) return 0;

	int32_t values[16];
	int suffix_length = total > 10 && ones < 3 ? 1 : 0;
	for (int i = 0; i < total; i++) {
		if (i < ones) {
			values[i] = stream.read(1) ? -1 : 1;
			continue;
		}
		int prefix = 0;
		while (prefix < 32 && !stream.read(1)) prefix++;
		int code = std::min(15, prefix) << suffix_length;
		int suffix_size = suffix_length;
		if (prefix == 14 && suffix_length == 0) suffix_size = 4;
		else if (prefix >= 15) suffix_size = prefix - 3;
		if (suffix_size) code += stream.read(suffix_size);
		if (prefix >= 15 && suffix_length == 0) code += 15;
		if (prefix >= 16) code += (1 << (prefix - 3)) - 4096;
		if (i == ones && ones < 3) code += 2;
		values[i] = code & 1 ? (-code - 1) >> 1 : (code + 2) >> 1;
		if (suffix_length == 0) suffix_length = 1;
		if (std::abs(values[i]) > (3 << (suffix_length - 1)) && suffix_length < 6) suffix_length++;
	}

	int zeros = 0;
	if (total < max_coeffs) {
		if (nc < 0) zeros = read_code(stream, CHROMA_DC_ZEROS_LENGTH[total - 1], CHROMA_DC_ZEROS_BITS[total - 1], 4);
		else zeros = read_code(stream, TOTAL_ZEROS_LENGTH[total - 1], TOTAL_ZEROS_BITS[total - 1], 16);
		zeros = std::max(zeros, 0);
	}

	int position = total + zeros - 1;
	for (int i = 0; i < total; i++) {
		if (position < 0 || position >= max_coeffs) break; // broken stream
		levels[position] = values[i];
		int run = 0;
		if (zeros > 0 && i < total - 1) {
			int table = std::min(zeros, 7) - 1;
			run = std::max(read_code(stream, RUN_BEFORE_LENGTH[table], RUN_BEFORE_BITS[table], 16), 0);
			zeros -= run;
		}
		position -= 1 + run;
	}
	return total;
}
