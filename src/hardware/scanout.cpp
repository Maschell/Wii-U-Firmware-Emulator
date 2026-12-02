#include "hardware/scanout.h"
#include "physicalmemory.h"

#include <cstdio>


namespace Scanout {

uint32_t arrayMode(uint32_t control) {
	return (control >> 20) & 0xF;
}

bool isLinear(uint32_t control) {
	return arrayMode(control) <= 1;
}

bool capture(PhysicalMemory *physmem, const Surface &surface, bool allow_tiled, std::vector<uint8_t> *rgb, std::string *stats, std::string *error) {
	if (!surface.address) {
		*error = "no surface address";
		return false;
	}
	if (!isLinear(surface.control) && !allow_tiled) {
		*error = "tiled, nicht unterstuetzt (array mode " + std::to_string(arrayMode(surface.control)) + ")";
		return false;
	}
	if ((surface.control & 3) != 2) {
		// Depth bits 0-1, 2 = 32 bpp (radeon [R], OSScreen sets 2 [RE])
		*error = "only 32 bpp is supported (D1GRPH_CONTROL depth " + std::to_string(surface.control & 3) + ")";
		return false;
	}
	if (!surface.width || !surface.height || !surface.pitch || surface.width > surface.pitch ||
		surface.width > 0x2000 || surface.height > 0x2000) {
		*error = "invalid size";
		return false;
	}

	uint32_t row_bytes = surface.pitch * 4;
	std::vector<uint8_t> row(row_bytes);
	rgb->resize((size_t)surface.width * surface.height * 3);
	uint8_t *out = rgb->data();
	uint8_t lo[4] = {255, 255, 255, 255}, hi[4] = {0, 0, 0, 0};
	for (uint32_t y = 0; y < surface.height; y++) {
		physmem->read(surface.address + y * row_bytes, row.data(), row_bytes);
		for (uint32_t x = 0; x < surface.width; x++) {
			for (int i = 0; i < 4; i++) {
				uint8_t b = row[x * 4 + i];
				if (b < lo[i]) lo[i] = b;
				if (b > hi[i]) hi[i] = b;
			}
			// Bytes in memory: R, G, B, X
			*out++ = row[x * 4];
			*out++ = row[x * 4 + 1];
			*out++ = row[x * 4 + 2];
		}
	}

	// Value range of each byte of the 32-bit pixels, to check the byte
	// order: the unused X byte should be constant.
	char buffer[128];
	snprintf(
		buffer, sizeof(buffer), "byte ranges [0] %02X-%02X [1] %02X-%02X [2] %02X-%02X [3] %02X-%02X",
		lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], lo[3], hi[3]
	);
	*stats = buffer;
	return true;
}


static uint32_t crc_table[256];

static void initCRC() {
	if (crc_table[1]) return;
	for (uint32_t n = 0; n < 256; n++) {
		uint32_t c = n;
		for (int k = 0; k < 8; k++) {
			c = (c & 1) ? 0xEDB88320 ^ (c >> 1) : c >> 1;
		}
		crc_table[n] = c;
	}
}

static uint32_t updateCRC(uint32_t crc, const uint8_t *data, size_t size) {
	for (size_t i = 0; i < size; i++) {
		crc = crc_table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
	}
	return crc;
}

static void put32(std::vector<uint8_t> *v, uint32_t value) {
	v->push_back(value >> 24);
	v->push_back(value >> 16);
	v->push_back(value >> 8);
	v->push_back(value);
}

static void writeChunk(FILE *f, const char *type, const std::vector<uint8_t> &data) {
	std::vector<uint8_t> header;
	put32(&header, data.size());
	header.insert(header.end(), type, type + 4);
	uint32_t crc = updateCRC(0xFFFFFFFF, header.data() + 4, 4);
	crc = updateCRC(crc, data.data(), data.size()) ^ 0xFFFFFFFF;
	std::vector<uint8_t> trailer;
	put32(&trailer, crc);
	fwrite(header.data(), 1, header.size(), f);
	fwrite(data.data(), 1, data.size(), f);
	fwrite(trailer.data(), 1, trailer.size(), f);
}

bool writePNG(const std::string &path, uint32_t width, uint32_t height, const std::vector<uint8_t> &rgb) {
	initCRC();

	// Raw image data: filter byte 0 + RGB per row
	size_t stride = (size_t)width * 3;
	std::vector<uint8_t> raw;
	raw.reserve((stride + 1) * height);
	for (uint32_t y = 0; y < height; y++) {
		raw.push_back(0);
		raw.insert(raw.end(), rgb.begin() + y * stride, rgb.begin() + (y + 1) * stride);
	}

	// zlib stream with stored (uncompressed) deflate blocks
	std::vector<uint8_t> z;
	z.reserve(raw.size() + raw.size() / 65535 * 5 + 16);
	z.push_back(0x78);
	z.push_back(0x01);
	size_t pos = 0;
	do {
		size_t len = raw.size() - pos;
		if (len > 65535) len = 65535;
		bool last = pos + len == raw.size();
		z.push_back(last ? 1 : 0);
		z.push_back(len & 0xFF);
		z.push_back(len >> 8);
		z.push_back(~len & 0xFF);
		z.push_back((~len >> 8) & 0xFF);
		z.insert(z.end(), raw.begin() + pos, raw.begin() + pos + len);
		pos += len;
	} while (pos < raw.size());

	uint32_t a = 1, b = 0;
	for (uint8_t c : raw) {
		a = (a + c) % 65521;
		b = (b + a) % 65521;
	}
	put32(&z, (b << 16) | a);

	FILE *f = fopen(path.c_str(), "wb");
	if (!f) return false;

	static const uint8_t signature[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
	fwrite(signature, 1, 8, f);

	std::vector<uint8_t> ihdr;
	put32(&ihdr, width);
	put32(&ihdr, height);
	ihdr.push_back(8); // bit depth
	ihdr.push_back(2); // color type RGB
	ihdr.push_back(0); // compression
	ihdr.push_back(0); // filter
	ihdr.push_back(0); // interlace
	writeChunk(f, "IHDR", ihdr);
	writeChunk(f, "IDAT", z);
	writeChunk(f, "IEND", std::vector<uint8_t>());

	bool ok = !ferror(f);
	fclose(f);
	return ok;
}

}
