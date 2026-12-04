#include "debugger/scanout.h"

#include "common/logger.h"
#include "common/platform.h"
#include "common/png.h"
#include "common/stringutils.h"

#include "physicalmemory.h"


static const char *SCREEN_NAMES[] = {"tv", "drc"};
static const uint32_t DUMP_LIMIT = 200; // per screen and run
static const std::chrono::seconds DUMP_INTERVAL(1);


// Array mode of D1GRPH_CONTROL, bits 20-23 (radeon r600 ARRAY_MODE [R]):
// 0 = linear general, 1 = linear aligned, everything else is tiled.
static uint32_t array_mode(uint32_t control) {
	return (control >> 20) & 0xF;
}


ScanoutCapture::ScanoutCapture(PhysicalMemory *physmem, GPUController *gpu, const std::string &dir) {
	this->physmem = physmem;
	this->gpu = gpu;
	this->dir = dir;

	for (int i = 0; i < 2; i++) {
		lastHash[i] = 0;
		dumpCount[i] = 0;
	}
}

bool ScanoutCapture::capture(const DCController::Surface &surface, std::vector<uint8_t> *rgb, std::string *error) {
	if (!surface.address) {
		*error = "no surface address";
		return false;
	}
	if ((surface.control & 3) != 2) {
		// Depth bits 0-1, 2 = 32 bpp (radeon [R], OSScreen sets 2 [RE])
		*error = StringUtils::format("only 32 bpp is supported (D1GRPH_CONTROL depth %i)", surface.control & 3);
		return false;
	}
	if (!surface.width || !surface.height) {
		*error = "D1GRPH_X_END/Y_END are not set";
		return false;
	}
	if (!surface.pitch || surface.width > surface.pitch || surface.width > 0x2000 || surface.height > 0x2000) {
		*error = StringUtils::format("invalid size %ix%i, pitch %i", surface.width, surface.height, surface.pitch);
		return false;
	}

	rgb->resize((size_t)surface.width * surface.height * 3);
	uint8_t *out = rgb->data();

	uint32_t mode = array_mode(surface.control);
	if (mode <= GPUTiling::LINEAR_ALIGNED) {
		uint32_t rowBytes = surface.pitch * 4;
		std::vector<uint8_t> row(rowBytes);
		for (uint32_t y = 0; y < surface.height; y++) {
			physmem->read(surface.address + y * rowBytes, row.data(), rowBytes);
			for (uint32_t x = 0; x < surface.width; x++) {
				*out++ = row[x * 4];
				*out++ = row[x * 4 + 1];
				*out++ = row[x * 4 + 2];
			}
		}
		return true;
	}

	// Tiled: read every macro tile row that the picture touches at once,
	// then pick the pixels through the GPU's surface addressing.
	GPUTiling tiling = gpu->tiling_info();
	GPUTiling::Surface tiled;
	tiled.base = surface.address;
	tiled.pitch = surface.pitch;
	tiled.height = (surface.height + 63) & ~63;
	tiled.bpp = 32;
	tiled.tile_mode = mode;
	tiled.tile_type = GPUTiling::TILE_DISPLAYABLE;

	uint32_t start = surface.address & ~0x7FF;
	uint32_t size = tiled.pitch * tiled.height * 4;
	std::vector<uint8_t> image(size);
	physmem->read(start, image.data(), size);
	for (uint32_t y = 0; y < surface.height; y++) {
		for (uint32_t x = 0; x < surface.width; x++) {
			uint32_t offset = tiling.address(tiled, x, y) - start;
			if (offset + 4 > size) {
				*error = StringUtils::format("tiled address outside of the surface at %i, %i", x, y);
				return false;
			}
			*out++ = image[offset];
			*out++ = image[offset + 1];
			*out++ = image[offset + 2];
		}
	}
	return true;
}

bool ScanoutCapture::capture_screen(int screen, std::vector<uint8_t> *rgb, uint32_t *width, uint32_t *height, std::string *error) {
	DCController::Surface surface = gpu->scanout_surface(screen);
	if (!capture(surface, rgb, error)) return false;
	*width = surface.width;
	*height = surface.height;
	return true;
}

bool ScanoutCapture::screenshot(int screen, const std::string &path, std::string *message) {
	DCController::Surface surface = gpu->scanout_surface(screen);

	std::string info = StringUtils::format(
		"%s: %ix%i, pitch %i, address 0x%08X%s, control 0x%08X (array mode %i%s)",
		std::string(SCREEN_NAMES[screen]), surface.width, surface.height, surface.pitch, surface.address,
		std::string(surface.enabled ? "" : " (disabled)"), surface.control, array_mode(surface.control),
		std::string(array_mode(surface.control) > 1 ? ", tiled" : "")
	);

	std::vector<uint8_t> rgb;
	std::string error;
	if (!capture(surface, &rgb, &error)) {
		*message = info + ": " + error;
		return false;
	}
	if (!PNG::write(path, surface.width, surface.height, rgb)) {
		*message = info + ": failed to write " + path;
		return false;
	}
	*message = info + " -> " + path;
	return true;
}

void ScanoutCapture::poll() {
	for (int screen = 0; screen < 2; screen++) {
		if (dumpCount[screen] >= DUMP_LIMIT) continue;

		auto now = std::chrono::steady_clock::now();
		if (now - lastDump[screen] < DUMP_INTERVAL) continue;
		lastDump[screen] = now;

		dump(screen);
	}
}

void ScanoutCapture::dump(int screen) {
	DCController::Surface surface = gpu->scanout_surface(screen);
	if (!surface.address) return;

	std::vector<uint8_t> rgb;
	std::string error;
	if (!capture(surface, &rgb, &error)) {
		if (error != lastError[screen]) {
			Logger::warning("Scanout %s: %s", std::string(SCREEN_NAMES[screen]), error);
			lastError[screen] = error;
		}
		return;
	}
	lastError[screen].clear();

	// FNV-1a: only dump a picture that changed
	uint64_t hash = 0xCBF29CE484222325ull;
	for (uint8_t c : rgb) {
		hash = (hash ^ c) * 0x100000001B3ull;
	}
	if (hash == lastHash[screen]) return;
	lastHash[screen] = hash;

	platform_mkdir(dir.c_str());
	std::string path = StringUtils::format(
		"%s/%s_%03i.png", dir, std::string(SCREEN_NAMES[screen]), dumpCount[screen]
	);
	if (PNG::write(path, surface.width, surface.height, rgb)) {
		Logger::info(
			"Scanout %s: %ix%i, pitch %i, address 0x%08X, control 0x%08X -> %s",
			std::string(SCREEN_NAMES[screen]), surface.width, surface.height,
			surface.pitch, surface.address, surface.control, path
		);
		dumpCount[screen]++;
	}
}
