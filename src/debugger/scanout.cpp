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
	if (!surface.pitch || surface.x + surface.width > surface.pitch || surface.width > 0x2000 || surface.y + surface.height > 0x2000) {
		*error = StringUtils::format(
			"invalid size %ix%i at %i, %i, pitch %i", surface.width, surface.height, surface.x, surface.y, surface.pitch
		);
		return false;
	}

	rgb->resize((size_t)surface.width * surface.height * 3);
	uint8_t *out = rgb->data();

	uint32_t mode = array_mode(surface.control);
	if (mode <= GPUTiling::LINEAR_ALIGNED) {
		uint32_t rowBytes = surface.pitch * 4;
		std::vector<uint8_t> row(rowBytes);
		for (uint32_t y = 0; y < surface.height; y++) {
			physmem->read(surface.address + (surface.y + y) * rowBytes, row.data(), rowBytes);
			for (uint32_t x = surface.x; x < surface.x + surface.width; x++) {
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
	tiled.height = (surface.y + surface.height + 63) & ~63;
	tiled.bpp = 32;
	tiled.tile_mode = mode;
	tiled.tile_type = GPUTiling::TILE_DISPLAYABLE;

	uint32_t start = surface.address & ~0x7FF;
	uint32_t size = tiled.pitch * tiled.height * 4;
	std::vector<uint8_t> image(size);
	physmem->read(start, image.data(), size);
	for (uint32_t y = 0; y < surface.height; y++) {
		for (uint32_t x = 0; x < surface.width; x++) {
			uint32_t offset = tiling.address(tiled, surface.x + x, surface.y + y) - start;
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

// Graphics and overlay plane of one display. A plane counts if it is
// enabled (D1GRPH_ENABLE / D1OVL_ENABLE bit 0) and can be read. With both,
// the picture is the blend of D1OVL_ALPHA_CONTROL mode 2, the only one
// dc.rpl sets: dc_gfx_set_alpha gives the graphics alpha A and the overlay
// 255 - A, we take out = (graphics * A + overlay * (255 - A)) / 255 [V].
bool ScanoutCapture::capture_view(const DCController::View &view, std::vector<uint8_t> *rgb, uint32_t *width, uint32_t *height, std::string *error) {
	std::vector<uint8_t> graphics, overlay;
	std::string graphicsError = "disabled", overlayError = "disabled";
	bool hasGraphics = view.graphics.enabled && capture(view.graphics, &graphics, &graphicsError);
	bool hasOverlay = view.overlay.enabled && capture(view.overlay, &overlay, &overlayError);

	if (!hasGraphics && !hasOverlay) {
		*error = "graphics: " + graphicsError + ", overlay: " + overlayError;
		return false;
	}
	if (!hasOverlay) {
		*rgb = std::move(graphics);
		*width = view.graphics.width;
		*height = view.graphics.height;
		return true;
	}
	if (!hasGraphics) {
		*rgb = std::move(overlay);
		*width = view.overlay.width;
		*height = view.overlay.height;
		return true;
	}

	if (view.graphics.width != view.overlay.width || view.graphics.height != view.overlay.height) {
		*error = StringUtils::format(
			"graphics %ix%i and overlay %ix%i differ in size",
			view.graphics.width, view.graphics.height, view.overlay.width, view.overlay.height
		);
		return false;
	}
	if ((view.alpha_control & 3) != 2) {
		*error = StringUtils::format("unknown D1OVL_ALPHA_CONTROL 0x%08X", view.alpha_control);
		return false;
	}
	uint32_t ga = view.graphics_alpha & 0xFF;
	uint32_t oa = view.overlay_alpha & 0xFF;
	rgb->resize(graphics.size());
	for (size_t i = 0; i < graphics.size(); i++) {
		uint32_t value = (graphics[i] * ga + overlay[i] * oa) / 255;
		(*rgb)[i] = value > 255 ? 255 : value;
	}
	*width = view.graphics.width;
	*height = view.graphics.height;
	return true;
}

bool ScanoutCapture::capture_screen(int screen, std::vector<uint8_t> *rgb, uint32_t *width, uint32_t *height, std::string *error) {
	return capture_view(gpu->scanout_view(screen), rgb, width, height, error);
}

static std::string plane_info(const char *name, const DCController::Surface &surface) {
	return StringUtils::format(
		"%s %ix%i at %i, %i, pitch %i, address 0x%08X%s, control 0x%08X (array mode %i%s)",
		std::string(name), surface.width, surface.height, surface.x, surface.y, surface.pitch, surface.address,
		std::string(surface.enabled ? "" : " (disabled)"), surface.control, array_mode(surface.control),
		std::string(array_mode(surface.control) > 1 ? ", tiled" : "")
	);
}

bool ScanoutCapture::screenshot(int screen, const std::string &path, std::string *message) {
	DCController::View view = gpu->scanout_view(screen);

	std::string info = std::string(SCREEN_NAMES[screen]) + ": " + plane_info("graphics", view.graphics);
	if (view.overlay.enabled) {
		info += "; " + plane_info("overlay", view.overlay);
		info += StringUtils::format(
			"; alpha 0x%X / 0x%X, control 0x%X",
			view.graphics_alpha, view.overlay_alpha, view.alpha_control
		);
	}

	std::vector<uint8_t> rgb;
	uint32_t width, height;
	std::string error;
	if (!capture_view(view, &rgb, &width, &height, &error)) {
		*message = info + ": " + error;
		return false;
	}
	if (!PNG::write(path, width, height, rgb)) {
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
	DCController::View view = gpu->scanout_view(screen);
	if (!view.graphics.address && !view.overlay.address) return;

	std::vector<uint8_t> rgb;
	uint32_t width, height;
	std::string error;
	if (!capture_view(view, &rgb, &width, &height, &error)) {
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
	if (PNG::write(path, width, height, rgb)) {
		Logger::info(
			"Scanout %s: %s%s -> %s", std::string(SCREEN_NAMES[screen]),
			plane_info("graphics", view.graphics),
			view.overlay.enabled ? "; " + plane_info("overlay", view.overlay) : std::string(), path
		);
		dumpCount[screen]++;
	}
}
