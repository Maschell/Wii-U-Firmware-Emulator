#include "hardware/gpustreamout.h"
#include "hardware/gpuprimitive.h"
#include "hardware/gpuregs.h"

#include "common/stringutils.h"

#include "physicalmemory.h"

#include <algorithm>
#include <map>


static const uint32_t MAX_GPRS = 128;


GPUStreamOut::GPUStreamOut(PhysicalMemory *physmem, const GPUTiling *tiling) :
	textures(physmem, tiling),
	shader(physmem, &textures),
	warnings("GPU stream out")
{
	this->physmem = physmem;
	gprs.resize(MAX_GPRS);
	reset();
}

void GPUStreamOut::reset() {
	for (int i = 0; i < 4; i++) {
		offset[i] = 0;
	}
	primitives_written = 0;
	storage_needed = 0;
	textures.reset();
	shader.reset();
	warnings.reset();
}

bool GPUStreamOut::enabled(const uint32_t *regs) {
	return regs[VGT_STRMOUT_EN / 4] & 1;
}

// The buffers: VGT_STRMOUT_BUFFER_EN (bit n = buffer n), and per buffer
// VGT_STRMOUT_BUFFER_SIZE (dwords), VGT_STRMOUT_VTX_STRIDE (dwords) and
// VGT_STRMOUT_BUFFER_BASE (address >> 8), as GX2SetStreamOutBuffer and the
// vertex shader registers of GX2SetVertexShader set them [RE gx2.rpl
// 0x020310c8].
//
// A primitive is written only when its vertices fit into every enabled
// buffer; then the write positions move on by the vertices times the stride.
// A primitive that does not fit is only counted in storage_needed, like the
// stream output overflow of Direct3D 10 [V]. The vertices of a primitive
// follow the order of the primitive assembly of the renderers (odd strip
// triangles: vertex 1, 0, 2) [V]. The GPU writes the dwords little endian,
// like every memory access without a swap mode [V].
void GPUStreamOut::draw(const uint32_t *regs, const GPUBackend::Draw &draw) {
	uint32_t buffer_en = regs[VGT_STRMOUT_BUFFER_EN / 4] & 0xF;
	uint32_t base[4], size[4], stride[4];
	for (int b = 0; b < 4; b++) {
		size[b] = regs[VGT_STRMOUT_BUFFER_SIZE_0 / 4 + b * 4] * 4;
		stride[b] = regs[VGT_STRMOUT_VTX_STRIDE_0 / 4 + b * 4] * 4;
		base[b] = regs[VGT_STRMOUT_BUFFER_BASE_0 / 4 + b * 4] << 8;
	}

	uint32_t prim = regs[VGT_PRIMITIVE_TYPE / 4] & 0x3F;
	uint32_t count = draw.count;
	std::vector<uint32_t> order; // draw vertex numbers, primitive after primitive
	uint32_t prim_size;
	if (prim == PRIM_POINTLIST) {
		prim_size = 1;
		for (uint32_t i = 0; i < count; i++) order.push_back(i);
	}
	else if (prim == PRIM_LINELIST || prim == PRIM_LINESTRIP || prim == PRIM_LINELOOP) {
		prim_size = 2;
		uint32_t step = prim == PRIM_LINELIST ? 2 : 1;
		for (uint32_t i = 0; i + 1 < count; i += step) {
			order.insert(order.end(), {i, i + 1});
		}
		if (prim == PRIM_LINELOOP && count > 2) order.insert(order.end(), {count - 1, 0});
	}
	else if (prim == PRIM_TRILIST) {
		prim_size = 3;
		for (uint32_t i = 0; i + 2 < count; i += 3) order.insert(order.end(), {i, i + 1, i + 2});
	}
	else if (prim == PRIM_TRISTRIP) {
		prim_size = 3;
		for (uint32_t i = 0; i + 2 < count; i++) {
			if (i & 1) order.insert(order.end(), {i + 1, i, i + 2});
			else order.insert(order.end(), {i, i + 1, i + 2});
		}
	}
	else if (prim == PRIM_TRIFAN) {
		prim_size = 3;
		for (uint32_t i = 1; i + 1 < count; i++) order.insert(order.end(), {0, i, i + 1});
	}
	else {
		warnings.warn(0x01000000 | prim, StringUtils::format("primitive type 0x%X not implemented", prim));
		return;
	}

	GPUShader::Context context;
	context.regs = regs;
	context.fetch_program = regs[SQ_PGM_START_FS / 4] << 8;
	uint32_t program = regs[SQ_PGM_START_VS / 4] << 8;

	for (uint32_t instance = 0; instance < std::max<uint32_t>(draw.instances, 1); instance++) {
		// Every vertex is shaded once per instance
		std::map<uint32_t, std::vector<GPUShader::StreamWrite>> cache;
		std::vector<const std::vector<GPUShader::StreamWrite> *> shaded(count);
		for (uint32_t i = 0; i < count; i++) {
			uint32_t index = GPUPrimitiveAssembler::fetch_index(physmem, draw, i);
			auto it = cache.find(index);
			if (it == cache.end()) {
				it = cache.emplace(index, std::vector<GPUShader::StreamWrite>()).first;
				GPUPrimitiveAssembler::vertex_inputs(regs, index, instance, gprs.data());
				GPUShader::Exports exports;
				exports.pos_mask = 0;
				exports.param_mask = 0;
				exports.pixel_mask = 0;
				exports.killed = false;
				exports.depth_written = false;
				exports.stream = &it->second;
				shader.run(context, GPUShader::TYPE_VERTEX, program, gprs.data(), &exports);
			}
			shaded[i] = &it->second;
		}

		for (size_t p = 0; p + prim_size <= order.size(); p += prim_size) {
			storage_needed++;
			bool fits = true;
			for (int b = 0; b < 4; b++) {
				if ((buffer_en & (1 << b)) && offset[b] + prim_size * stride[b] > size[b]) fits = false;
			}
			if (!fits) continue;

			for (uint32_t k = 0; k < prim_size; k++) {
				for (const GPUShader::StreamWrite &write : *shaded[order[p + k]]) {
					uint32_t b = write.buffer;
					if (!(buffer_en & (1 << b)) || write.dword * 4 >= stride[b]) continue;
					uint32_t addr = base[b] + offset[b] + k * stride[b] + write.dword * 4;
					uint32_t value = write.value;
					value = (value >> 24) | ((value >> 8) & 0xFF00) | ((value << 8) & 0xFF0000) | (value << 24);
					physmem->write<uint32_t>(addr, value);
				}
			}
			for (int b = 0; b < 4; b++) {
				if (buffer_en & (1 << b)) offset[b] += prim_size * stride[b];
			}
			primitives_written++;
		}
	}
}
