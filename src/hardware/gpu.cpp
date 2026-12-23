
#include "hardware/gpu.h"
#include "hardware/gpuregs.h"
#include "hardware/clock.h"
#include "cpu/timesync.h"
#include "physicalmemory.h"

#include "common/exceptions.h"
#include "common/endian.h"
#include "common/logger.h"
#include "common/stringutils.h"

#include <cstring>


// Vertical blank of both displays at 60 Hz
static const uint64_t VSYNC_TICKS = EmulatedClock::FREQUENCY / 60;

// Retry interval of a stalled command stream, about 33 us [V]
static const uint64_t CP_POLL_TICKS = 64;


DCController::DCController(const char *name) {
	this->name = name;
}

void DCController::reset() {
	crtc_interrupt_control = 0;

	grph_enable = 0;
	grph_control = 0;
	grph_swap_cntl = 0;
	grph_primary_surface_addr = 0;
	grph_primary_surface_addr_high = 0;
	grph_secondary_surface_addr = 0;
	grph_secondary_surface_addr_high = 0;
	grph_dfq_status = 0;
	grph_pitch = 0;
	grph_x_end = 0;
	grph_y_end = 0;
	grph_update = 0;
	grph_alpha = 0;

	ovl_enable = 0;
	ovl_control1 = 0;
	ovl_control2 = 0;
	ovl_surface_addr = 0;
	ovl_surface_addr_high = 0;
	ovl_pitch = 0;
	ovl_offset_x = 0;
	ovl_offset_y = 0;
	ovl_start = 0;
	ovl_end = 0;
	ovl_update = 0;
	ovl_dfq_status = 0;
	ovl_alpha = 0;
	ovl_alpha_control = 0;

	viewport_start = 0;
	viewport_size = 0;

	lut_autofill = 0;
}

DCController::Surface DCController::surface() {
	Surface s;
	s.x = 0;
	s.y = 0;
	s.address = grph_primary_surface_addr & ~0xFF;
	s.enabled = grph_primary_surface_addr & 1;
	s.pitch = grph_pitch & 0x3FFF;
	s.control = grph_control;
	s.width = grph_x_end & 0x3FFF;
	s.height = grph_y_end & 0x3FFF;
	return s;
}

DCController::Surface DCController::overlay() {
	// dc_cfg_overlay writes START = 0 and END = width << 16 | height; we
	// take the size as END - START [V]
	Surface s;
	s.x = 0;
	s.y = 0;
	s.address = ovl_surface_addr & ~0xFF;
	s.enabled = ovl_enable & 1;
	s.pitch = ovl_pitch & 0x3FFF;
	s.control = ovl_control1;
	s.width = ((ovl_end >> 16) & 0x3FFF) - ((ovl_start >> 16) & 0x3FFF);
	s.height = (ovl_end & 0x3FFF) - (ovl_start & 0x3FFF);
	if (s.width > 0x3FFF) s.width = 0;
	if (s.height > 0x3FFF) s.height = 0;
	return s;
}

DCController::View DCController::view() {
	View v;
	v.graphics = surface();
	v.graphics.enabled = grph_enable & 1;
	v.overlay = overlay();
	v.graphics_alpha = grph_alpha;
	v.overlay_alpha = ovl_alpha;
	v.alpha_control = ovl_alpha_control;

	// The viewport selects the scanned part of both planes [V: the overlay
	// too, both are 1280x720 under a 640x360 TV viewport]
	if (viewport_size) {
		Surface *planes[] = {&v.graphics, &v.overlay};
		for (Surface *s : planes) {
			s->x = (viewport_start >> 16) & 0x3FFF;
			s->y = viewport_start & 0x3FFF;
			s->width = (viewport_size >> 16) & 0x3FFF;
			s->height = viewport_size & 0x3FFF;
		}
	}
	return v;
}

uint32_t DCController::read(uint32_t addr) {
	switch (addr) {
		case D1CRTC_FORCE_COUNT_NOW_CNTL: return 0x10000;
		case D1CRTC_STATUS: return 1; //D1CRTC_V_BLANK
		case D1CRTC_INTERRUPT_CONTROL: return crtc_interrupt_control;
		
		case D1GRPH_ENABLE: return grph_enable;
		case D1GRPH_CONTROL: return grph_control;
		case D1GRPH_SWAP_CNTL: return grph_swap_cntl;
		case D1GRPH_PRIMARY_SURFACE_ADDRESS: return grph_primary_surface_addr;
		case D1GRPH_PRIMARY_SURFACE_ADDRESS_HIGH: return grph_primary_surface_addr_high;
		case D1GRPH_SECONDARY_SURFACE_ADDRESS: return grph_secondary_surface_addr;
		case D1GRPH_SECONDARY_SURFACE_ADDRESS_HIGH: return grph_secondary_surface_addr_high;
		case D1GRPH_PITCH: return grph_pitch;
		case D1GRPH_X_END: return grph_x_end;
		case D1GRPH_Y_END: return grph_y_end;
		// The update is taken at once, never pending [V]
		case D1GRPH_UPDATE: return grph_update & ~1;
		case D1GRPH_DFQ_STATUS: return grph_dfq_status;

		case D1OVL_ENABLE: return ovl_enable;
		case D1OVL_CONTROL1: return ovl_control1;
		case D1OVL_CONTROL2: return ovl_control2;
		case D1OVL_SURFACE_ADDRESS: return ovl_surface_addr;
		case D1OVL_SURFACE_ADDRESS_HIGH: return ovl_surface_addr_high;
		case D1OVL_PITCH: return ovl_pitch;
		case D1OVL_SURFACE_OFFSET_X: return ovl_offset_x;
		case D1OVL_SURFACE_OFFSET_Y: return ovl_offset_y;
		case D1OVL_START: return ovl_start;
		case D1OVL_END: return ovl_end;
		case D1OVL_UPDATE: return ovl_update & ~1;
		case D1OVL_DFQ_STATUS: return ovl_dfq_status;

		case D1GRPH_ALPHA: return grph_alpha;
		case D1OVL_ALPHA: return ovl_alpha;
		case D1OVL_ALPHA_CONTROL: return ovl_alpha_control;

		case D1MODE_VIEWPORT_START: return viewport_start;
		case D1MODE_VIEWPORT_SIZE: return viewport_size;
		
		case DC_LUT_AUTOFILL: return lut_autofill;
	}
	
	Logger::warning("Unknown dc read (%s): 0x%X", name, addr);
	return 0;
}

void DCController::write(uint32_t addr, uint32_t value) {
	if (addr == D1CRTC_INTERRUPT_CONTROL) crtc_interrupt_control = value;
	
	else if (addr == D1GRPH_ENABLE) {
		if (value != grph_enable) Logger::debug("DC %s: D1GRPH_ENABLE = 0x%08X", name, value);
		grph_enable = value;
	}
	else if (addr == D1GRPH_CONTROL) {
		if (value != grph_control) {
			// Bit fields after radeon r600 [R]: depth 0-1, format 8-10, array mode 20-23
			Logger::debug(
				"DC %s: D1GRPH_CONTROL = 0x%08X (depth %i, format %i, array mode %i)",
				name, value, value & 3, (value >> 8) & 7, (value >> 20) & 0xF
			);
		}
		grph_control = value;
	}
	else if (addr == D1GRPH_SWAP_CNTL) {
		if (value != grph_swap_cntl) {
			Logger::debug("DC %s: D1GRPH_SWAP_CNTL = 0x%08X", name, value);
		}
		grph_swap_cntl = value;
	}
	else if (addr == D1GRPH_PRIMARY_SURFACE_ADDRESS) {
		if ((value ^ grph_primary_surface_addr) & 1) Logger::debug("DC %s: D1GRPH_PRIMARY_SURFACE_ADDRESS = 0x%08X", name, value);
		grph_primary_surface_addr = value;
	}
	else if (addr == D1GRPH_PRIMARY_SURFACE_ADDRESS_HIGH) {
		if (value != grph_primary_surface_addr_high) Logger::debug("DC %s: D1GRPH_PRIMARY_SURFACE_ADDRESS_HIGH = 0x%08X", name, value);
		grph_primary_surface_addr_high = value;
	}
	else if (addr == D1GRPH_SECONDARY_SURFACE_ADDRESS) grph_secondary_surface_addr = value;
	else if (addr == D1GRPH_SECONDARY_SURFACE_ADDRESS_HIGH) grph_secondary_surface_addr_high = value;
	else if (addr == D1GRPH_PITCH) {
		if (value != grph_pitch) Logger::debug("DC %s: D1GRPH_PITCH = 0x%08X", name, value);
		grph_pitch = value;
	}
	else if (addr == D1GRPH_X_END) {
		if (value != grph_x_end) Logger::debug("DC %s: D1GRPH_X_END = 0x%08X", name, value);
		grph_x_end = value;
	}
	else if (addr == D1GRPH_Y_END) {
		if (value != grph_y_end) Logger::debug("DC %s: D1GRPH_Y_END = 0x%08X", name, value);
		grph_y_end = value;
	}
	else if (addr == D1GRPH_UPDATE) grph_update = value;
	else if (addr == D1GRPH_DFQ_CONTROL) {
		if (value & 1) {
			grph_dfq_status |= 0x100;
		}
	}
	else if (addr == D1GRPH_DFQ_STATUS) {
		if (value & 0x200) {
			grph_dfq_status &= ~0x100;
		}
	}
	
	else if (addr == D1OVL_ENABLE) {
		if (value != ovl_enable) Logger::debug("DC %s: D1OVL_ENABLE = 0x%08X", name, value);
		ovl_enable = value;
	}
	else if (addr == D1OVL_CONTROL1) {
		if (value != ovl_control1) {
			Logger::debug(
				"DC %s: D1OVL_CONTROL1 = 0x%08X (depth %i, format %i, array mode %i)",
				name, value, value & 3, (value >> 8) & 7, (value >> 20) & 0xF
			);
		}
		ovl_control1 = value;
	}
	else if (addr == D1OVL_CONTROL2) ovl_control2 = value;
	else if (addr == D1OVL_SURFACE_ADDRESS) {
		if (value != ovl_surface_addr) Logger::debug("DC %s: D1OVL_SURFACE_ADDRESS = 0x%08X", name, value);
		ovl_surface_addr = value;
	}
	else if (addr == D1OVL_SURFACE_ADDRESS_HIGH) {
		if (value != ovl_surface_addr_high) Logger::debug("DC %s: D1OVL_SURFACE_ADDRESS_HIGH = 0x%08X", name, value);
		ovl_surface_addr_high = value;
	}
	else if (addr == D1OVL_PITCH) {
		if (value != ovl_pitch) Logger::debug("DC %s: D1OVL_PITCH = 0x%08X", name, value);
		ovl_pitch = value;
	}
	else if (addr == D1OVL_SURFACE_OFFSET_X) ovl_offset_x = value;
	else if (addr == D1OVL_SURFACE_OFFSET_Y) ovl_offset_y = value;
	else if (addr == D1OVL_START) {
		if (value != ovl_start) Logger::debug("DC %s: D1OVL_START = 0x%08X", name, value);
		ovl_start = value;
	}
	else if (addr == D1OVL_END) {
		if (value != ovl_end) Logger::debug("DC %s: D1OVL_END = 0x%08X", name, value);
		ovl_end = value;
	}
	else if (addr == D1OVL_UPDATE) ovl_update = value;
	else if (addr == D1OVL_DFQ_CONTROL) {
		if (value & 1) {
			ovl_dfq_status |= 0x100;
		}
	}
	else if (addr == D1OVL_DFQ_STATUS) {
		if (value & 0x200) {
			ovl_dfq_status &= ~0x100;
		}
	}

	else if (addr == D1GRPH_ALPHA) {
		if (value != grph_alpha) Logger::debug("DC %s: D1GRPH_ALPHA = 0x%08X", name, value);
		grph_alpha = value;
	}
	else if (addr == D1OVL_ALPHA) {
		if (value != ovl_alpha) Logger::debug("DC %s: D1OVL_ALPHA = 0x%08X", name, value);
		ovl_alpha = value;
	}
	else if (addr == D1OVL_ALPHA_CONTROL) {
		if (value != ovl_alpha_control) Logger::debug("DC %s: D1OVL_ALPHA_CONTROL = 0x%08X", name, value);
		ovl_alpha_control = value;
	}

	else if (addr == D1MODE_VIEWPORT_START) {
		if (value != viewport_start) Logger::debug("DC %s: D1MODE_VIEWPORT_START = 0x%08X", name, value);
		viewport_start = value;
	}
	else if (addr == D1MODE_VIEWPORT_SIZE) {
		if (value != viewport_size) Logger::debug("DC %s: D1MODE_VIEWPORT_SIZE = 0x%08X", name, value);
		viewport_size = value;
	}
	
	else if (addr == DC_LUT_PWL_DATA) {}
	else if (addr == DC_LUT_AUTOFILL) {
		if (value & 1) {
			lut_autofill = 2;
		}
	}
	
	else {
		Logger::warning("Unknown dc write (%s): 0x%X (0x%08X)", name, addr, value);
	}
}


// Sources for the packet layouts below:
//  - packets built by the retail gx2.rpl / tcl.rpl (Ghidra decompilation):
//    GX2SetGPUFence, GX2WaitForFreeScanBuffer,
//    GX2SetSemaphore, GX2SampleBottomGPUCycle, GX2QueryBegin (0x0202bc34),
//    GX2QueryGetOcclusionResult, TCL retire timestamp (tcl 0x0200f820),
//    COND_EXEC (gx2 0x02052fc4), INDIRECT_BUFFER (gx2 0x02053860),
//  - the public AMD R6xx/R7xx PM4 packet descriptions,
//  - [R] decaf (latte_pm4_commands.h, pm4_processor.cpp): register class
//    bases, CONTEXT_CONTROL bits, LOAD_* / shadow handling, COPY_DW,
//    STRMOUT_BUFFER_UPDATE and SET_ALL_CONTEXTS layouts.

static const uint32_t PM4_REG_FILE_SIZE = 0x40000; // bytes of register space
static const uint32_t PM4_CONFIG_START = 0x8000; // config registers, around them: MMIO of other blocks
static const uint32_t PM4_CONFIG_END = 0xAC00;
static const uint32_t PM4_SCRATCH_START = 0x8500; // scratch registers, written to memory too
static const uint32_t PM4_SCRATCH_END = 0x8520;
static const uint32_t PM4_CONTEXT_START = 0x28000; // below: config / MMIO
static const uint32_t PM4_MAX_IB_DEPTH = 8;

// Byte offset of register 0 of each class, in the order of RegClass
static const uint32_t PM4_CLASS_BASE[] = {
	0x08000, // config
	0x28000, // context
	0x30000, // ALU constants
	0x3E380, // bool constants
	0x3E200, // loop constants
	0x38000, // resources
	0x3C000, // samplers
	0x3CFF0  // control constants
};


static uint16_t pm4_swap16(uint16_t value) { return (value << 8) | (value >> 8); }
static uint32_t pm4_swap32(uint32_t value) {
	return ((uint32_t)pm4_swap16(value & 0xFFFF) << 16) | pm4_swap16(value >> 16);
}
static uint64_t pm4_swap64(uint64_t value) {
	return ((uint64_t)pm4_swap32(value & 0xFFFFFFFF) << 32) | pm4_swap32(value >> 32);
}

static bool pm4_compare(int function, uint32_t value, uint32_t reference) {
	switch (function) {
		case 0: return true;
		case 1: return value < reference;
		case 2: return value <= reference;
		case 3: return value == reference;
		case 4: return value != reference;
		case 5: return value >= reference;
		case 6: return value > reference;
	}
	return true;
}


void PM4Processor::Parser::reset() {
	state = STATE_NEXT;
	args.clear();
	argnum = 0;
	skip = 0;
}


PM4Processor::PM4Processor(PhysicalMemory *physmem, EmulatedClock *clock, const GPUTiling *tiling, const std::string &backend) :
	streamout(physmem, tiling),
	renderer(GPUBackend::create(backend, physmem, tiling))
{
	this->physmem = physmem;
	this->clock = clock;

	reset();
}

void PM4Processor::reset() {
	ring.reset();
	ibs.clear();

	regs.assign(PM4_REG_FILE_SIZE / 4, 0);
	load_control = 0;
	shadow_enable = 0;
	for (int i = 0; i < CLASS_COUNT; i++) {
		shadow_base[i] = 0;
	}
	streamout.reset();
	pred_op = 0;
	pred_flags = 0;
	pred_addr = 0;

	warned.clear();
	cur_opcode = 0;

	renderer->reset();
	retired = 0; // after the last fences
	index_base = 0;
	index_type = 0;
	num_instances = 1;
}

bool PM4Processor::check_interrupts() {
	uint32_t count = retired;
	while (count != 0) {
		if (retired.compare_exchange_weak(count, count - 1)) {
			return true;
		}
	}
	return false;
}

bool PM4Processor::busy() {
	return !ibs.empty() || ring.state == STATE_STALLED;
}

void PM4Processor::warn_once(uint32_t key, const char *message) {
	if (warned.insert(key).second) {
		Logger::warning("%s (logged once)", message);
	}
}

void PM4Processor::process(uint32_t value) {
	feed(ring, value);
}

bool PM4Processor::run() {
	while (true) {
		Parser &parser = ibs.empty() ? ring : ibs.back().parser;
		if (parser.state == STATE_STALLED) {
			if (!execute(parser)) return false;
			parser.args.clear();
			parser.state = STATE_NEXT;
			continue;
		}

		if (ibs.empty()) return true;

		IndirectBuffer &ib = ibs.back();
		if (ib.pos >= ib.size) {
			if (ib.parser.state != STATE_NEXT) {
				Logger::warning(
					"PM4: indirect buffer 0x%08X (%i dwords) ends inside a packet: header 0x%08X, %i of %i dwords",
					ib.addr, ib.size, ib.parser.args.empty() ? 0 : ib.parser.args[0],
					(int)ib.parser.args.size(), (int)ib.parser.argnum
				);
			}
			ibs.pop_back();
			continue;
		}

		uint32_t value = physmem->read<uint32_t>(ib.addr + ib.pos * 4);
		ib.pos++;
		feed(ib.parser, value); // may push another indirect buffer
	}
}

void PM4Processor::feed(Parser &parser, uint32_t value) {
	if (parser.state == STATE_NEXT) {
		if (parser.skip) {
			parser.skip--;
			return;
		}

		int type = value >> 30;
		if (type == 0 || type == 3) {
			parser.state = STATE_ARGUMENTS;
			parser.argnum = ((value >> 16) & 0x3FFF) + 2;
			parser.args.clear();
			parser.args.push_back(value);
		}
		else if (type == 2) {} // filler
		else {
			Logger::warning("Unknown pm4 packet type: %i", type);
		}
	}
	else if (parser.state == STATE_ARGUMENTS) {
		parser.args.push_back(value);
		if (parser.args.size() == parser.argnum) {
			if (execute(parser)) {
				parser.args.clear();
				parser.state = STATE_NEXT;
			}
			else {
				parser.state = STATE_STALLED;
			}
		}
	}
}

void PM4Processor::draw(uint32_t count, bool indexed, uint32_t index_addr, const uint32_t *immediate) {
	if (draw_started) draw_started();

	GPUBackend::Draw draw;
	draw.count = count;
	draw.instances = num_instances;
	draw.indexed = indexed;
	draw.index_addr = index_addr;
	draw.index_type = index_type & 3;
	draw.index_swap = (index_type >> 2) & 3;
	draw.immediate = immediate;
	if (GPUStreamOut::enabled(regs.data())) {
		// The vertex shader may read what the draws before wrote
		renderer->flush();
		streamout.draw(regs.data(), draw);
	}
	renderer->draw(regs.data(), draw);
}

// Packets that read or write memory themselves: memory has to hold the
// results of the draws before them
bool PM4Processor::accesses_memory(int opcode) {
	switch (opcode) {
		case PM4_MEM_WRITE:
		case PM4_MEM_SEMAPHORE:
		case PM4_WAIT_REG_MEM:
		case PM4_COPY_DW:
		case PM4_COND_EXEC:
		case PM4_STRMOUT_BUFFER_UPDATE:
			return true;
	}
	return false;
}

// WAIT_REG_MEM on a register: no memory access. GX2 waits this way for the
// end of the SURFACE_SYNC before it.
bool PM4Processor::register_wait(const std::vector<uint32_t> &args) {
	return ((args[0] >> 8) & 0xFF) == PM4_WAIT_REG_MEM && !(args.at(1) & 0x10);
}

void PM4Processor::call_ib(uint32_t addr, uint32_t size) {
	Logger::trace("GPU: pm4 indirect buffer 0x%08X, %i dwords (depth %i)", addr & ~3, (int)(size & 0xFFFFF), (int)ibs.size() + 1);
	if (ibs.size() >= PM4_MAX_IB_DEPTH) {
		Logger::warning("PM4: indirect buffers nested too deep, ignoring 0x%08X", addr);
		return;
	}
	IndirectBuffer ib;
	ib.addr = addr & ~3;
	ib.size = size & 0xFFFFF;
	ib.pos = 0;
	ib.parser.reset();
	ibs.push_back(ib);
}

uint32_t PM4Processor::read32(uint32_t addr, int swap) {
	uint32_t value = physmem->read<uint32_t>(addr & ~3); // big endian view
	if (swap == 0) return pm4_swap32(value);
	if (swap == 1) return (value << 16) | (value >> 16);
	return value;
}

// Every memory write of a packet is logged (except register shadow copies)
// to follow GPU writes, e.g. from GX2DirectCallDisplayList.
void PM4Processor::log_write(uint32_t addr, int size, uint64_t value, int swap) {
	if (PM4_SET_CONFIG_REG <= cur_opcode && cur_opcode <= PM4_SET_ALL_CONTEXTS) return;
	if (size == 8) {
		Logger::trace("GPU write: pm4 0x%02X%s -> [0x%08X] = 0x%08X%08X (64 bit, swap %i)", cur_opcode, ibs.empty() ? "" : " (ib)", addr, (uint32_t)(value >> 32), (uint32_t)value, swap);
	}
	else {
		Logger::trace("GPU write: pm4 0x%02X%s -> [0x%08X] = 0x%08X (32 bit, swap %i)", cur_opcode, ibs.empty() ? "" : " (ib)", addr, (uint32_t)value, swap);
	}
}

void PM4Processor::write32(uint32_t addr, uint32_t value, int swap) {
	log_write(addr & ~3, 4, value, swap);
	if (swap == 0) value = pm4_swap32(value);
	else if (swap == 1) value = (value << 16) | (value >> 16);
	physmem->write<uint32_t>(addr & ~3, value);
}

uint64_t PM4Processor::read64(uint32_t addr, int swap) {
	addr &= ~7;
	if (swap == 3) return physmem->read<uint64_t>(addr);
	uint64_t lo = read32(addr, swap);
	uint64_t hi = read32(addr + 4, swap);
	return lo | (hi << 32);
}

void PM4Processor::write64(uint32_t addr, uint64_t value, int swap) {
	addr &= ~7;
	if (swap == 3) {
		log_write(addr, 8, value, swap);
		physmem->write<uint64_t>(addr, value);
	}
	else {
		write32(addr, value & 0xFFFFFFFF, swap);
		write32(addr + 4, value >> 32, swap);
	}
}

// 64 bit GPU clock counter for EVENT_WRITE_EOP DATA_SEL 3. GX2 calibrates the
// GPU time against the CPU time itself (GX2GPUTimeToCPUTime), so only a
// monotonic counter is needed. The 27 MHz rate is an assumption [V].
uint64_t PM4Processor::gpu_clock() {
	return clock->now() * 27000000 / EmulatedClock::FREQUENCY;
}

uint32_t PM4Processor::get_reg(uint32_t offset) {
	offset &= ~3;
	if (offset < PM4_CONTEXT_START) {
		return physmem->read<uint32_t>(0xC200000 + offset);
	}
	if (offset < PM4_REG_FILE_SIZE) {
		return regs[offset / 4];
	}
	return 0;
}

void PM4Processor::set_reg(uint32_t offset, uint32_t value) {
	offset &= ~3;
	if (offset >= PM4_REG_FILE_SIZE) {
		warn_once(0x10000000 | (offset >> 12), "PM4: register write outside of the register file");
		return;
	}
	if (offset < PM4_CONTEXT_START) {
		// Other devices (display, DMA, ...) may use the results after it, and
		// the CPU may wait for the memory copy of a scratch register
		if (offset < PM4_CONFIG_START || offset >= PM4_CONFIG_END ||
			(offset >= PM4_SCRATCH_START && offset < PM4_SCRATCH_END))
		{
			renderer->flush();
		}
		physmem->write<uint32_t>(0xC200000 + offset, value);
		return;
	}
	regs[offset / 4] = value;
}

uint32_t PM4Processor::stored_reg(uint32_t offset) {
	return regs[(offset & ~3) / 4];
}

void PM4Processor::store_reg(uint32_t offset, uint32_t value) {
	regs[(offset & ~3) / 4] = value;
}

void PM4Processor::set_regs(RegClass cls, uint32_t index, const uint32_t *values, size_t count) {
	uint32_t base = PM4_CLASS_BASE[cls];
	for (size_t i = 0; i < count; i++) {
		set_reg(base + (index + i) * 4, values[i]);
	}

	// Register shadowing (CONTEXT_CONTROL SHADOW_ENABLE): a copy of every
	// register that is set goes to the shadow memory of its class, which
	// a later LOAD_* packet loads again (GX2 context states). The shadow
	// memory is not byte swapped ([R] decaf).
	if ((shadow_enable & (1 << cls)) && shadow_base[cls]) {
		for (size_t i = 0; i < count; i++) {
			write32(shadow_base[cls] + (index + i) * 4, values[i], 0);
		}
	}
}

// LOAD_*: address lo, address hi, then pairs of (first dword, dword count)
// relative to the class base. The address becomes the shadow address.
void PM4Processor::load_regs(RegClass cls, const std::vector<uint32_t> &args) {
	if (!(load_control & (1 << cls))) return; // [R] decaf: LOAD_CONTROL gates the load

	uint32_t addr = args.at(1) & ~3;
	shadow_base[cls] = addr;

	uint32_t base = PM4_CLASS_BASE[cls];
	for (size_t i = 3; i + 1 < args.size(); i += 2) {
		uint32_t start = args[i] & 0xFFFF;
		uint32_t count = args[i + 1] & 0x3FFF;
		for (uint32_t j = 0; j < count; j++) {
			set_reg(base + (start + j) * 4, read32(addr + (start + j) * 4, 0));
		}
	}
}

// A packet with the PREDICATE bit (0) of its header is skipped while
// SET_PREDICATION is active and its condition fails. Zpass: the occlusion
// query is visible if the begin and end counts of the render backends
// (ZPASS_DONE above) add up to more than 0; slots without both valid bits
// count nothing. PREDICATE (8) of SET_PREDICATION: 1 = draw if visible, 0 =
// draw if not visible [R] radeon r600d.h PREDICATION_DRAW_VISIBLE. HINT (12)
// = NOWAIT_DRAW ([R] radeon): the CP does not wait for the results and
// draws when they are not there yet. On the console the draws with HINT run
// whatever the query gave (gx2t_pipeline cond_*_hint_*: the query ends
// right before), so the counts are not written yet then; the emulator has
// no such delay and draws [V].
bool PM4Processor::predicated_out(uint32_t header) {
	if (!(header & 1) || (header >> 30) != 3 || pred_op == 0) {
		return false;
	}
	if ((pred_flags >> 12) & 1) {
		return false;
	}
	if (pred_op != 1) {
		warn_once(0x20000000 | pred_op, StringUtils::format("PM4: predication operation %i not implemented", pred_op).c_str());
		return false;
	}
	renderer->flush();
	uint32_t addr = pred_addr & ~7;
	uint64_t count = 0;
	for (int rb = 0; rb < 4; rb++) {
		uint64_t begin = read64(addr + rb * 16, 0);
		uint64_t end = read64(addr + rb * 16 + 8, 0);
		if ((begin >> 63) && (end >> 63)) {
			count += (end & ~0x8000000000000000ull) - (begin & ~0x8000000000000000ull);
		}
	}
	bool visible = count != 0;
	bool draw_if_visible = (pred_flags >> 8) & 1;
	return visible != draw_if_visible;
}

bool PM4Processor::execute(Parser &parser) {
	const std::vector<uint32_t> &args = parser.args;

	int type = args[0] >> 30;
	if (type == 0) {
		uint32_t offset = (args[0] & 0xFFFF) << 2;
		for (size_t i = 1; i < args.size(); i++) {
			set_reg(offset, args[i]);
			offset += 4;
		}
		return true;
	}

	int opcode = (args[0] >> 8) & 0xFF;
	cur_opcode = opcode;
	if (predicated_out(args[0])) {
		return true;
	}
	// Results go to memory before a packet reads or writes it. Only
	// EVENT_WRITE_EOP does not wait: its write happens when the draws before
	// it are done, the packets behind it go on, like on the hardware [R].
	if (accesses_memory(opcode) && !register_wait(args)) {
		renderer->flush();
	}
	else if (opcode == PM4_EVENT_WRITE) {
		// With an address the event writes to memory (queries)
		if (args.size() >= 4) renderer->flush();
		else renderer->sync();
	}
	else if (opcode == PM4_SURFACE_SYNC) {
		renderer->sync();
	}
	switch (opcode) {
		// Packets without an effect outside of rendering: draws, cache
		// flushes / syncs.
		case PM4_NOP:
		case PM4_INDIRECT_BUFFER_END:
		case PM4_START_3D_CMDBUF:
		case PM4_PFP_SYNC_ME:
		case PM4_SURFACE_SYNC:
		case PM4_ME_INITIALIZE:
		case PM4_STRMOUT_BASE_UPDATE:
		case PM4_SURFACE_BASE_UPDATE:
			return true;

		// Draws: the vertex count is followed by DRAW_INITIATOR (SOURCE_SELECT
		// 1-0: 0 = DMA, 1 = immediate, 2 = auto index).
		// INDEX_TYPE: type (1-0: 16/32 bit), swap mode (3-2).
		case PM4_INDEX_TYPE:
			index_type = args.at(1);
			return true;

		case PM4_NUM_INSTANCES:
			num_instances = args.at(1);
			return true;

		// INDEX_BASE: address lo, address hi
		case PM4_INDEX_BASE:
			index_base = args.at(1) & ~1;
			return true;

		// SET_PREDICATION: address lo, PRED_OP (18-16) | HINT (12) | PREDICATE
		// (8) | address hi. Built by GX2QueryBeginConditionalRender (PRED_OP 1 =
		// zpass for occlusion queries, 2 = primcount) and
		// GX2QueryEndConditionalRender (0) [RE gx2.rpl 0x0202bab0, 0x0202bb84].
		// Packets with the PREDICATE bit (0) of the header, the draws of GX2
		// among them, are skipped when the condition fails (predicated_out).
		case PM4_SET_PREDICATION:
			pred_addr = args.at(1);
			pred_flags = args.at(2) & 0xFFFF;
			pred_op = (args.at(2) >> 16) & 7;
			return true;

		// DRAW_INDEX_AUTO: count, initiator. With USE_OPAQUE (6) of the
		// initiator the vertex count comes from the stream out registers
		// (GX2DrawStreamOut: count 0, initiator 0x42, the filled size of the
		// saved stream out context copied to VGT_STRMOUT_DRAW_OPAQUE_BUFFER_
		// FILLED_SIZE with COPY_DW, VERTEX_STRIDE = stride >> 2 [RE gx2.rpl
		// 0x020049e8]): (filled size - DRAW_OPAQUE_OFFSET) / stride, all in
		// dwords (the filled size of STRMOUT_BUFFER_UPDATE below; the unit of
		// the offset [V], GX2 leaves it 0).
		case PM4_DRAW_INDEX_AUTO: {
			uint32_t count = args.at(1);
			if ((args.at(2) >> 6) & 1) {
				uint32_t filled = regs[VGT_STRMOUT_DRAW_OPAQUE_BUFFER_FILLED_SIZE / 4];
				uint32_t offset = regs[VGT_STRMOUT_DRAW_OPAQUE_OFFSET / 4];
				uint32_t stride = regs[VGT_STRMOUT_DRAW_OPAQUE_VERTEX_STRIDE / 4];
				count = stride && filled > offset ? (filled - offset) / stride : 0;
			}
			draw(count, false, 0, nullptr);
			return true;
		}

		// DRAW_INDEX_IMMD: count, initiator, indices
		case PM4_DRAW_INDEX_IMMD:
			if (args.size() > 3) draw(args.at(1), true, 0, &args[3]);
			return true;

		// DRAW_INDEX: address lo, address hi, count, initiator
		case PM4_DRAW_INDEX:
			draw(args.at(3), true, args.at(1) & ~1, nullptr);
			return true;

		// DRAW_INDEX_2: max size, address lo, address hi, count, initiator
		case PM4_DRAW_INDEX_2:
			draw(args.at(4), true, args.at(2) & ~1, nullptr);
			return true;

		case PM4_DRAW_INDEX_OFFSET:
		case PM4_DRAW_INDEX_OFFSET_2:
		case PM4_DRAW_INDEX_MULTI_AUTO:
		case PM4_DRAW_INDEX_MULTI_ELEMENT:
			warn_once(0x2D000000 | opcode, StringUtils::format("PM4: draw packet 0x%02X not implemented", opcode).c_str());
			return true;

		// PRED_EXEC: DEVICE_SELECT (31-24), EXEC_COUNT (13-0). The following
		// dwords are executed when this GPU is selected. There is only one
		// GPU, so they are executed (not verified on the Wii U [V]).
		case PM4_PRED_EXEC:
			return true;

		// COND_EXEC: address lo, address hi, dword count. The following
		// dwords are skipped when the dword at the address is 0.
		case PM4_COND_EXEC: {
			uint32_t addr = args.at(1);
			uint32_t count = args.at(3) & 0x3FFF;
			if (read32(addr & ~3, addr & 3) == 0) {
				parser.skip = count;
			}
			return true;
		}

		// CONTEXT_CONTROL: LOAD_CONTROL, SHADOW_ENABLE (bit = RegClass)
		case PM4_CONTEXT_CONTROL:
			load_control = args.at(1);
			shadow_enable = args.at(2);
			return true;

		// INDIRECT_BUFFER(_PRIV): address lo, address hi, size in dwords
		case PM4_INDIRECT_BUFFER:
		case PM4_INDIRECT_BUFFER_PRIV:
			call_ib(args.at(1), args.at(3));
			return true;

		// STRMOUT_BUFFER_UPDATE ([R] decaf): control, dst lo, dst hi,
		// src lo, src hi. control: STORE_BUFFER_FILLED_SIZE (0),
		// OFFSET_SOURCE (2-1: packet, VGT filled size, memory, none),
		// SELECT_BUFFER (9-8). GX2SetStreamOutContext: offset 0 from the
		// packet or the saved filled size from memory (source 2);
		// GX2SaveStreamOutContext: store, source 3 [RE gx2.rpl 0x020312c0,
		// 0x020311ec]. The filled size is the write position of the buffer in
		// dwords, stored little endian (console, gx2t_pipeline so_tri: 12
		// after 3 vertices of 16 bytes); the offset of the packet is in dwords
		// too ([R] Mesa r600: "buffer offset in DW").
		case PM4_STRMOUT_BUFFER_UPDATE: {
			uint32_t control = args.at(1);
			int buffer = (control >> 8) & 3;
			if (control & 1) {
				uint32_t dst = args.at(2);
				write32(dst & ~3, streamout.offset[buffer] / 4, dst & 3);
			}
			int source = (control >> 1) & 3;
			if (source == 0) streamout.offset[buffer] = args.at(4) * 4;
			else if (source == 2) {
				uint32_t src = args.at(4);
				streamout.offset[buffer] = read32(src & ~3, src & 3) * 4;
			}
			return true;
		}

		// MEM_SEMAPHORE: address lo, SEM_SEL (31-29, 6 = signal, 7 = wait) |
		// address hi (7-0). Built by GX2SetSemaphore. The semaphore is a 64
		// bit counter in GPU byte order: little endian, like every GPU memory
		// access without a swap mode (the address has no swap bits set) [V].
		case PM4_MEM_SEMAPHORE: {
			uint32_t addr = args.at(1);
			int swap = addr & 3;
			addr &= ~7;
			int sel = args.at(2) >> 29;
			uint64_t value = read64(addr, swap);
			if (sel == 6) {
				write64(addr, value + 1, swap);
			}
			else if (sel == 7) {
				if (value == 0) {
					return false; // waits until the semaphore is signaled
				}
				else {
					write64(addr, value - 1, swap);
				}
			}
			else {
				warn_once(0x39000000 | sel, StringUtils::format("PM4: MEM_SEMAPHORE with unknown SEM_SEL %i", sel).c_str());
			}
			return true;
		}
		
		// COPY_DW ([R] decaf): select (bit 0 src, bit 1 dst: 0 = register,
		// 1 = memory), src lo, src hi, dst lo, dst hi. Registers are given
		// as dword index.
		case PM4_COPY_DW: {
			uint32_t select = args.at(1);
			uint32_t src = args.at(2);
			uint32_t dst = args.at(4);
			uint32_t value = (select & 1) ? read32(src & ~3, src & 3) : get_reg(src << 2);
			if (select & 2) write32(dst & ~3, value, dst & 3);
			else set_reg(dst << 2, value);
			return true;
		}

		// WAIT_REG_MEM: function (2-0) | MEM_SPACE (4) | ENGINE (8), address lo
		// (swap in bits 1-0 for memory), address hi, reference, mask, poll
		// interval. Built by GX2SetGPUFence, GX2WaitForFreeScanBuffer,
		// GX2SwapScanBuffers, ...
		case PM4_WAIT_REG_MEM: {
			uint32_t control = args.at(1);
			uint32_t addr = args.at(2);
			uint32_t reference = args.at(4);
			uint32_t mask = args.at(5);
			uint32_t value;
			if (control & 0x10) value = read32(addr & ~3, addr & 3);
			else value = get_reg(addr << 2);
			if (!pm4_compare(control & 7, value & mask, reference)) {
				// Whoever changes the register may look at the results first
				if (!(control & 0x10)) renderer->flush();
				return false;
			}
			if (!(control & 0x10)) renderer->sync();
			return true;
		}

		// MEM_WRITE: address lo (swap in bits 1-0), address hi | CNTR_SEL (16)
		// | WR_CONFIRM (17) | DATA32 (18), data lo, data hi.
		case PM4_MEM_WRITE: {
			uint32_t addr = args.at(1);
			uint32_t flags = args.at(2);
			uint32_t datalo = args.at(3);
			uint32_t datahi = args.at(4);
			if (flags & (1 << 16)) {
				write64(addr & ~7, gpu_clock(), addr & 3);
			}
			else if (flags & (1 << 18)) {
				write32(addr & ~3, datalo, addr & 3);
			}
			else {
				write64(addr & ~7, datalo | ((uint64_t)datahi << 32), addr & 3);
			}
			return true;
		}

		// EVENT_WRITE: event initiator (EVENT_TYPE 5-0, EVENT_INDEX 11-8),
		// and for events with data: address lo, address hi.
		case PM4_EVENT_WRITE: {
			int event = args.at(1) & 0x3F;
			if (args.size() >= 4 && event == 0x15) {
				// ZPASS_DONE (occlusion query, GX2QueryBegin/End): every render
				// backend writes its 64 bit sample count with bit 63 as valid flag
				// to address + rb * 16. GX2QueryGetOcclusionResult reads the
				// counts as little endian, waits for the valid flags of the begin
				// (+0) and end (+8) values and adds end - begin of every backend.
				// The query buffer is 0x40 bytes (4 slots); Latte has two
				// backends, slots 2 and 3 stay 0 without valid flags (console,
				// gx2t_pipeline occ_*). The counters run on from the reset, so
				// their values (not the differences) depend on what ran before.
				uint32_t addr = args.at(2);
				for (int rb = 0; rb < 2; rb++) {
					write64((addr & ~7) + rb * 16, renderer->zpass_count(rb) | 0x8000000000000000ull, addr & 3);
				}
			}
			else if (args.size() >= 4 && event == 0x20) {
				// SAMPLE_STREAMOUTSTATS (GX2 stream out statistics queries,
				// begin at +0, end at +0x10): two 64 bit counters with bit 63
				// as valid flag. GX2QueryGetStreamOutStatsResult waits for
				// the four valid flags and returns end - begin of the second
				// value, then of the first [RE gx2.rpl 0x0202c324]. Mesa r600
				// reads primitives written from the second value and storage
				// needed from the first [R].
				uint32_t addr = args.at(2);
				write64((addr & ~7), streamout.storage_needed | 0x8000000000000000ull, addr & 3);
				write64((addr & ~7) + 8, streamout.primitives_written | 0x8000000000000000ull, addr & 3);
			}
			else if (args.size() >= 4) {
				warn_once(0x46000000 | event, StringUtils::format("PM4: EVENT_WRITE 0x%02X with address not implemented", event).c_str());
			}
			return true;
		}

		// EVENT_WRITE_EOP: event initiator, address lo (swap in bits 1-0),
		// DATA_SEL (31-29) | INT_SEL (25-24) | address hi, data lo, data hi.
		// DATA_SEL: 0 = none, 1 = 32 bit data, 2 = 64 bit data, 3 = 64 bit
		// GPU clock (GX2SampleBottomGPUCycle). INT_SEL: 0 = none, 1 = interrupt
		// only, 2 = interrupt after the write (TCL retire timestamp).
		case PM4_EVENT_WRITE_EOP: {
			uint32_t addr = args.at(2);
			int swap = addr & 3;
			int datasel = args.at(3) >> 29;
			int intsel = (args.at(3) >> 24) & 3;
			uint32_t datalo = args.at(4);
			uint32_t datahi = args.at(5);
			renderer->fence([=] {
				int current = cur_opcode; // for log_write
				cur_opcode = PM4_EVENT_WRITE_EOP;
				if (intsel != 1) {
					if (datasel == 1) write32(addr & ~3, datalo, swap);
					else if (datasel == 2) write64(addr & ~7, datalo | ((uint64_t)datahi << 32), swap);
					else if (datasel == 3) write64(addr & ~7, gpu_clock(), swap);
				}
				if (intsel == 1 || intsel == 2) {
					retired++;
				}
				cur_opcode = current;
			});
			return true;
		}

		case PM4_LOAD_CONFIG_REG: load_regs(CLASS_CONFIG, args); return true;
		case PM4_LOAD_CONTEXT_REG: load_regs(CLASS_CONTEXT, args); return true;
		case PM4_LOAD_ALU_CONST: load_regs(CLASS_ALU_CONST, args); return true;
		case PM4_LOAD_BOOL_CONST: load_regs(CLASS_BOOL_CONST, args); return true;
		case PM4_LOAD_LOOP_CONST: load_regs(CLASS_LOOP_CONST, args); return true;
		case PM4_LOAD_RESOURCE: load_regs(CLASS_RESOURCE, args); return true;
		case PM4_LOAD_SAMPLER: load_regs(CLASS_SAMPLER, args); return true;
		case PM4_LOAD_CTL_CONST: load_regs(CLASS_CTL_CONST, args); return true;

		// SET_*: register index relative to the class base, values
		case PM4_SET_CONFIG_REG:
		case PM4_SET_CONTEXT_REG:
		case PM4_SET_ALU_CONST:
		case PM4_SET_BOOL_CONST:
		case PM4_SET_LOOP_CONST:
		case PM4_SET_RESOURCE:
		case PM4_SET_SAMPLER:
		case PM4_SET_CTL_CONST: {
			static const RegClass classes[] = {
				CLASS_CONFIG, CLASS_CONTEXT, CLASS_ALU_CONST, CLASS_BOOL_CONST,
				CLASS_LOOP_CONST, CLASS_RESOURCE, CLASS_SAMPLER, CLASS_CTL_CONST
			};
			RegClass cls = classes[opcode - PM4_SET_CONFIG_REG];
			if (args.size() > 2) {
				set_regs(cls, args.at(1) & 0xFFFF, &args[2], args.size() - 2);
			}
			return true;
		}

		// SET_ALL_CONTEXTS ([R] decaf): context register index, value.
		// Built by GX2SetShaderModeEx / GX2SetComputeShader.
		case PM4_SET_ALL_CONTEXTS:
			if (args.size() > 2) {
				set_regs(CLASS_CONTEXT, args.at(1) & 0xFFFF, &args[2], args.size() - 2);
			}
			return true;
	}

	std::string dump;
	for (size_t i = 1; i < args.size() && i <= 8; i++) {
		dump += StringUtils::format(" %08X", args[i]);
	}
	Logger::warning("Unknown pm4 opcode: 0x%02X%s (%i dwords):%s", opcode, ibs.empty() ? "" : " (ib)", (int)args.size(), dump);
	return true;
}


CPController::CPController(PhysicalMemory *physmem, EmulatedClock *clock, TimeSync *time_sync, const GPUTiling *tiling, const std::string &backend) :
	pm4(physmem, clock, tiling, backend)
{
	this->physmem = physmem;
	this->clock = clock;
	this->time_sync = time_sync;
	submission_id = 0;
	passed_id = 0;
	ring_stalled = false;
	work = false;
	stop = false;
	fetching = false;
	drawing = false;
	waiting = false;
	draws_done = false;
	resets = 0;

	pm4.set_draws_done([this] {
		{
			std::lock_guard<std::mutex> guard(wake_lock);
			draws_done = true;
		}
		wake.notify_one();
	});
	pm4.draw_started = [this] {
		// Only this thread changes drawing
		if (drawing) return;
		{
			std::lock_guard<std::mutex> guard(wake_lock);
			fetching = false;
			drawing = true;
			set_stalled(false);
		}
		fetched.notify_all();
	};
}

CPController::~CPController() {
	shutdown();
}

void CPController::shutdown() {
	{
		std::lock_guard<std::mutex> guard(wake_lock);
		stop = true;
		submissions.clear();
		update_limit();
	}
	wake.notify_one();
	fetched.notify_all();
	if (thread.joinable()) {
		thread.join();
	}
	pm4.shutdown(); // its threads use wake
}

void CPController::kick() {
	{
		std::lock_guard<std::mutex> guard(wake_lock);
		if (!thread.joinable()) {
			thread = std::thread(&CPController::thread_func, this);
		}
		work = true;
	}
	wake.notify_one();
}

uint64_t CPController::emulated_time() {
	return clock->now() * TimeSync::TICKS_PER_CLOCK;
}

// CP_RB_WPTR was written: the commands up to it have to be done within
// SUBMISSION_TICKS of emulated time. Without this the emulated time of a slow
// host runs away from the GPU, and GX2 resets a GPU that works: before the
// first flip GX2SwapScanBuffers allows only 3 swaps that are not displayed
// yet [RE gx2.rpl, "GX2:Hang detected"], and the reset drops the commands, so
// a program that needs longer for its first frame never shows one.
void CPController::submit() {
	std::lock_guard<std::mutex> guard(wake_lock);
	uint32_t last = submissions.empty() ? (uint32_t)rb_rptr : submissions.back().end;
	if (rb_wptr == last) return;
	submissions.push_back({++submission_id, rb_wptr, emulated_time()});
	update_limit();
}

// The packets up to rb_rptr are executed. Their submissions are finished when
// the draws are done. Runs on the command processor thread.
void CPController::pass_submissions() {
	uint64_t id = 0;
	{
		std::lock_guard<std::mutex> guard(wake_lock);
		for (const Submission &submission : submissions) {
			if (submission.id > passed_id && submission.end == rb_rptr) {
				id = submission.id;
				break;
			}
		}
		if (id == 0) return;
		passed_id = id;
	}
	pm4.finish([this, id] { finish_submissions(id); });
}

void CPController::finish_submissions(uint64_t id) {
	std::lock_guard<std::mutex> guard(wake_lock);
	while (!submissions.empty() && submissions.front().id <= id) {
		submissions.pop_front();
	}
	update_limit();
}

// Called with wake_lock held. While the GPU waits, the emulated time has to go
// on: a core or a device ends the wait. The time after it counts from its end.
void CPController::set_stalled(bool value) {
	if (ring_stalled == value) return;
	ring_stalled = value;
	if (!value) {
		uint64_t now = emulated_time();
		for (Submission &submission : submissions) submission.time = now;
	}
	update_limit();
}

// Called with wake_lock held
void CPController::update_limit() {
	if (ring_stalled || submissions.empty()) time_sync->setLimit(TimeSync::NO_LIMIT);
	else {
		uint64_t ticks = time_sync->isCoupled() ? SUBMISSION_TICKS : SUBMISSION_TICKS_FREE;
		time_sync->setLimit(submissions.front().time + ticks);
	}
}

// On the console the command processor fetches the ring as soon as CP_RB_WPTR
// is written and executes packets that only write registers or memory within
// a few microseconds [V], while a draw takes longer. Waking the thread takes
// tens of microseconds of host time, in which the PPC would run on for
// thousands of instructions. So the PPC waits here for the packets before the
// first draw; from there on both run side by side. The kernel exploit of the
// Aroma start needs this: it increments the free list index of the kernel heap
// with two MEM_SEMAPHORE packets and registers a driver right after.
void CPController::wait_fetched() {
	std::unique_lock<std::mutex> guard(wake_lock);
	// A packet that writes CP_RB_WPTR cannot wait for its own thread
	if (std::this_thread::get_id() == thread.get_id()) return;
	fetched.wait(guard, [this] { return stop || drawing || (!work && !fetching); });
}

// The command processor runs on its own host thread, like the GPU runs next
// to the CPU on the console: a PPC that submits commands does not execute
// (and render) them itself any more. TimeSync bounds the emulated time that
// the work may take (submit), not the order inside of it: the
// packets up to the first draw of a kick are done when the write of
// CP_RB_WPTR returns (wait_fetched), but for the writes of EVENT_WRITE_EOP
// packets behind older draws; the draws and everything behind them
// take host time, so in emulated time they depend on the host [V].
void CPController::thread_func() {
	std::unique_lock<std::mutex> guard(wake_lock);
	while (true) {
		wake.wait(guard, [this] { return work || stop || draws_done; });
		if (stop) return;
		if (draws_done) {
			draws_done = false;
			guard.unlock();
			{
				std::lock_guard<std::recursive_mutex> pm4_guard(pm4_lock);
				pm4.poll();
			}
			guard.lock();
			if (!work) continue;
		}
		work = false;
		fetching = true;
		uint32_t generation = resets;
		guard.unlock();

		{
			std::lock_guard<std::recursive_mutex> pm4_guard(pm4_lock);
			// A kick from before a reset is dropped: the ring registers are
			// cleared, the read pointer writeback would go to address 0
			if (generation == resets) {
				process();
				waiting = pm4.busy();
			}
		}

		guard.lock();
		// New work: the next pass decides
		if (!work) set_stalled(waiting || rb_rptr != rb_wptr);
		fetching = false;
		drawing = false;
		fetched.notify_all();
	}
}

// A retire timestamp (EVENT_WRITE_EOP with INT_SEL) puts an IH entry into
// the ring only while CP_INT_CNTL enables source 0xB5 [R: Linux r600_irq_set
// enables TIME_STAMP_INT_ENABLE for the fence interrupt]. A timestamp that
// retires while the bit is clear is dropped [V]: TCLWaitTimestamp reads the
// retire timestamp from memory after it set the bit and waits with a timeout,
// so it does not rely on an interrupt from before.
bool CPController::check_interrupts() {
	return pm4.check_interrupts() && (int_cntl & TIME_STAMP_INT_ENABLE);
}

void CPController::reset() {
	pm4.reset();

	memset(pfp_ucode_data, 0, sizeof(pfp_ucode_data));
	memset(me_ram_data, 0, sizeof(me_ram_data));

	pfp_ucode_addr = 0;
	me_ram_addr = 0;

	rb_base = 0;
	rb_cntl = 0;
	rb_rptr_addr = 0;
	rb_rptr = 0;
	rb_wptr = 0;
	rb_wptr_delay = 0;
	rb_rptr_wr = 0;
	me_cntl = 0; // [V] running, the kernel halts it before it loads the microcode
	int_cntl = 0;
	waiting = false;

	// Drop the kicks of the old command stream (thread_func)
	resets++;
	std::lock_guard<std::mutex> guard(wake_lock);
	work = false;
	submissions.clear();
	ring_stalled = false;
	update_limit();
	fetched.notify_all();
}

// Runs on the command processor thread with pm4_lock held
void CPController::process() {
	// A halted micro engine fetches nothing, the ring is processed when it is
	// started again
	if (me_cntl & ME_CNTL_ME_HALT) return;

	uint32_t bufsize = 2 << (rb_cntl & 0x3F);

	while (pm4.run()) {
		pass_submissions();
		if (rb_rptr == rb_wptr) break;
		uint32_t value = physmem->read<uint32_t>(rb_base + rb_rptr * 4);
		pm4.process(value);
		rb_rptr = (rb_rptr + 1) % bufsize;
	}

	if (rb_rptr == rb_wptr && !pm4.busy()) {
		pm4.idle();
	}

	if (!(rb_cntl & RB_NO_UPDATE)) {
		physmem->write<uint32_t>(rb_rptr_addr & ~3, rb_rptr);
	}
}

uint32_t CPController::read(uint32_t addr) {
	switch (addr) {
		case CP_RB_BASE: return rb_base >> 8;
		case CP_RB_CNTL: return rb_cntl;
		case CP_RB_RPTR_ADDR: return rb_rptr_addr;
		case CP_RB_RPTR: return rb_rptr;
		case CP_RB_WPTR: return rb_wptr;
		case CP_RB_WPTR_DELAY: return rb_wptr_delay;
		case CP_ME_CNTL: return me_cntl;
		case CP_INT_CNTL: return int_cntl;

		case CP_PFP_UCODE_DATA: {
			uint32_t result = pfp_ucode_data[pfp_ucode_addr++];
			pfp_ucode_addr %= 0x350;
			return result;
		}
		
		case CP_ME_RAM_DATA: {
			uint32_t result = me_ram_data[me_ram_addr++];
			me_ram_addr %= 0x550;
			return result;
		}
	}
	
	Logger::warning("Unknown cp read: 0x%X", addr);
	return 0;
}

void CPController::write(uint32_t addr, uint32_t value) {
	if (addr == CP_RB_BASE) rb_base = value << 8;
	else if (addr == CP_RB_CNTL) rb_cntl = value;
	else if (addr == CP_RB_RPTR_ADDR) rb_rptr_addr = value;
	else if (addr == CP_RB_WPTR) {
		rb_wptr = value;
		if (rb_cntl & RB_RPTR_WR_ENA) {
			rb_rptr = rb_rptr_wr; // with pm4_lock (GPUController::uses_pm4)
		}
		submit();
		kick();
	}
	else if (addr == CP_RB_WPTR_DELAY) rb_wptr_delay = value;
	else if (addr == CP_RB_RPTR_WR) rb_rptr_wr = value;
	else if (addr == CP_INT_CNTL) int_cntl = value;
	else if (addr == CP_ME_CNTL) {
		me_cntl = value;
		if (rb_rptr != rb_wptr) kick();
	}
	
	else if (addr == CP_PFP_UCODE_ADDR) pfp_ucode_addr = value % 0x350;
	else if (addr == CP_PFP_UCODE_DATA) {
		pfp_ucode_data[pfp_ucode_addr++] = value;
		pfp_ucode_addr %= 0x350;
	}
	
	else if (addr == CP_ME_RAM_WADDR) me_ram_addr = value % 0x550;
	else if (addr == CP_ME_RAM_DATA) {
		me_ram_data[me_ram_addr++] = value;
		me_ram_addr %= 0x550;
	}
	
	else {
		Logger::warning("Unknown cp write: 0x%X (0x%08X)", addr, value);
	}
}


DMAProcessor::DMAProcessor(PhysicalMemory *physmem) {
	this->physmem = physmem;
}

void DMAProcessor::reset() {
	state = STATE_NEXT;
	trap = false;
}

bool DMAProcessor::check_interrupts() {
	bool ints = trap;
	trap = false;
	return ints;
}

int DMAProcessor::get_arg_num(Opcode opcode) {
	switch (opcode) {
		case DMA_PACKET_COPY: return 5;
		case DMA_PACKET_FENCE: return 4;
		case DMA_PACKET_TRAP: return 1;
		case DMA_PACKET_CONSTANT_FILL: return 4;
		case DMA_PACKET_NOP: return 1;
	}
	runtime_error("Unknown dma opcode: %i", opcode);
	return 0;
}

void DMAProcessor::process(uint32_t value) {
	if (state == STATE_NEXT) {
		args[0] = value;
		argidx = 1;
		
		Opcode opcode = (Opcode)(value >> 28);
		argnum = get_arg_num(opcode);
		if (argnum > 1) {
			state = STATE_ARGUMENTS;
		}
		else {
			execute();
		}
	}
	else if (state == STATE_ARGUMENTS) {
		args[argidx++] = value;
		if (argidx == argnum) {
			execute();
		}
	}
}

void DMAProcessor::execute() {
	Opcode opcode = (Opcode)(args[0] >> 28);
	if (opcode == DMA_PACKET_COPY) {
		int dwords = args[0] & 0xFFFF;
		uint32_t dst = args[1];
		uint32_t src = args[2];
		Logger::trace("GPU write: dma copy 0x%08X -> 0x%08X, %i dwords", src, dst, dwords);
		for (int i = 0; i < dwords; i++) {
			uint32_t value = physmem->read<uint32_t>(src + i * 4);
			physmem->write<uint32_t>(dst + i * 4, value);
		}
	}
	else if (opcode == DMA_PACKET_FENCE) {
		uint32_t addr = args[1];
		uint32_t value = args[3];
		Logger::trace("GPU write: dma fence -> [0x%08X] = 0x%08X", addr, value);
		physmem->write<uint32_t>(addr, value);
	}
	else if (opcode == DMA_PACKET_TRAP) trap = true;
	else if (opcode == DMA_PACKET_CONSTANT_FILL) {
		int dwords = args[0] & 0xFFFF;
		uint32_t addr = args[1];
		uint32_t value = Endian::swap32(args[2]);
		Logger::trace("GPU write: dma fill [0x%08X], %i dwords = 0x%08X", addr, dwords, args[2]);
		for (int i = 0; i < dwords; i++) {
			physmem->write(addr + i * 4, value);
		}
	}
	else if (opcode == DMA_PACKET_NOP) {}
	else {
		runtime_error("Unknown dma opcode: %i", opcode);
	}
	
	state = STATE_NEXT;
}


DMAController::DMAController(PhysicalMemory *physmem) :
	processor(physmem)
{
	this->physmem = physmem;
}

void DMAController::reset() {
	processor.reset();
	
	rb_cntl = 0;
	rb_base = 0;
	rb_rptr = 0;
	rb_wptr = 0;
	rb_rptr_addr = 0;
}

bool DMAController::check_interrupts() {
	return processor.check_interrupts() && (rb_cntl & 1);
}

void DMAController::process() {
	if (rb_cntl & 1) {
		uint32_t size = 4 << ((rb_cntl >> 1) & 0x1F);
		while (rb_rptr != rb_wptr) {
			uint32_t value = physmem->read<uint32_t>(rb_base + rb_rptr);
			processor.process(value);
			rb_rptr = (rb_rptr + 4) % size;
		}
		
		if (rb_cntl & 0x1000) {
			physmem->write<uint32_t>(rb_rptr_addr, rb_rptr);
		}
	}
}

uint32_t DMAController::read(uint32_t addr) {
	switch (addr) {
		case DMA_RB_CNTL: return rb_cntl;
		case DMA_RB_BASE: return rb_base >> 8;
		case DMA_RB_RPTR: return rb_rptr;
		case DMA_RB_WPTR: return rb_wptr;
		case DMA_STATUS_REG: return 1; //idle
	}
	
	Logger::warning("Unknown dma read: 0x%X", addr);
	return 0;
}

void DMAController::write(uint32_t addr, uint32_t value) {
	if (addr == DMA_RB_CNTL) {
		rb_cntl = value;
		process();
	}
	else if (addr == DMA_RB_BASE) rb_base = value << 8;
	else if (addr == DMA_RB_RPTR) rb_rptr = value;
	else if (addr == DMA_RB_WPTR) {
		rb_wptr = value;
		process();
	}
	else if (addr == DMA_RB_RPTR_ADDR_HI) {}
	else if (addr == DMA_RB_RPTR_ADDR_LO) rb_rptr_addr = value;
	else {
		Logger::warning("Unknown dma write: 0x%X (0x%08X)", addr, value);
	}
}


void HDPHandle::reset() {
	map_base = 0;
	map_end = 0;
	input_addr = 0;
	config = 0;
	dimensions = 0;
}

// [V] The registers read back as written. TCL relies on it for MAP_BASE.
uint32_t HDPHandle::read(uint32_t addr) {
	if (addr == HDP_MAP_BASE) return map_base;
	if (addr == HDP_MAP_END) return map_end;
	if (addr == HDP_INPUT_ADDR) return input_addr;
	if (addr == HDP_CONFIG) return config;
	if (addr == HDP_DIMENSIONS) return dimensions;
	Logger::warning("Unknown hdp handle read: 0x%X", addr);
	return 0;
}

void HDPHandle::write(uint32_t addr, uint32_t value) {
	if (addr == HDP_MAP_BASE) map_base = value;
	else if (addr == HDP_MAP_END) map_end = value;
	else if (addr == HDP_INPUT_ADDR) input_addr = value;
	else if (addr == HDP_CONFIG) config = value;
	else if (addr == HDP_DIMENSIONS) dimensions = value;
	else {
		Logger::warning("Unknown hdp handle write: 0x%X (0x%08X)", addr, value);
	}
}

bool HDPHandle::check(uint32_t offset) {
	uint32_t block = offset >> 8;
	return map_base != map_end && block >= map_base && block <= map_end;
}

uint32_t HDPHandle::bytes_per_element() {
	return 1 << ((config >> 7) & 7);
}

uint32_t HDPHandle::swap_mode() {
	return (config >> 5) & 3;
}

// [V] The window shows the surface row by row with the pitch of
// HDP_DIMENSIONS: TCL allocates pitch * height * bytes per element for it.
// The micro tile order is that of a displayable surface (HDP_CONFIG has no
// field for it), the same that the texture units use for thin surfaces here.
bool HDPHandle::translate(const GPUTiling *tiling, uint32_t offset, uint32_t *address) {
	uint32_t bytes = bytes_per_element();
	uint32_t pitch_tiles = (dimensions & 0x3FF) + 1;
	uint32_t tiles = ((dimensions >> 10) & 0xFFFFF) + 1;
	
	GPUTiling::Surface surface;
	surface.base = input_addr << 8;
	surface.pitch = pitch_tiles * 8;
	surface.height = tiles / pitch_tiles * 8;
	surface.bpp = bytes * 8;
	surface.tile_mode = (config >> 1) & 0xF;
	surface.tile_type = GPUTiling::TILE_DISPLAYABLE;
	
	uint32_t linear = offset - (map_base << 8);
	uint32_t element = linear / bytes;
	uint32_t x = element % surface.pitch;
	uint32_t y = element / surface.pitch;
	if (y >= surface.height) {
		return false;
	}
	
	*address = tiling->address(surface, x, y) + linear % bytes;
	return true;
}


HDPController::HDPController(PhysicalMemory *physmem, const GPUTiling *tiling) {
	this->physmem = physmem;
	this->tiling = tiling;
}

void HDPController::reset() {
	for (int i = 0; i < 32; i++) {
		handles[i].reset();
	}
	unmapped_reported = false;
}

uint32_t HDPController::read(uint32_t addr) {
	if (HDP_HANDLE_START <= addr && addr < HDP_HANDLE_END) {
		addr -= HDP_HANDLE_START;
		return handles[addr / 0x18].read(addr % 0x18);
	}
	else if (HDP_TILING_START <= addr && addr < HDP_TILING_END) {
		uint32_t offset = addr - HDP_TILING_START;
		HDPHandle *handle = find_handle(offset);
		if (!handle) {
			report_unmapped("read", addr);
			return 0;
		}
		
		uint32_t value = 0;
		for (int i = 0; i < 4; i++) {
			uint32_t target;
			if (handle->translate(tiling, offset + i, &target)) {
				value |= physmem->read<uint8_t>(target) << (24 - i * 8);
			}
		}
		return swap(value, handle->swap_mode());
	}
	Logger::warning("Unknown hdp read: 0x%X", addr);
	return 0;
}

void HDPController::write(uint32_t addr, uint32_t value) {
	if (HDP_HANDLE_START <= addr && addr < HDP_HANDLE_END) {
		addr -= HDP_HANDLE_START;
		handles[addr / 0x18].write(addr % 0x18, value);
	}
	else if (HDP_TILING_START <= addr && addr < HDP_TILING_END) {
		uint32_t offset = addr - HDP_TILING_START;
		HDPHandle *handle = find_handle(offset);
		if (!handle) {
			report_unmapped("write", addr);
			return;
		}
		
		value = swap(value, handle->swap_mode());
		for (int i = 0; i < 4; i++) {
			uint32_t target;
			if (handle->translate(tiling, offset + i, &target)) {
				physmem->write<uint8_t>(target, value >> (24 - i * 8));
			}
		}
	}
	else {
		Logger::warning("Unknown hdp write: 0x%X (0x%08X)", addr, value);
	}
}

// Endian swap of the data between the CPU and the surface. The CPU writes
// big endian, the bytes go to the aperture offsets in the order of the bus.
// [R] radeon (r600 ENDIAN_*, linux r600d.h): 0 none, 1 8in16, 2 8in32,
// 3 8in64; [V] that the HDP uses the same coding. GX2 only uses 0-2 [RE
// GX2AllocateTilingApertureEx], 8in64 is not emulated.
uint32_t HDPController::swap(uint32_t value, uint32_t mode) {
	if (mode == 1) {
		return ((value & 0xFF00FF00) >> 8) | ((value & 0x00FF00FF) << 8);
	}
	if (mode == 2) {
		return Endian::swap32(value);
	}
	return value;
}

void HDPController::report_unmapped(const char *access, uint32_t addr) {
	if (!unmapped_reported) {
		Logger::warning("HDP tiling aperture %s outside of every window: 0x%X (further ones are not reported)", access, addr);
		unmapped_reported = true;
	}
}

HDPHandle *HDPController::find_handle(uint32_t offset) {
	for (int i = 0; i < 32; i++) {
		if (handles[i].check(offset)) {
			return &handles[i];
		}
	}
	return nullptr;
}


// Config registers (SET_CONFIG_REG window, MMIO 0x8000 - 0xABFF) that only
// hold state: the software renderer reads them from the register file or
// does not depend on them. Registers with side effects (WAIT_UNTIL, scratch,
// GB_TILING_CONFIG, CP_ME_CNTL, ...) have their own handlers. A config
// register that is in neither list is still stored, but logged once, so that
// a missing side effect is noticed. Names and offsets: [R] Linux r600d.h /
// rv770d.h, Mesa r600d.h. The kernel sets most of them once (MMIO writes),
// GX2 sets the rest in its initial state (SET_CONFIG_REG packets, [RE]
// gx2_debug.c).
struct GPUConfigRegister {
	uint32_t offset;
	uint32_t count;
	const char *name;
};

static const GPUConfigRegister GPU_CONFIG_REGISTERS[] = {
	{0x8000, 1, "GRBM_CNTL"},
	// Status registers: they read as 0, nothing busy, although the command
	// processor thread may still be executing [V]
	{0x8010, 2, "GRBM_STATUS, GRBM_STATUS2"},
	{0x867C, 2, "CP_BUSY_STAT, CP_STAT"},
	{0x85BC, 1, "CP_SEM_WAIT_TIMER"},
	// Writing CP_COHER_CNTL starts a cache flush / invalidate. Memory is
	// always coherent here, so CP_COHER_STATUS reads as done (0).
	{0x85F0, 4, "CP_COHER_CNTL, _SIZE, _BASE, _STATUS"},
	{0x8760, 2, "CP_QUEUE_THRESHOLDS, CP_MEQ_THRESHOLDS"},
	{0x87FC, 1, "CP_PERFMON_CNTL"},
	{0x88C4, 1, "VGT_CACHE_INVALIDATION"},
	{0x88C8, 1, "VGT_GS_PER_ES"},
	{0x88CC, 1, "VGT_ES_PER_GS"},
	{0x88D4, 1, "VGT_GS_VERTEX_REUSE"},
	{0x88E8, 1, "VGT_GS_PER_VS"},
	{0x8950, 2, "CC_GC_SHADER_PIPE_CONFIG, GC_USER_SHADER_PIPE_CONFIG"},
	{0x8958, 1, "VGT_PRIMITIVE_TYPE"},
	{0x8974, 1, "VGT_NUM_INSTANCES"},
	{0x8A14, 1, "PA_CL_ENHANCE"},
	{0x8B10, 1, "PA_SC_LINE_STIPPLE_STATE"},
	{0x8B20, 2, "PA_SC_MULTI_CHIP_CNTL, PA_SC_FORCE_EOV_MAX_CNTS"},
	{0x8BCC, 1, "PA_SC_FIFO_SIZE"},
	{0x8C00, 6, "SQ_CONFIG, SQ_{GPR,THREAD,STACK}_RESOURCE_MGMT*"},
	{0x8C40, 16, "SQ_{ESGS,GSVS,ESTMP,GSTMP,VSTMP,PSTMP,FBUF,REDUC}_RING_BASE/SIZE"},
	{0x8CF0, 1, "SQ_MS_FIFO_SIZES"},
	{0x8D8C, 1, "SQ_DYN_GPR_CNTL_PS_FLUSH_REQ"},
	{0x8DB0, 8, "SQ_DYN_GPR_SIZE_SIMD_AB_0 - 7"},
	{0x900C, 1, "SX_EXPORT_BUFFER_SIZES"},
	{0x9010, 1, "SX_MEMORY_EXPORT_BASE"},
	{0x9014, 1, "SX_MEMORY_EXPORT_SIZE"}, // [V] name, follows SX_MEMORY_EXPORT_BASE
	{0x9058, 1, "SX_DEBUG_1"},
	{0x9100, 1, "SPI_CONFIG_CNTL"},
	{0x913C, 1, "SPI_CONFIG_CNTL_1"},
	{0x9148, 2, "CGTS_TCC_DISABLE, CGTS_USER_TCC_DISABLE"},
	{0x9508, 1, "TA_CNTL_AUX"},
	{0x9610, 2, "TCP_CNTL, TCP_CHAN_STEER"},
	{0x9714, 1, "VC_ENHANCE"},
	{0x9830, 1, "DB_DEBUG"},
	{0x98B0, 1, "DB_DEBUG3"},
	{0x9B8C, 1, "DB_DEBUG4"},
	{0xA008, 1, "SMX_SAR_CTL0"},
	{0xA020, 1, "SMX_DC_CTL0"},
	{0xA02C, 1, "SMX_EVENT_CTL"},
	// 18 samplers per shader stage, red / green / blue / alpha each. GX2
	// clears 0xA600 - 0xA71F and 0xA800 - 0xA91F, which matches Mesa (GS at
	// 0xA800), not decaf (GS at 0xA900).
	{0xA400, 72, "TD_PS_SAMPLER*_BORDER_*"},
	{0xA600, 72, "TD_VS_SAMPLER*_BORDER_*"},
	{0xA800, 72, "TD_GS_SAMPLER*_BORDER_*"}
};

void GPUController::check_config_reg(uint32_t addr, const char *access) {
	uint32_t offset = addr - 0xC200000;
	for (const GPUConfigRegister &reg : GPU_CONFIG_REGISTERS) {
		if (reg.offset <= offset && offset < reg.offset + reg.count * 4) {
			return;
		}
	}
	if (warned_config.insert(offset).second) {
		Logger::warning("Unknown gpu config register %s: 0x%X (logged once)", access, addr);
	}
}


GPUController::GPUController(PhysicalMemory *physmem, EmulatedClock *clock, TimeSync *time_sync, const std::string &backend) :
	dc0("TV"),
	dc1("DRC"),
	cp(physmem, clock, time_sync, &tiling, backend),
	dma(physmem),
	hdp(physmem, &tiling),
	uvd(physmem)
{
	this->physmem = physmem;
	this->clock = clock;
}

// The command processor thread uses the other members (lock, tiling, hdp):
// stop it before they are destroyed
GPUController::~GPUController() {
	cp.shutdown();
}

void GPUController::reset() {
	uvd.reset();

	std::lock_guard<std::recursive_mutex> pm4_guard(cp.pm4_lock);
	std::lock_guard<std::recursive_mutex> guard(lock);

	memset(rlc_ucode_data, 0, sizeof(rlc_ucode_data));
	memset(scratch, 0, sizeof(scratch));
	
	scratch_umsk = 0;
	scratch_addr = 0;

	ih_rb_cntl = 0;
	ih_rb_base = 0;
	ih_rb_rptr = 0;
	ih_rb_wptr = 0;
	ih_rb_wptr_addr = 0;
	ih_rb_wptr_addr_hi = 0;
	ih_cntl = 0;
	ih_overflow = false;
	ih_wrapped = false;
	ih_dropped = 0;

	next_vsync = VSYNC_TICKS;
	next_cp_poll = 0;

	rlc_ucode_addr = 0;
	
	gb_tiling_config = 0;
	tiling.reset();
	cc_rb_backend_disable = 0;
	warned_config.clear();
	
	dc0.reset();
	dc1.reset();
	cp.reset();
	dma.reset();
	hdp.reset();
	
	publish_view();
}

// Called with lock held
void GPUController::publish_view() {
	std::lock_guard<std::mutex> guard(view_lock);
	views[0] = dc0.view();
	views[1] = dc1.view();
	view_tiling = tiling;
}

// Interrupt handler ring buffer (IH)
//
// tcl.rpl (retail, IH::init / IH::wake / IH::getWrPtr / IH::readEntry /
// IH::setRdPtr) sets the ring up like this:
//   IH_RB_CNTL  = (log2(size in dwords) << 1) | 0x1C0, later |= 1 (enable)
//   IH_RB_BASE  = physical ring address >> 8
//   IH_RB_WPTR_ADDR_LO = physical address of a 4 byte write pointer copy
//   IH_RB_RPTR  = read pointer in bytes (written by the driver)
//   IH_CNTL     = 0x01080004, later |= 1
// The driver reads the write pointer only from the write back copy in memory
// (byte offset >> 2 = dword index) and wraps its own read index with the ring
// size. The ring is 0x10000 bytes (2^14 dwords). The bit meanings below follow
// the R6xx IH_RB_CNTL layout (enable = bit 0, size = bits 1-5, write back
// enable = bit 8, overflow flag = bit 0 of the write pointer).
//
// Each entry is 16 bytes: source id, source data, 0, 0.

uint32_t GPUController::ih_ring_size() {
	return 4u << ((ih_rb_cntl >> 1) & 0x1F);
}

void GPUController::trigger_irq(uint32_t type, uint32_t data1, uint32_t data2, uint32_t data3) {
	if (!(ih_rb_cntl & 1) || !ih_rb_wptr_addr) {
		ih_dropped++;
		return;
	}

	uint32_t size = ih_ring_size();
	uint32_t pos = ih_rb_wptr & (size - 1);
	uint32_t next = (pos + 16) & (size - 1);
	if (next == (ih_rb_rptr & (size - 1))) {
		// The ring is full: drop the entry instead of overwriting
		// unread entries, like the hardware does.
		if (!ih_overflow) {
			Logger::warning("IH ring overflow (size 0x%X, rptr 0x%X), dropping interrupts", size, ih_rb_rptr);
		}
		ih_overflow = true;
		ih_dropped++;
		return;
	}

	physmem->write<uint32_t>(ih_rb_base + pos, type);
	physmem->write<uint32_t>(ih_rb_base + pos + 4, data1);
	physmem->write<uint32_t>(ih_rb_base + pos + 8, data2);
	physmem->write<uint32_t>(ih_rb_base + pos + 12, data3);

	if (next < pos && !ih_wrapped) {
		Logger::info("IH ring wrapped for the first time (size 0x%X)", size);
		ih_wrapped = true;
	}
	ih_rb_wptr = next;
	if (ih_rb_cntl & 0x100) {
		physmem->write<uint32_t>(ih_rb_wptr_addr, ih_rb_wptr | (ih_overflow ? 1 : 0));
	}
}

void GPUController::update() {
	std::lock_guard<std::recursive_mutex> guard(lock);

	if (clock->now() >= next_vsync) {
		if (dc0.crtc_interrupt_control & 0x01000000) trigger_irq(2, 3, 0, 0);
		if (dc1.crtc_interrupt_control & 0x01000000) trigger_irq(6, 3, 0, 0);
		next_vsync += VSYNC_TICKS;
	}

	if (dma.check_interrupts()) {
		trigger_irq(0xE0, 0, 0, 0);
	}
	// A stalled packet waits for memory or a register that the CPU or
	// another engine writes. The hardware polls (WAIT_REG_MEM has a poll
	// interval); here the thread retries every CP_POLL_TICKS [V], waking it
	// at every update would cost more host time than the polling saves.
	if (cp.stalled() && clock->now() >= next_cp_poll) {
		cp.kick();
		next_cp_poll = clock->now() + CP_POLL_TICKS;
	}
	if (cp.check_interrupts()) {
		trigger_irq(0xB5, 0, 0, 0);
	}
	// Source of the UVD trap [RE: uvd.rpl registers its handler for 0x7C]
	if (uvd.check_interrupts()) {
		trigger_irq(0x7C, 0, 0, 0);
	}
}

bool GPUController::check_interrupts() {
	std::lock_guard<std::recursive_mutex> guard(lock);
	if (!(ih_rb_cntl & 1) || !ih_rb_wptr_addr) return false;
	uint32_t mask = ih_ring_size() - 1;
	return (ih_rb_wptr & mask) != (ih_rb_rptr & mask);
}

// Registers whose access needs the PM4 state, so cp.pm4_lock (taken before
// lock): the register file (context and config registers), the tiling the
// renderer uses, the soft reset and a write of the ring read pointer.
// Everything else does not wait while the command processor thread draws.
bool GPUController::uses_pm4(uint32_t addr, bool write) {
	switch (addr) {
		case GPU_GRBM_SOFT_RESET:
		case GPU_GB_TILING_CONFIG:
			return true;
		case GPU_WAIT_UNTIL:
		case GPU_SCRATCH_UMSK:
		case GPU_SCRATCH_ADDR:
		case GPU_CC_RB_BACKEND_DISABLE:
			return false;
		// Writes of the ring setup and the micro engine halt wait for the
		// commands that run (rarely written); reads see the atomics
		case CPController::CP_RB_BASE:
		case CPController::CP_RB_CNTL:
		case CPController::CP_RB_RPTR_ADDR:
		case CPController::CP_ME_CNTL:
			return write;
		case CPController::CP_RB_WPTR:
			return write && (cp.read(CPController::CP_RB_CNTL) & CPController::RB_RPTR_WR_ENA) != 0;
	}
	if (GPU_SCRATCH_START <= addr && addr < GPU_SCRATCH_END) return false;
	if (GPU_CONTEXT_START <= addr && addr < GPU_CONTEXT_END) return true;
	if (GPU_CONFIG_START <= addr && addr < GPU_CONFIG_END) return true;
	return false;
}

uint32_t GPUController::read(uint32_t addr) {
	// Independent of the 3D engine, has its own synchronization
	if (UVDController::is_register(addr)) return uvd.read(addr);

	std::unique_lock<std::recursive_mutex> pm4_guard(cp.pm4_lock, std::defer_lock);
	if (uses_pm4(addr, false)) pm4_guard.lock();
	std::lock_guard<std::recursive_mutex> guard(lock);

	switch (addr) {
		case GPU_IH_RB_CNTL: return ih_rb_cntl;
		case GPU_IH_RB_BASE: return ih_rb_base >> 8;
		case GPU_IH_RB_RPTR: return ih_rb_rptr;
		case GPU_IH_RB_WPTR: return ih_rb_wptr | (ih_overflow ? 1 : 0);
		case GPU_IH_RB_WPTR_ADDR_HI: return ih_rb_wptr_addr_hi;
		case GPU_IH_RB_WPTR_ADDR_LO: return ih_rb_wptr_addr;
		case GPU_IH_CNTL: return ih_cntl;
		case GPU_IH_STATUS: return 5;
		
		case GPU_RLC_UCODE_DATA: {
			uint32_t result = rlc_ucode_data[rlc_ucode_addr++];
			rlc_ucode_addr %= 0x400;
			return result;
		}
		
		case GPU_SCRATCH_UMSK: return scratch_umsk;
		case GPU_SCRATCH_ADDR: return scratch_addr >> 8;
		
		case GPU_GB_TILING_CONFIG: return gb_tiling_config;
		case GPU_CC_RB_BACKEND_DISABLE: return cc_rb_backend_disable;
	}
	
	if (GPU_SCRATCH_START <= addr && addr < GPU_SCRATCH_END) {
		uint32_t index = (addr - GPU_SCRATCH_START) / 4;
		return scratch[index];
	}
	
	if (GPU_DC0_START <= addr && addr < GPU_DC1_END) {
		DCController *dc;
		uint32_t offset;
		dc_register(addr, &dc, &offset);
		return dc->read(offset);
	}
	if (GPU_CP_START <= addr && addr < GPU_CP_END) return cp.read(addr);
	if (GPU_DMA_START <= addr && addr < GPU_DMA_END) return dma.read(addr);
	if (GPU_HDP_START <= addr && addr < GPU_HDP_END) return hdp.read(addr);
	if (GPU_TILING_START <= addr && addr < GPU_TILING_END) return hdp.read(addr);
	if (addr == CPController::CP_ME_CNTL) return cp.read(addr);
	if (GPU_CONTEXT_START <= addr && addr < GPU_CONTEXT_END) return cp.stored_reg(addr - 0xC200000);
	if (GPU_CONFIG_START <= addr && addr < GPU_CONFIG_END) {
		check_config_reg(addr, "read");
		return cp.stored_reg(addr - 0xC200000);
	}

	Logger::warning("Unknown gpu read: 0x%X", addr);
	return 0;
}

void GPUController::write(uint32_t addr, uint32_t value) {
	write_register(addr, value);
	if (addr == CPController::CP_RB_WPTR) {
		cp.wait_fetched(); // without the locks
	}
}

void GPUController::write_register(uint32_t addr, uint32_t value) {
	if (UVDController::is_register(addr)) {
		uvd.write(addr, value);
		return;
	}

	std::unique_lock<std::recursive_mutex> pm4_guard(cp.pm4_lock, std::defer_lock);
	if (uses_pm4(addr, true)) pm4_guard.lock();
	std::lock_guard<std::recursive_mutex> guard(lock);

	if (addr == GPU_IH_RB_BASE) {
		ih_rb_base = value << 8;
		Logger::info("IH_RB_BASE = 0x%08X", ih_rb_base);
	}
	else if (addr == GPU_IH_RB_RPTR) {
		ih_rb_rptr = value;
		if (ih_overflow && (ih_rb_wptr & (ih_ring_size() - 1)) == (value & (ih_ring_size() - 1))) {
			ih_overflow = false;
		}
	}
	else if (addr == GPU_IH_RB_WPTR) {
		ih_rb_wptr = value & ~3;
		ih_overflow = false;
	}
	else if (addr == GPU_IH_RB_WPTR_ADDR_HI) ih_rb_wptr_addr_hi = value;
	else if (addr == GPU_IH_RB_WPTR_ADDR_LO) {
		ih_rb_wptr_addr = value & ~3;
		Logger::info("IH_RB_WPTR_ADDR_LO = 0x%08X", value);
	}
	else if (addr == GPU_IH_RB_CNTL) {
		ih_rb_cntl = value;
		Logger::info("IH_RB_CNTL = 0x%08X (ring size 0x%X)", value, ih_ring_size());
	}
	else if (addr == GPU_IH_CNTL) {
		ih_cntl = value;
		Logger::info("IH_CNTL = 0x%08X", value);
	}

	else if (addr == GPU_RLC_UCODE_ADDR) rlc_ucode_addr = value % 0x400;
	else if (addr == GPU_RLC_UCODE_DATA) {
		rlc_ucode_data[rlc_ucode_addr++] = value;
		rlc_ucode_addr %= 0x400;
	}
	
	else if (addr == GPU_GRBM_SOFT_RESET) {
		if (value & 1) {
			cp.reset();
		}
	}
	
	else if (addr == GPU_WAIT_UNTIL) {}
	
	else if (addr == GPU_SCRATCH_UMSK) scratch_umsk = value;
	else if (addr == GPU_SCRATCH_ADDR) scratch_addr = value << 8;
	
	else if (addr == GPU_GB_TILING_CONFIG) {
		gb_tiling_config = value;
		tiling.set_config(value);
		publish_view();
	}
	else if (addr == GPU_CC_RB_BACKEND_DISABLE) cc_rb_backend_disable = value;
	
	else if (GPU_SCRATCH_START <= addr && addr < GPU_SCRATCH_END) {
		uint32_t index = (addr - GPU_SCRATCH_START) / 4;
		scratch[index] = value;
		if (scratch_umsk & (1 << index)) {
			physmem->write<uint32_t>(scratch_addr + index * 4, value);
		}
	}
	
	else if (GPU_DC0_START <= addr && addr < GPU_DC1_END) {
		DCController *dc;
		uint32_t offset;
		dc_register(addr, &dc, &offset);
		dc->write(offset, value);
		publish_view();
	}
	else if (GPU_CP_START <= addr && addr < GPU_CP_END) cp.write(addr, value);
	else if (GPU_DMA_START <= addr && addr < GPU_DMA_END) dma.write(addr, value);
	else if (GPU_HDP_START <= addr && addr < GPU_HDP_END) hdp.write(addr, value);
	else if (GPU_TILING_START <= addr && addr < GPU_TILING_END) hdp.write(addr, value);
	else if (addr == CPController::CP_ME_CNTL) cp.write(addr, value);
	else if (GPU_CONTEXT_START <= addr && addr < GPU_CONTEXT_END) cp.store_reg(addr - 0xC200000, value);
	else if (GPU_CONFIG_START <= addr && addr < GPU_CONFIG_END) {
		check_config_reg(addr, "write");
		cp.store_reg(addr - 0xC200000, value);
	}
	
	else {
		Logger::warning("Unknown gpu write: 0x%X (0x%08X)", addr, value);
	}
}


// The address high registers sit in the other DC's range: rv770d.h has
// D1GRPH_PRIMARY_SURFACE_ADDRESS_HIGH at 0x6914, D2 at 0x6114 [R], and
// dc.rpl dc_set_buffer writes index ^ (dc << 9) for them (0x1A45 / 0x1A65)
// [RE: dc.rpl]. Offsets 0x114, 0x11C and 0x194 of a range
// therefore belong to the other display.
void GPUController::dc_register(uint32_t addr, DCController **dc, uint32_t *offset) {
	bool second = addr >= GPU_DC1_START;
	*offset = addr - (second ? GPU_DC1_START : GPU_DC0_START);
	if (
		*offset == DCController::D1GRPH_PRIMARY_SURFACE_ADDRESS_HIGH ||
		*offset == DCController::D1GRPH_SECONDARY_SURFACE_ADDRESS_HIGH ||
		*offset == DCController::D1OVL_SURFACE_ADDRESS_HIGH
	) {
		second = !second;
	}
	*dc = second ? &dc1 : &dc0;
}

DCController::View GPUController::scanout_view(int screen) {
	std::lock_guard<std::mutex> guard(view_lock);
	return views[screen == 0 ? 0 : 1];
}

void GPUController::log_draws(uint32_t count) {
	cp.log_draws(count);
}

GPUTiling GPUController::tiling_info() {
	std::lock_guard<std::mutex> guard(view_lock);
	return view_tiling;
}
