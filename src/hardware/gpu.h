
#pragma once

#include "hardware/gputiling.h"
#include "hardware/gpubackend.h"
#include "hardware/gpustreamout.h"
#include "hardware/uvd.h"

#include <memory>
#include <string>
#include <vector>
#include <deque>
#include <functional>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <atomic>
#include <unordered_set>

#include <cstdint>


class PhysicalMemory;
class EmulatedClock;
class TimeSync;


// Display controller
class DCController {
public:
	enum Register {
		D1CRTC_FORCE_COUNT_NOW_CNTL = 0x70,
		D1CRTC_STATUS = 0x9C,
		D1CRTC_INTERRUPT_CONTROL = 0xDC,

		// Deep flip queue
		D1GRPH_ENABLE = 0x100,
		D1GRPH_CONTROL = 0x104,
		// radeon D1GRPH_SWAP_CNTL 0x610C [R]; read-modify-written by the
		// system, meaning not checked
		D1GRPH_SWAP_CNTL = 0x10C,
		D1GRPH_PRIMARY_SURFACE_ADDRESS = 0x110,
		// rv770d.h: D1GRPH_PRIMARY_SURFACE_ADDRESS_HIGH 0x6914, D2 0x6114 [R]:
		// offset 0x114 in the range of the other DC (GPUController::
		// dc_register). OSScreen writes 0 here before each flip
		// [RE: osscreen.md]
		D1GRPH_PRIMARY_SURFACE_ADDRESS_HIGH = 0x114,
		D1GRPH_SECONDARY_SURFACE_ADDRESS = 0x118,
		// 0x691C / 0x611C, other DC like the primary [R], dc_set_buffer
		// 0x1A47 [RE]
		D1GRPH_SECONDARY_SURFACE_ADDRESS_HIGH = 0x11C,
		// [R] WiiUPluginLoaderBackend source/utils/dc.h (0x1848, 0x184D, 0x184E)
		D1GRPH_PITCH = 0x120,
		D1GRPH_X_END = 0x134,
		D1GRPH_Y_END = 0x138,
		// radeon D1GRPH_UPDATE [R]: dc.rpl dc_grph_wait_update polls bit 0
		// (update pending) until it is clear [RE]
		D1GRPH_UPDATE = 0x144,
		D1GRPH_DFQ_CONTROL = 0x150,
		D1GRPH_DFQ_STATUS = 0x154,

		// Overlay. Layout of the writes in dc.rpl dc_cfg_overlay (020039c4,
		// index 0x1860 + n) [RE], names after radeon
		// r600 D1OVL_* [R]
		D1OVL_ENABLE = 0x180,
		D1OVL_CONTROL1 = 0x184, // same fields as D1GRPH_CONTROL [RE]
		D1OVL_CONTROL2 = 0x188,
		D1OVL_SURFACE_ADDRESS = 0x190,
		// 0x6994 / 0x6194, in the range of the other DC like
		// D1GRPH_PRIMARY_SURFACE_ADDRESS_HIGH [R], dc_set_buffer 0x1A65 [RE]
		D1OVL_SURFACE_ADDRESS_HIGH = 0x194,
		D1OVL_PITCH = 0x198, // [R] dc.h 0x1866
		D1OVL_SURFACE_OFFSET_X = 0x19C,
		D1OVL_SURFACE_OFFSET_Y = 0x1A0,
		D1OVL_START = 0x1A4,
		D1OVL_END = 0x1A8, // width << 16 | height [RE]
		// Bit 16 lock, bit 0 pending: dc_ovl_wait_update polls bit 0 [RE]
		D1OVL_UPDATE = 0x1AC,
		// dc_cfg_overlay writes the control twice and waits for status bit 8,
		// then writes the status: same handshake as D1GRPH_DFQ_* [RE]
		D1OVL_DFQ_CONTROL = 0x1B4,
		D1OVL_DFQ_STATUS = 0x1B8,

		// Blending of the two planes. dc_gfx_set_alpha writes the graphics
		// alpha A to 0x304 and 255 - A to 0x308, dc_cfg_overlay writes 2 to
		// 0x30C [RE]. The names are ours [V]: radeon only has D1OVL_ALPHA and
		// D1OVL_ALPHA_CONTROL, at other offsets.
		D1GRPH_ALPHA = 0x304,
		D1OVL_ALPHA = 0x308,
		D1OVL_ALPHA_CONTROL = 0x30C,

		// radeon D1MODE_VIEWPORT_START / _SIZE 0x6580 / 0x6584 [R]:
		// x << 16 | y and width << 16 | height of the part of the planes
		// that is scanned out (dc_setup_viewport, dc_scale_apply_scaling
		// [RE]). With TV decimation GX2 renders 640x360 into the 1280x720
		// planes and the scaler enlarges it (gx2 SetTVBuffer [RE])
		D1MODE_VIEWPORT_START = 0x580,
		D1MODE_VIEWPORT_SIZE = 0x584,

		DC_LUT_PWL_DATA = 0x490,
		DC_LUT_AUTOFILL = 0x4A0
	};

	// Primary graphics surface that is scanned out: the part at x, y with
	// width x height (the viewport)
	struct Surface {
		uint32_t address;
		uint32_t x;
		uint32_t y;
		uint32_t pitch; // in pixels
		uint32_t width;
		uint32_t height;
		uint32_t control; // D1GRPH_CONTROL / D1OVL_CONTROL1
		bool enabled;
	};

	// Both planes of a display and how they are blended
	struct View {
		Surface graphics;
		Surface overlay;
		uint32_t graphics_alpha; // D1GRPH_ALPHA
		uint32_t overlay_alpha; // D1OVL_ALPHA
		uint32_t alpha_control; // D1OVL_ALPHA_CONTROL
	};
	
	DCController(const char *name);

	void reset();

	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);

	Surface surface();
	Surface overlay();
	View view();

	uint32_t crtc_interrupt_control;

	const char *name;

private:
	uint32_t grph_enable;
	uint32_t grph_control;
	uint32_t grph_swap_cntl;
	uint32_t grph_primary_surface_addr;
	uint32_t grph_primary_surface_addr_high;
	uint32_t grph_secondary_surface_addr;
	uint32_t grph_secondary_surface_addr_high;
	uint32_t grph_dfq_status;
	uint32_t grph_pitch;
	uint32_t grph_x_end;
	uint32_t grph_y_end;
	uint32_t grph_update;
	uint32_t grph_alpha;

	uint32_t ovl_enable;
	uint32_t ovl_control1;
	uint32_t ovl_control2;
	uint32_t ovl_surface_addr;
	uint32_t ovl_surface_addr_high;
	uint32_t ovl_pitch;
	uint32_t ovl_offset_x;
	uint32_t ovl_offset_y;
	uint32_t ovl_start;
	uint32_t ovl_end;
	uint32_t ovl_update;
	uint32_t ovl_dfq_status;
	uint32_t ovl_alpha;
	uint32_t ovl_alpha_control;

	uint32_t viewport_start;
	uint32_t viewport_size;

	uint32_t lut_autofill;
};


// PM4 command processor (micro engine + prefetch parser). Draw packets are
// executed by the selected backend (GPUBackend).
//
// Packets are executed in order. Indirect buffers are kept on a stack instead
// of being run recursively, so that a packet that has to wait (WAIT_REG_MEM,
// MEM_SEMAPHORE wait) can stall the whole command stream and be retried later,
// like the hardware does. It runs on the command processor thread
// (CPController).
//
// GPU registers set by packets are kept in a local register file, which the
// renderer reads. Packet accesses to the config register space (offset <
// 0x28000) go through the MMIO registers instead, because some of them have
// side effects (scratch registers, WAIT_UNTIL, ...). The MMIO handler stores
// the plain config registers back into the register file (store_reg), so
// packets, the renderer and the CPU all see the same value. Direct MMIO
// accesses of the CPU to the context and constant registers (offset >=
// 0x28000) use the register file as well.
class PM4Processor {
public:
	PM4Processor(PhysicalMemory *physmem, EmulatedClock *clock, const GPUTiling *tiling, const std::string &backend);

	void reset();

	// Register file access without side effects, for MMIO accesses to the
	// plain config registers and to the context / constant registers
	uint32_t stored_reg(uint32_t offset);
	void store_reg(uint32_t offset, uint32_t value);

	// Feeds one dword of the ring buffer. Only call it when run() returned
	// true.
	void process(uint32_t value);

	// Runs pending indirect buffers and retries a stalled packet. Returns
	// true when the processor is ready for the next ring buffer dword.
	bool run();

	bool busy();
	bool check_interrupts();

	void log_draws(uint32_t count) { renderer->log_draws(count); }

	// Called when the ring buffer is empty: rendering results go to memory
	// when the draws are done
	void idle() { renderer->fence(nullptr); }

	// Calls done when emulated memory reflects every draw so far
	void finish(const std::function<void()> &done) { renderer->fence(done); }

	// Finishes the fences whose draws are done. draws_done is called from
	// another thread when there are some.
	void poll() { renderer->poll(); }
	void set_draws_done(const std::function<void()> &callback) { renderer->draws_done = callback; }

	// Stops the renderer, nothing may be processed after it
	void shutdown() { renderer.reset(); }

	// Called at the start of every draw (CPController)
	std::function<void()> draw_started;

private:
	enum Opcode {
		PM4_NOP = 0x10,
		PM4_INDIRECT_BUFFER_END = 0x17,
		PM4_SET_PREDICATION = 0x20,
		PM4_REG_RMW = 0x21,
		PM4_COND_EXEC = 0x22,
		PM4_PRED_EXEC = 0x23,
		PM4_START_3D_CMDBUF = 0x24,
		PM4_INDEX_BASE = 0x26,
		PM4_DRAW_INDEX_2 = 0x27,
		PM4_CONTEXT_CONTROL = 0x28,
		PM4_DRAW_INDEX_OFFSET = 0x29,
		PM4_INDEX_TYPE = 0x2A,
		PM4_DRAW_INDEX = 0x2B,
		PM4_DRAW_INDEX_AUTO = 0x2D,
		PM4_DRAW_INDEX_IMMD = 0x2E,
		PM4_NUM_INSTANCES = 0x2F,
		PM4_DRAW_INDEX_MULTI_AUTO = 0x30,
		PM4_INDIRECT_BUFFER_PRIV = 0x32,
		PM4_STRMOUT_BUFFER_UPDATE = 0x34,
		PM4_DRAW_INDEX_OFFSET_2 = 0x35,
		PM4_DRAW_INDEX_MULTI_ELEMENT = 0x36,
		PM4_MEM_SEMAPHORE = 0x39,
		PM4_COPY_DW = 0x3B,
		PM4_WAIT_REG_MEM = 0x3C,
		PM4_MEM_WRITE = 0x3D,
		PM4_INDIRECT_BUFFER = 0x3F,
		PM4_PFP_SYNC_ME = 0x42,
		PM4_SURFACE_SYNC = 0x43,
		PM4_ME_INITIALIZE = 0x44,
		PM4_EVENT_WRITE = 0x46,
		PM4_EVENT_WRITE_EOP = 0x47,
		PM4_LOAD_CONFIG_REG = 0x60,
		PM4_LOAD_CONTEXT_REG = 0x61,
		PM4_LOAD_ALU_CONST = 0x62,
		PM4_LOAD_BOOL_CONST = 0x63,
		PM4_LOAD_LOOP_CONST = 0x64,
		PM4_LOAD_RESOURCE = 0x65,
		PM4_LOAD_SAMPLER = 0x66,
		PM4_LOAD_CTL_CONST = 0x67,
		PM4_SET_CONFIG_REG = 0x68,
		PM4_SET_CONTEXT_REG = 0x69,
		PM4_SET_ALU_CONST = 0x6A,
		PM4_SET_BOOL_CONST = 0x6B,
		PM4_SET_LOOP_CONST = 0x6C,
		PM4_SET_RESOURCE = 0x6D,
		PM4_SET_SAMPLER = 0x6E,
		PM4_SET_CTL_CONST = 0x6F,
		PM4_STRMOUT_BASE_UPDATE = 0x72,
		PM4_SURFACE_BASE_UPDATE = 0x73,
		PM4_SET_ALL_CONTEXTS = 0x74
	};

	// Register classes of the SET_* / LOAD_* packets. The index is the bit in
	// the LOAD_CONTROL / SHADOW_ENABLE masks of CONTEXT_CONTROL.
	enum RegClass {
		CLASS_CONFIG,
		CLASS_CONTEXT,
		CLASS_ALU_CONST,
		CLASS_BOOL_CONST,
		CLASS_LOOP_CONST,
		CLASS_RESOURCE,
		CLASS_SAMPLER,
		CLASS_CTL_CONST,
		CLASS_COUNT
	};

	enum State {
		STATE_NEXT,
		STATE_ARGUMENTS,
		STATE_STALLED
	};

	struct Parser {
		State state;
		std::vector<uint32_t> args;
		uint32_t argnum;
		uint32_t skip; // dwords to drop (COND_EXEC)

		void reset();
	};

	struct IndirectBuffer {
		uint32_t addr;
		uint32_t size;
		uint32_t pos;
		Parser parser;
	};

	void feed(Parser &parser, uint32_t value);
	bool execute(Parser &parser); // false: the packet has to wait

	static bool accesses_memory(int opcode);
	static bool register_wait(const std::vector<uint32_t> &args);
	void call_ib(uint32_t addr, uint32_t size);
	void draw(uint32_t count, bool indexed, uint32_t index_addr, const uint32_t *immediate);
	void set_regs(RegClass cls, uint32_t index, const uint32_t *values, size_t count);
	void load_regs(RegClass cls, const std::vector<uint32_t> &args);
	uint32_t get_reg(uint32_t offset);
	void set_reg(uint32_t offset, uint32_t value);

	// Memory access with the endian swap mode of the packet (address bits
	// 1-0): 0 = none (little endian), 1 = 8in16, 2 = 8in32, 3 = 8in64.
	uint32_t read32(uint32_t addr, int swap);
	void write32(uint32_t addr, uint32_t value, int swap);
	uint64_t read64(uint32_t addr, int swap);
	void write64(uint32_t addr, uint64_t value, int swap);
	uint64_t gpu_clock();

	void warn_once(uint32_t key, const char *message);
	void log_write(uint32_t addr, int size, uint64_t value, int swap);
	int cur_opcode;

	PhysicalMemory *physmem;
	EmulatedClock *clock;

	Parser ring;
	std::deque<IndirectBuffer> ibs;

	std::vector<uint32_t> regs;
	uint32_t load_control;
	uint32_t shadow_enable;
	uint32_t shadow_base[CLASS_COUNT];
	GPUStreamOut streamout;

	// SET_PREDICATION: operation (0 = off, 1 = zpass, 2 = primcount), flags
	// (HINT 12, PREDICATE 8) and the address of the query results
	uint32_t pred_op;
	uint32_t pred_flags;
	uint32_t pred_addr;
	bool predicated_out(uint32_t header);

	std::unique_ptr<GPUBackend> renderer;
	uint32_t index_base;
	uint32_t index_type; // INDEX_TYPE packet: type (1-0), swap mode (3-2)
	uint32_t num_instances;

	std::unordered_set<uint32_t> warned;

	// End of pipe interrupts not yet raised: incremented by the command
	// processor thread, taken by GPUController::update on the ARM thread
	std::atomic<uint32_t> retired;
};


// Command processor
class CPController {
public:
	// Bits of CP_RB_CNTL besides the ring size (bits 0-5) [R: R6xx/R7xx
	// register reference, Linux r600d.h]
	static const uint32_t RB_NO_UPDATE = 1 << 27; // no read pointer writeback
	static const uint32_t RB_RPTR_WR_ENA = 1u << 31; // CP_RB_RPTR_WR sets the read pointer

	// CP_ME_CNTL [R: Linux r600d.h]: the kernel halts the micro engine (and
	// the prefetch parser, bit 26) while it loads the microcode
	static const uint32_t ME_CNTL_ME_HALT = 1 << 28;

	// CP_INT_CNTL: bit (0xCF - source id) enables the IH source ids 0xB0-0xBC
	// [RE: tcl TCLIHEnableInterrupt, debug 0200cd38]; TCLWaitTimestamp sets
	// bit 26 only while it waits for a retire timestamp and clears it again
	// [RE: tcl debug 0200e0ac]. Bit names [R: Linux r600d.h].
	static const uint32_t TIME_STAMP_INT_ENABLE = 1 << 26; // IH source 0xB5 (EOP)

	enum Register  {
		// In the config register space
		CP_ME_CNTL = 0xC2086D8,

		// Ring buffer
		CP_RB_BASE = 0xC20C100,
		CP_RB_CNTL = 0xC20C104,
		CP_RB_RPTR_ADDR = 0xC20C10C,
		CP_RB_RPTR = 0xC20C110,
		CP_RB_WPTR = 0xC20C114,
		CP_RB_WPTR_DELAY = 0xC20C118,
		CP_RB_RPTR_WR = 0xC20C11C,
		CP_INT_CNTL = 0xC20C124,
		
		// Prefetch parser
		CP_PFP_UCODE_ADDR = 0xC20C150,
		CP_PFP_UCODE_DATA = 0xC20C154,
		
		// Micro engine
		CP_ME_RAM_WADDR = 0xC20C15C,
		CP_ME_RAM_DATA = 0xC20C160
	};
	
	CPController(PhysicalMemory *physmem, EmulatedClock *clock, TimeSync *time_sync, const GPUTiling *tiling, const std::string &backend);
	~CPController();

	// Stops the command processor thread (GPUController destructor)
	void shutdown();
	
	// Call with pm4_lock held
	void reset();

	// Lets the command processor thread fetch from the ring buffer (and
	// retry a stalled packet)
	void kick();

	// The command stream waits for memory or a register (WAIT_REG_MEM,
	// MEM_SEMAPHORE): GPUController::update kicks the thread now and then
	bool stalled() { return waiting; }

	// Waits until the thread has executed the packets of the last kick up to
	// the first draw (or up to a packet that waits). Call it without
	// pm4_lock and GPUController::lock, the thread needs both.
	void wait_fetched();

	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);

	// MMIO access to the PM4 register file
	uint32_t stored_reg(uint32_t offset) { return pm4.stored_reg(offset); }
	void store_reg(uint32_t offset, uint32_t value) { pm4.store_reg(offset, value); }

	bool check_interrupts();

	void log_draws(uint32_t count) { pm4.log_draws(count); }

	// Held by the command processor thread while it executes packets, and by
	// every MMIO access that touches the PM4 state (register file, tiling,
	// soft reset). Lock order: pm4_lock before GPUController::lock, never
	// the other way round. Recursive because packets write config registers
	// through MMIO (PM4Processor::set_reg).
	std::recursive_mutex pm4_lock;

private:
	// Commands up to a write pointer that the ring got at an emulated time
	struct Submission {
		uint64_t id;
		uint32_t end; // CP_RB_WPTR
		uint64_t time; // time base ticks
	};

	// Emulated time that the GPU gets for a submission: the cores wait
	// (TimeSync) when they are further ahead of the oldest unfinished one.
	// 2^19 time base ticks = 8.4 ms, half a frame [V]: the emulator has no
	// model of the time a draw takes on the console.
	static const uint64_t SUBMISSION_TICKS = 0x80000;
	// The same for the ARM with --timing free: 12.7 ms, three quarters of a
	// frame [V, measured]. Close to a frame or longer, a program that waits for
	// the GPU while it draws has no time left before the next frame: the loader
	// thread of the Wii U Menu waits for a mutex while the main thread waits
	// for the GPU (thread snapshots) and hardly ran (ready after 112 s with
	// 25.3 ms). 100 ms led to GX2 resets with a slow GPU.
	static const uint64_t SUBMISSION_TICKS_FREE = 0xC0000;

	void process();
	void thread_func();

	void submit();
	void pass_submissions();
	void finish_submissions(uint64_t id);
	void set_stalled(bool value);
	void update_limit();
	uint64_t emulated_time();

	PhysicalMemory *physmem;
	EmulatedClock *clock;
	TimeSync *time_sync;

	PM4Processor pm4;

	// Submissions whose results are not in memory yet, oldest first (wake_lock)
	std::deque<Submission> submissions;
	uint64_t submission_id; // last one
	uint64_t passed_id; // last one whose packets are executed
	bool ring_stalled; // the GPU waits for the CPU or a device, or is halted

	// Command processor thread: it executes the ring buffer
	// while the PPC that wrote CP_RB_WPTR runs on. Started by the first kick.
	std::thread thread;
	std::mutex wake_lock;
	std::condition_variable wake;
	bool work;
	bool stop;
	bool fetching; // executes packets, no draw since the thread took the work
	bool drawing; // since the first draw until the ring is processed
	bool draws_done; // the renderer has fences to finish
	std::condition_variable fetched; // with wake_lock: fetching or drawing changed
	std::atomic<bool> waiting;
	std::atomic<uint32_t> resets; // incremented by reset (pm4_lock)
	
	// Written by MMIO accesses (GPUController::lock), read by the thread
	std::atomic<uint32_t> rb_base;
	std::atomic<uint32_t> rb_cntl;
	std::atomic<uint32_t> rb_rptr_addr;
	std::atomic<uint32_t> rb_rptr;
	std::atomic<uint32_t> rb_wptr;
	uint32_t rb_wptr_delay;
	uint32_t rb_rptr_wr;

	std::atomic<uint32_t> me_cntl;
	std::atomic<uint32_t> int_cntl;
	
	uint32_t pfp_ucode_addr;
	uint32_t pfp_ucode_data[0x350];
	
	uint32_t me_ram_addr;
	uint32_t me_ram_data[0x550];
};


class DMAProcessor {
public:
	DMAProcessor(PhysicalMemory *physmem);

	void reset();
	
	void process(uint32_t value);
	
	bool check_interrupts();
	
private:
	enum Opcode {
		DMA_PACKET_COPY = 3,
		DMA_PACKET_FENCE = 6,
		DMA_PACKET_TRAP = 7,
		DMA_PACKET_CONSTANT_FILL = 13,
		DMA_PACKET_NOP = 15
	};
	
	enum State {
		STATE_NEXT,
		STATE_ARGUMENTS
	};
	
	int get_arg_num(Opcode opcode);
	void execute();
	
	PhysicalMemory *physmem;
	
	State state;
	bool trap;
	
	uint32_t args[5];
	int argnum;
	int argidx;
};


class DMAController {
public:
	enum Register {
		DMA_RB_CNTL = 0xC20D000,
		DMA_RB_BASE = 0xC20D004,
		DMA_RB_RPTR = 0xC20D008,
		DMA_RB_WPTR = 0xC20D00C,
		DMA_RB_RPTR_ADDR_HI = 0xC20D01C,
		DMA_RB_RPTR_ADDR_LO = 0xC20D020,
		DMA_STATUS_REG = 0xC20D034
	};
	
	DMAController(PhysicalMemory *physmem);
	
	void reset();
	void process();
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
	bool check_interrupts();
	
private:
	PhysicalMemory *physmem;
	
	DMAProcessor processor;
	
	uint32_t rb_cntl;
	uint32_t rb_base;
	uint32_t rb_rptr;
	uint32_t rb_wptr;
	uint32_t rb_rptr_addr;
};


// Tiling aperture handles of the HDP. The CPU sees a surface linearly through
// a window of the aperture (physical 0xD0000000), the HDP translates each
// access into the tiled surface. Register meanings [RE tcl.rpl
// TCLAllocTilingAperture 0x0200D9FC (debug), called by gx2.rpl
// GX2AllocateTilingApertureEx 0x020610B4 with the AddrLib surface info]:
//
// HDP_MAP_BASE: offset of the window in the aperture >> 8
// HDP_MAP_END: offset of the last byte of the window >> 8 (TCL makes it
//   at least MAP_BASE + 1)
// HDP_INPUT_ADDR: physical address of the surface >> 8, with the pipe/bank
//   swizzle in bits 0-2 (GX2 XORs it into the address)
// HDP_CONFIG:
//    9 -  7: bytes per element: 0 = 1, 1 = 2, 2 = 4, 3 = 8, 4 = 16
//    6 -  5: endian swap (GX2 endian mode through a table that maps 0-3 to
//            0-3 in tcl.rpl debug and retail; GX2 maps mode 3 to 0)
//    4 -  1: tile mode (ARRAY_MODE)
// HDP_DIMENSIONS:
//   29 - 10: number of 8x8 element tiles of the surface - 1
//    9 -  0: pitch in 8 element tiles - 1
//
// TCL reads MAP_BASE back to free a window (TCLFreeTilingAperture
// 0x0200DD28).
class HDPHandle {
public:
	enum Register {
		HDP_MAP_BASE = 4,
		HDP_MAP_END = 8,
		HDP_INPUT_ADDR = 0xC,
		HDP_CONFIG = 0x10,
		HDP_DIMENSIONS = 0x14
	};
	
	void reset();
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
	// offset: offset in the aperture
	bool check(uint32_t offset);
	
	// Physical address of the byte at the given offset in the aperture, or
	// false if it lies outside of the surface
	bool translate(const GPUTiling *tiling, uint32_t offset, uint32_t *address);
	
	uint32_t bytes_per_element();
	uint32_t swap_mode();
	
private:
	uint32_t map_base;
	uint32_t map_end;
	uint32_t input_addr;
	uint32_t config;
	uint32_t dimensions;
};


// Host data path
class HDPController {
public:
	enum Register {
		HDP_HOST_PATH_CNTL = 0xC202C00,
		HDP_NONSURFACE_BASE = 0xC202C04,
		HDP_NONSURFACE_INFO = 0xC202C08,
		HDP_NONSURFACE_SIZE = 0xC202C0C,
		
		HDP_HANDLE_START = 0xC202C10,
		HDP_HANDLE_END = 0xC202F10,
		
		// TCL manages 0x20000000 bytes of aperture from 0xD0000000 [RE
		// tcl.rpl, HEAPF init after the handles are cleared]. Only the
		// first 32 MB are decoded here.
		HDP_TILING_START = 0xD0000000,
		HDP_TILING_END = 0xD2000000
	};
	
	HDPController(PhysicalMemory *physmem, const GPUTiling *tiling);
	
	void reset();
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
private:
	HDPHandle *find_handle(uint32_t offset);
	uint32_t swap(uint32_t value, uint32_t mode);
	void report_unmapped(const char *access, uint32_t addr);
	
	PhysicalMemory *physmem;
	const GPUTiling *tiling;
	
	HDPHandle handles[32];
	
	// An access outside of every window is reported only once: programs
	// access the aperture in tight loops, and a warning per access floods
	// the log under the GPU lock and starves the ARM thread.
	bool unmapped_reported;
};


class GPUController {
public:
	enum Register {
		// Interrupt handling
		GPU_IH_RB_CNTL = 0xC203E00,
		GPU_IH_RB_BASE = 0xC203E04,
		GPU_IH_RB_RPTR = 0xC203E08,
		GPU_IH_RB_WPTR = 0xC203E0C,
		GPU_IH_RB_WPTR_ADDR_HI = 0xC203E10,
		GPU_IH_RB_WPTR_ADDR_LO = 0xC203E14,
		GPU_IH_CNTL = 0xC203E18,
		GPU_IH_STATUS = 0xC203E20,
		
		// Run list controller
		GPU_RLC_UCODE_ADDR = 0xC203F2C,
		GPU_RLC_UCODE_DATA = 0xC203F30,
		
		GPU_GRBM_SOFT_RESET = 0xC208020,
		
		GPU_WAIT_UNTIL = 0xC208040,
		
		GPU_SCRATCH_UMSK = 0xC208540,
		GPU_SCRATCH_ADDR = 0xC208544,
		
		GPU_SCRATCH_START = 0xC208500,
		GPU_SCRATCH_END = 0xC208520,
		
		GPU_GB_TILING_CONFIG = 0xC2098F0,
		GPU_CC_RB_BACKEND_DISABLE = 0xC2098F4,

		// Register window of SET_CONFIG_REG [R: r600d.h
		// PACKET3_SET_CONFIG_REG_OFFSET / _END]
		GPU_CONFIG_START = 0xC208000,
		GPU_CONFIG_END = 0xC20AC00,

		// Context, ALU constant, resource, sampler, ... registers (PM4 register
		// file offsets 0x28000 - 0x3FFFF)
		GPU_CONTEXT_START = 0xC228000,
		GPU_CONTEXT_END = 0xC240000,

		GPU_HDP_START = 0xC202C00,
		GPU_HDP_END = 0xC203000,
		
		GPU_DC0_START = 0xC206000,
		GPU_DC0_END = 0xC206800,
		
		GPU_DC1_START = 0xC206800,
		GPU_DC1_END = 0xC207000,
		
		GPU_CP_START = 0xC20C000,
		GPU_CP_END = 0xC20C800,
		
		GPU_DMA_START = 0xC20D000,
		GPU_DMA_END = 0xC20D800,
		
		GPU_TILING_START = 0xD0000000,
		GPU_TILING_END = 0xD2000000
	};
	
	GPUController(PhysicalMemory *physmem, EmulatedClock *clock, TimeSync *time_sync, const std::string &backend);
	~GPUController();
	
	void reset();
	void update();
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
	bool check_interrupts();

	// Scanout planes of screen 0 (TV, DC0) or 1 (DRC, DC1)
	DCController::View scanout_view(int screen);

	// Surface addressing as set by GB_TILING_CONFIG
	GPUTiling tiling_info();

	// Logs the state and result of the next draws
	void log_draws(uint32_t count);

private:
	void trigger_irq(uint32_t type, uint32_t data1, uint32_t data2, uint32_t data3);
	void publish_view();
	void dc_register(uint32_t addr, DCController **dc, uint32_t *offset);
	void check_config_reg(uint32_t addr, const char *access);
	bool uses_pm4(uint32_t addr, bool write);
	void write_register(uint32_t addr, uint32_t value);

	PhysicalMemory *physmem;
	EmulatedClock *clock;
	
	DCController dc0;
	DCController dc1;
	CPController cp;
	DMAController dma;
	HDPController hdp;
	UVDController uvd;
	
	uint32_t ih_ring_size();

	// update() runs on the ARM thread, registers are accessed from the PPC
	// threads and the command processor thread. Recursive because PM4 type 0
	// packets write GPU registers through physical memory while the lock is
	// held. See CPController::pm4_lock for the lock order. Writes of the
	// lock-only paths to guest addresses (scratch writeback, DMA, IH ring,
	// HDP aperture) must not reach the context / config registers, which
	// take pm4_lock: a guest that points them there would deadlock [V].
	std::recursive_mutex lock;

	// Copy of the scanout surfaces and the tiling for the debugger (scanout
	// dumps, screenshots, live window), updated when their registers are
	// written. The readers take only view_lock: the PPC threads take lock
	// on every GPU register access and kept the main thread (status line,
	// scanout poll) waiting for seconds.
	std::mutex view_lock;
	DCController::View views[2] = {};
	GPUTiling view_tiling;

	uint32_t ih_rb_cntl;
	uint32_t ih_rb_base;
	uint32_t ih_rb_rptr;
	uint32_t ih_rb_wptr;
	uint32_t ih_rb_wptr_addr;
	uint32_t ih_rb_wptr_addr_hi;
	uint32_t ih_cntl;
	bool ih_overflow;
	bool ih_wrapped;
	uint64_t ih_dropped;

	uint64_t next_vsync; // emulated clock ticks
	uint64_t next_cp_poll; // emulated clock ticks

	uint32_t rlc_ucode_addr;
	uint32_t rlc_ucode_data[0x400];
	
	uint32_t scratch[8];
	uint32_t scratch_umsk;
	uint32_t scratch_addr;
	
	uint32_t gb_tiling_config;
	GPUTiling tiling;
	uint32_t cc_rb_backend_disable;

	std::unordered_set<uint32_t> warned_config;

};
