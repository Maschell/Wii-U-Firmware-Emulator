
#pragma once

#include "cpu/xtensa.h"
#include "hardware/uvdh264.h"

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

#include <cstdint>


class PhysicalMemory;


// Unified Video Decoder (UVD) of the GPU. A microcontroller (VCPU, Xtensa)
// runs the firmware uvdfirm.bin that uvd.rpl loads into memory. The PPC sends
// commands through a ring buffer whose packets write UVD registers; the
// firmware parses slice and macroblock syntax and drives the decoder blocks
// (UVDH264Decoder) through registers and command queues.
//
// The registers are at 0x0C200000 + offset for the PPC and at 0x9FFC0000 +
// offset for the VCPU. The names are those of the Linux radeon and amdgpu
// drivers [R]; what they do here is known from uvd.rpl and the firmware [RE].
class UVDController : private XtensaBus {
public:
	enum Register {
		// GPU registers that belong to the UVD
		SRBM_STATUS = 0xC200E50,
		SRBM_SOFT_RESET = 0xC200E60,
		CLOCK_CONTROL = 0xC205594, // name unknown, uvd.rpl clears it

		UVD_START = 0xC20E000,
		UVD_END = 0xC210000,

		VCPU_CMD = 0xC20EF0C,
		VCPU_DATA0 = 0xC20EF10,
		VCPU_DATA1 = 0xC20EF14,
		ENGINE_CNTL = 0xC20EF18,
		NO_OP = 0xC20EFFC,
		RB_ARB_CTRL = 0xC20F480,
		SYS_INT_STATUS = 0xC20F514,
		SYS_INT_ACK = 0xC20F518,
		LMI_CTRL2 = 0xC20F574,
		LMI_ADDR_EXT = 0xC20F594,
		LMI_STATUS = 0xC20F59C,
		TRAP_ACK = 0xC20F5FC,
		VCPU_CACHE_OFFSET0 = 0xC20F608,
		VCPU_CACHE_SIZE0 = 0xC20F60C,
		VCPU_WINDOW0 = 0xC20F650,
		VCPU_WINDOW1 = 0xC20F658,
		SOFT_RESET = 0xC20F680,
		RBC_IB_BASE = 0xC20F684,
		RBC_IB_SIZE = 0xC20F688,
		RBC_RB_BASE = 0xC20F68C,
		RBC_RB_RPTR = 0xC20F690,
		RBC_RB_WPTR = 0xC20F694,
		RBC_RB_CNTL = 0xC20F6A4,
		ENGINE_DONE = 0xC20F6B8,
		STATUS = 0xC20F6BC,
		CMD_DONE = 0xC20F724
	};

	UVDController(PhysicalMemory *physmem);
	~UVDController();

	void reset();

	static bool is_register(uint32_t addr);
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);

	// The firmware raised a trap interrupt since the last call
	bool check_interrupts();

private:
	enum {
		SRBM_RESET_UVD = 1 << 18,
		RESET_VCPU = 1 << 3,
		RB_HALT = 1 << 5,
		CMD_FROM_RING = 1u << 31,
		STATUS_READY = 1 << 1,
		STATUS_BUSY = 1 << 2,
		SYS_INT_ENGINE = 1 << 17
	};

	enum VCPUInterrupt {
		INT_COMMAND = 7,
		INT_ENGINE = 8
	};

	static const uint32_t REGISTER_BASE = 0xC200000;
	static const uint32_t REGISTER_SIZE = 0x10000;
	static const uint32_t VCPU_REGISTERS = 0x9FFC0000;
	static const uint32_t VCPU_RESET_PC = 0x60000180;
	static const int BATCH = 10000; // instructions between two looks at the ring

	std::atomic<uint32_t> &reg(uint32_t addr) { return regs[(addr & 0xFFFF) / 4]; }

	void thread_func();
	void start_vcpu();
	void stop_vcpu();
	void wake_vcpu();

	void process_ring();
	bool fetch_ring(uint32_t *value, bool *from_ring);
	void write_packet(uint32_t addr, uint32_t value, bool from_ring);

	uint32_t memory_address(uint32_t addr);
	uint32_t read_register(uint32_t offset);
	void write_register(uint32_t offset, uint32_t value);

	uint32_t xtensaRead(uint32_t addr, int size) override;
	void xtensaWrite(uint32_t addr, uint32_t value, int size) override;
	bool xtensaInputReady() override;
	uint32_t xtensaInputPop() override;
	bool xtensaOutputReady(int queue) override;
	void xtensaOutputPush(int queue, uint32_t value) override;

	PhysicalMemory *physmem;
	XtensaCore core;
	UVDH264Decoder decoder;

	// Registers of the whole range. The PPC and the VCPU thread share them.
	std::atomic<uint32_t> regs[REGISTER_SIZE / 4];
	std::atomic<bool> trap;

	// VCPU thread only
	uint32_t cache_base[3];
	uint32_t cache_size[3];
	uint32_t ib_addr;
	uint32_t ib_left; // dwords
	uint32_t packet_reg;
	uint32_t packet_left; // dwords
	bool command_pending; // until the firmware writes CMD_DONE
	bool engine_pending; // until the firmware writes ENGINE_DONE
	bool idle;
	bool stall_logged;

	std::thread thread;
	std::mutex wake_lock;
	std::condition_variable wake;
	std::condition_variable parked;
	bool stop;
	bool work;
	bool running; // the thread executes instructions
	std::atomic<bool> enabled; // the VCPU is out of reset
	bool restart;
};
