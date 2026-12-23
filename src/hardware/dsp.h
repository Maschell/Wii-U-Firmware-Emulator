
#pragma once

#include "cpu/dsp.h"

#include <cstdint>
#include <mutex>


class Emulator;


// Audio DMA from main memory to the audio interface. Both channels have the
// register layout of the GameCube AI DMA: start address (high, low), control
// (bit 15: enable, bits 0-14: length in 32 byte blocks) and the blocks that
// are left of the current buffer [RE: snd_core AIInitDMA, AIStartDMA,
// AIGetDMABytesLeft, AI2InitDMA]. When a buffer starts, the channel latches
// the start and length registers and raises its interrupt, so that the
// software can program the next buffer.
class AIDMAChannel {
public:
	void reset();
	bool update(); // true when a buffer starts

	uint16_t start_h;
	uint16_t start_l;
	uint16_t start_high; // address bits 29-31
	uint16_t control;
	uint16_t blocks_left;

private:
	bool running;
	uint64_t progress;
};


class DSPController {
public:
	enum Register {
		DSP_MAILBOX_IN_H = 0xC280000,
		DSP_MAILBOX_IN_L = 0xC280002,
		DSP_MAILBOX_OUT_H = 0xC280004,
		DSP_MAILBOX_OUT_L = 0xC280006,
		DSP_CONTROL_STATUS = 0xC28000A,
		// Bits 29-31 of the physical address of the AX command list: snd_core
		// __AXIstRun writes it before it sends 0xBABE00C0 and the address to
		// the DSP mailbox [RE: snd_core 02005ba4]. [V] The high address bits
		// of the DSP DMA, like AI_*_DMA_START_HIGH. The DSP code writes the
		// whole address to DSMAH/DSMAL, so it changes nothing here.
		DSP_ADDRESS_HIGH = 0xC28001A,

		// GamePad audio, Cafe OS interrupt 5 (KERNEL_INTERRUPT_DSP_AI)
		// [RE: snd_core AI2InitDMA, kernel interrupt table 0xFFE84624]
		AI_DRC_DMA_START_H = 0xC280030,
		AI_DRC_DMA_START_L = 0xC280032,
		AI_DRC_DMA_CONTROL = 0xC280036,
		AI_DRC_DMA_BLOCKS_LEFT = 0xC28003A,
		AI_DRC_DMA_START_HIGH = 0xC280050,

		// TV audio, Cafe OS interrupt 6 (KERNEL_INTERRUPT_DSP_AI2)
		// [RE: snd_core AIInitDMA]
		AI_TV_DMA_START_H = 0xC280040,
		AI_TV_DMA_START_L = 0xC280042,
		AI_TV_DMA_CONTROL = 0xC280046,
		AI_TV_DMA_BLOCKS_LEFT = 0xC28004A,
		AI_TV_DMA_START_HIGH = 0xC280054
	};

	// DSP_CONTROL_STATUS bits [RE: kernel FUN_fff03acc (enable),
	// FUN_fff03ccc (status, clear)]: an interrupt status bit is cleared by
	// writing 1, its mask bit is the next one up (bit 12: mask bit 13).
	enum ControlStatus {
		CSR_RESET = 1 << 0,
		CSR_HALT = 1 << 2,
		CSR_AI_DRC_INT = 1 << 3,
		CSR_AI_DRC_MASK = 1 << 4,
		CSR_DSP_INT = 1 << 7,
		CSR_DSP_MASK = 1 << 8,
		CSR_AI_TV_INT = 1 << 12,
		CSR_AI_TV_MASK = 1 << 13
	};

	// Audio DMA registers as the DSP sees them (DSP data addresses)
	enum DSPRegister {
		DSP_AI_DRC_START_H = 0xFFBE,
		DSP_AI_DRC_START_L = 0xFFBF,
		DSP_AI_DRC_CONTROL = 0xFFBD,
		DSP_AI_DRC_START_HIGH = 0xFFCA,
		DSP_AI_TV_CONTROL = 0xFFC8,
		DSP_AI_TV_START_L = 0xFFD0,
		DSP_AI_TV_START_HIGH = 0xFFEE,
		DSP_AI_TV_START_H = 0xFFFA
	};

	DSPController(Emulator *physmem);

	void reset();
	void update();

	uint16_t read(uint32_t addr);
	void write(uint32_t addr, uint16_t value);
	void dsp_write(uint16_t addr, uint16_t value);

	bool check_interrupts();

private:
	static const int STEPS_PER_TICK = 64;

	DSPInterpreter *interpreter;

	bool int_status;
	bool int_enabled;
	uint16_t address_high;

	// Guards the audio DMA state: update() runs on the ARM thread, MMIO
	// accesses come from the PPC threads
	std::mutex ai_lock;
	AIDMAChannel ai_tv;
	AIDMAChannel ai_drc;
	bool ai_tv_int;
	bool ai_tv_enabled;
	bool ai_drc_int;
	bool ai_drc_enabled;
};
