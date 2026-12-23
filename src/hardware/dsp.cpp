
#include "hardware/dsp.h"

#include "common/logger.h"

#include "emulator.h"


// [RE] snd_core __AXIstRun converts AIGetDMABytesLeft into time with 4 bytes
// per sample and a full buffer (0x180 bytes) of 96 samples, the samples of one
// AX frame. [V] An AX frame is 3 ms, so a channel reads 32000 samples of 4
// bytes per second; the sample rate bits of the I2S registers are not used.
static const uint64_t AI_DMA_BYTES_PER_SECOND = 32000 * 4;
static const uint64_t AI_DMA_BLOCK_SIZE = 32;

void AIDMAChannel::reset() {
	start_h = 0;
	start_l = 0;
	start_high = 0;
	control = 0;
	blocks_left = 0;
	running = false;
	progress = 0;
}

// Called once per EmulatedClock tick
bool AIDMAChannel::update() {
	if (!(control & 0x8000)) {
		running = false;
		return false;
	}

	if (running) {
		progress += AI_DMA_BYTES_PER_SECOND;
		if (progress < AI_DMA_BLOCK_SIZE * EmulatedClock::FREQUENCY) {
			return false;
		}
		progress -= AI_DMA_BLOCK_SIZE * EmulatedClock::FREQUENCY;
		if (blocks_left > 1) {
			blocks_left--;
			return false;
		}
	}

	// A buffer starts: on enable and when the previous buffer is done
	blocks_left = control & 0x7FFF;
	running = blocks_left != 0; // [V] a buffer of length 0 does not run
	progress = 0;
	return running;
}


DSPController::DSPController(Emulator *emulator) {
	interpreter = &emulator->dsp;
}

void DSPController::reset() {
	int_enabled = false;
	address_high = 0;

	interpreter->reset();

	std::lock_guard<std::mutex> guard(ai_lock);
	ai_tv.reset();
	ai_drc.reset();
	ai_tv_int = false;
	ai_tv_enabled = false;
	ai_drc_int = false;
	ai_drc_enabled = false;
}

// Called once per EmulatedClock tick (bus clock / 128). sndcore2 gives the DSP
// bus clock / 667 cycles per 3 ms audio frame ([RE] FUN_02010AF0, value of
// AXGetMaxDspCycles), i.e. [V] the DSP runs at bus clock / 2 = 64 cycles per
// tick; one instruction counts as one cycle [V]. With one step per tick an
// audio frame took longer than the 25 ms in which sndcore2
// stop_os_audio_transition waits for the DSP.
void DSPController::update() {
	interpreter->run(STEPS_PER_TICK);

	std::lock_guard<std::mutex> guard(ai_lock);
	if (ai_tv.update()) {
		ai_tv_int = true;
		interpreter->ai_interrupt = true;
	}
	if (ai_drc.update()) ai_drc_int = true;
}

// The DSP reaches the audio DMA registers through its own register space
// [RE: dsp_os_switch microcode, which plays the transition audio: it
// enables both channels (0xFFC8, 0xFFBD, value 0x803C = enable, 0x780
// bytes) and in its exception 6 handler writes the next buffer address of
// both channels (TV: 0xFFFA, 0xFFD0, 0xFFEE; DRC: 0xFFBE, 0xFFBF, 0xFFCA).
// The DMA keeps running when the next process takes over the audio: its
// snd_core then does not start the DMA itself (__AXOutOnForeground,
// transition case)]. The meaning of each register follows from the
// values written: 0xFFFA = 0x16DE, 0xFFD0 = 0x4440/0x4BC0 (0x780 apart),
// 0xFFEE = 0.
void DSPController::dsp_write(uint16_t addr, uint16_t value) {
	std::lock_guard<std::mutex> guard(ai_lock);
	switch (addr) {
		case DSP_AI_TV_START_H: ai_tv.start_h = value; break;
		case DSP_AI_TV_START_L: ai_tv.start_l = value; break;
		case DSP_AI_TV_START_HIGH: ai_tv.start_high = value; break;
		case DSP_AI_TV_CONTROL: ai_tv.control = value; break;
		case DSP_AI_DRC_START_H: ai_drc.start_h = value; break;
		case DSP_AI_DRC_START_L: ai_drc.start_l = value; break;
		case DSP_AI_DRC_START_HIGH: ai_drc.start_high = value; break;
		case DSP_AI_DRC_CONTROL: ai_drc.control = value; break;
	}
}

uint16_t DSPController::read(uint32_t addr) {
	std::lock_guard<std::mutex> guard(ai_lock);
	switch (addr) {
		case DSP_MAILBOX_IN_H: return interpreter->mailbox_in.read_h();
		case DSP_MAILBOX_OUT_H: return interpreter->mailbox_out.read_h();
		case DSP_MAILBOX_OUT_L: return interpreter->mailbox_out.read_l();
		case DSP_CONTROL_STATUS: {
			bool halted = !interpreter->isEnabled();
			return (halted << 2) | (ai_drc_int << 3) | (ai_drc_enabled << 4) |
				(interpreter->irq << 7) | (int_enabled << 8) |
				(ai_tv_int << 12) | (ai_tv_enabled << 13);
		}

		case DSP_ADDRESS_HIGH: return address_high;

		case AI_DRC_DMA_START_H: return ai_drc.start_h;
		case AI_DRC_DMA_START_L: return ai_drc.start_l;
		case AI_DRC_DMA_CONTROL: return ai_drc.control;
		case AI_DRC_DMA_BLOCKS_LEFT: return ai_drc.blocks_left;

		case AI_TV_DMA_START_H: return ai_tv.start_h;
		case AI_TV_DMA_START_L: return ai_tv.start_l;
		case AI_TV_DMA_CONTROL: return ai_tv.control;
		case AI_TV_DMA_BLOCKS_LEFT: return ai_tv.blocks_left;
	}
	Logger::warning("Unknown dsp read: 0x%X", addr);
	return 0;
}

void DSPController::write(uint32_t addr, uint16_t value) {
	std::lock_guard<std::mutex> guard(ai_lock);
	if (addr == DSP_MAILBOX_IN_H) interpreter->mailbox_in.write_h(value);
	else if (addr == DSP_MAILBOX_IN_L) interpreter->mailbox_in.write_l(value);
	else if (addr == DSP_CONTROL_STATUS) {
		interpreter->setEnabled(!(value & CSR_HALT));

		int_enabled = value & CSR_DSP_MASK;
		if (value & CSR_DSP_INT) {
			interpreter->irq = false;
		}

		ai_drc_enabled = value & CSR_AI_DRC_MASK;
		if (value & CSR_AI_DRC_INT) {
			ai_drc_int = false;
		}

		ai_tv_enabled = value & CSR_AI_TV_MASK;
		if (value & CSR_AI_TV_INT) {
			ai_tv_int = false;
		}

		if (value & CSR_RESET) {
			interpreter->reset();
		}
	}
	else if (addr == DSP_ADDRESS_HIGH) address_high = value;
	else if (addr == AI_DRC_DMA_START_H) ai_drc.start_h = value;
	else if (addr == AI_DRC_DMA_START_L) ai_drc.start_l = value;
	else if (addr == AI_DRC_DMA_CONTROL) ai_drc.control = value;
	else if (addr == AI_DRC_DMA_START_HIGH) ai_drc.start_high = value;
	else if (addr == AI_TV_DMA_START_H) ai_tv.start_h = value;
	else if (addr == AI_TV_DMA_START_L) ai_tv.start_l = value;
	else if (addr == AI_TV_DMA_CONTROL) ai_tv.control = value;
	else if (addr == AI_TV_DMA_START_HIGH) ai_tv.start_high = value;
	else {
		Logger::warning("Unknown dsp write: 0x%X (0x%04X)", addr, value);
	}
}

bool DSPController::check_interrupts() {
	std::lock_guard<std::mutex> guard(ai_lock);
	return (interpreter->irq && int_enabled) ||
		(ai_drc_int && ai_drc_enabled) ||
		(ai_tv_int && ai_tv_enabled);
}
