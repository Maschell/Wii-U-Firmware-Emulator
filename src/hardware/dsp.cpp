
#include "hardware/dsp.h"

#include "common/logger.h"

#include "emulator.h"


DSPController::DSPController(Emulator *emulator) {
	interpreter = &emulator->dsp;
}

void DSPController::reset() {
	int_enabled = false;
	
	interpreter->reset();
}

// Called once per EmulatedClock tick (bus clock / 128). sndcore2 gives the DSP
// bus clock / 667 cycles per 3 ms audio frame ([RE] FUN_02010AF0, value of
// AXGetMaxDspCycles), i.e. [V] the DSP runs at bus clock / 2 = 64 cycles per
// tick; one instruction counts as one cycle [V]. With one step per tick an
// audio frame took longer than the 25 ms in which sndcore2
// stop_os_audio_transition waits for the DSP.
void DSPController::update() {
	for (int i = 0; i < STEPS_PER_TICK; i++) {
		if (!interpreter->isEnabled() || interpreter->isPaused()) break;
		interpreter->step();
	}
}

uint16_t DSPController::read(uint32_t addr) {
	switch (addr) {
		case DSP_MAILBOX_IN_H: return interpreter->mailbox_in.read_h();
		case DSP_MAILBOX_OUT_H: return interpreter->mailbox_out.read_h();
		case DSP_MAILBOX_OUT_L: return interpreter->mailbox_out.read_l();
		case DSP_CONTROL_STATUS:
			bool halted = !interpreter->isEnabled();
			return (halted << 2) | (interpreter->irq << 7) | (int_enabled << 8);
	}
	Logger::warning("Unknown dsp read: 0x%X", addr);
	return 0;
}

void DSPController::write(uint32_t addr, uint16_t value) {
	if (addr == DSP_MAILBOX_IN_H) interpreter->mailbox_in.write_h(value);
	else if (addr == DSP_MAILBOX_IN_L) interpreter->mailbox_in.write_l(value);
	else if (addr == DSP_CONTROL_STATUS) {
		interpreter->setEnabled(!(value & 4));
		
		int_enabled = value & 0x100;
		if (value & 0x80) {
			interpreter->irq = false;
		}
		
		if (value & 1) {
			interpreter->reset();
		}
	}
	else {
		Logger::warning("Unknown dsp write: 0x%X (0x%04X)", addr, value);
	}
}

bool DSPController::check_interrupts() {
	return interpreter->irq && int_enabled;
}
