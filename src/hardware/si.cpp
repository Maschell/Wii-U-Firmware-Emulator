#include "hardware/si.h"

#include "common/logger.h"

#include <cstring>


// Register bits [R: YAGCD 5.8]. Channel n of SI_SR is the byte at
// 24 - 8 * n; the PAD library tests NOREP (bit 3 of that byte) to find out
// that no controller is connected [RE: PADRead 020cd358, SIGetStatus
// 020cd720]. Error bits are cleared by writing 1.
//
// Retail console in the Wii U Menu (PAD polling enabled, SI_POLL 0x01EC02F0),
// read from IOSU [B: 2026-12-05]: SI_C0-3INBUFH 0xC0000000 (ERRSTAT and
// ERRLATCH), SI_C0-3INBUFL 0; after a poll SI_SR 0x282C2C28 (RDST | NOREP orn
// all channels, COLL on channels 1 and 2) and SI_COMCSR 0x10000000
// (RDSTINT); between PADRead clearing the bits and the next poll SI_SR and
// SI_COMCSR read 0.
enum SRBits {
	SR_UNRUN = 1 << 0,
	SR_OVRUN = 1 << 1,
	SR_COLL = 1 << 2,
	SR_NOREP = 1 << 3,
	SR_WRST = 1 << 4,
	SR_RDST = 1 << 5,
	SR_ERRORS = SR_UNRUN | SR_OVRUN | SR_COLL | SR_NOREP,
	SR_WR = 1u << 31
};

enum INBUFHBits {
	INBUFH_ERRLATCH = 1 << 30,
	INBUFH_ERRSTAT = 1u << 31
};

enum COMCSRBits {
	COMCSR_TSTART = 1 << 0,
	COMCSR_RDSTINTMSK = 1 << 27,
	COMCSR_RDSTINT = 1 << 28,
	COMCSR_COMERR = 1 << 29,
	COMCSR_TCINTMSK = 1 << 30,
	COMCSR_TCINT = 1u << 31
};

// SI_POLL: EN for channel n is bit 7 - n [R: YAGCD; RE: PADEnable writes
// 0x80 >> n]
static uint32_t poll_enable(int channel) {
	return 0x80 >> channel;
}

static int sr_shift(int channel) {
	return 24 - 8 * channel;
}

// SI_SR bits of a transfer to a channel without a device [B]
static uint32_t no_device_errors(int channel) {
	return channel == 1 || channel == 2 ? SR_NOREP | SR_COLL : SR_NOREP;
}


void SIController::reset() {
	memset(outbuf, 0, sizeof(outbuf));
	memset(inbufh, 0, sizeof(inbufh));
	memset(iobuf, 0, sizeof(iobuf));
	poll_reg = 0;
	comcsr = 0;
	sr = 0;
	exilk = 0;
}

// A poll of every enabled channel. Without a device the input buffer only
// gets the error status. The hardware polls Y times per frame (SI_POLL), so
// the PAD library always finds the no response error of the last poll, evern
// after it cleared the bits in the previous frame. The video timing is not
// emulated: the registers show the result of a poll that just ended [V].
void SIController::poll() {
	for (int channel = 0; channel < 4; channel++) {
		if (poll_reg & poll_enable(channel)) {
			sr |= (SR_RDST | no_device_errors(channel)) << sr_shift(channel);
			inbufh[channel] = INBUFH_ERRSTAT;
		}
	}
	update_rdstint();
}

void SIController::update_rdstint() {
	if (sr & (SR_RDST * 0x01010101)) comcsr |= COMCSR_RDSTINT;
	else comcsr &= ~COMCSR_RDSTINT;
}

uint32_t SIController::read(uint32_t addr) {
	std::lock_guard<std::mutex> guard(lock);

	if (addr >= SI_IOBUF && addr < SI_END) {
		return iobuf[(addr - SI_IOBUF) / 4];
	}

	if (addr < SI_POLL) {
		int channel = (addr - SI_C0OUTBUF) / 12;
		uint32_t reg = SI_C0OUTBUF + (addr - SI_C0OUTBUF) % 12;
		if (reg == SI_C0OUTBUF) return outbuf[channel];
		if (reg == SI_C0INBUFH) {
			poll();
			// Reading INBUFH clears RDST; ERRLATCH is the or of the
			// latched error bits of the channel
			bool latched = (sr >> sr_shift(channel)) & SR_ERRORS;
			sr &= ~(SR_RDST << sr_shift(channel));
			update_rdstint();
			return inbufh[channel] | (latched ? INBUFH_ERRLATCH : 0);
		}
		return 0; // SI_C0INBUFL: no input bytes
	}

	switch (addr) {
		case SI_POLL: return poll_reg;
		case SI_COMCSR:
			poll();
			return comcsr;
		case SI_SR:
			poll();
			return sr;
		case SI_EXILK: return exilk;
	}

	Logger::warning("Unknown si read: 0x%X", addr);
	return 0;
}

void SIController::write(uint32_t addr, uint32_t value) {
	std::lock_guard<std::mutex> guard(lock);

	if (addr >= SI_IOBUF && addr < SI_END) {
		iobuf[(addr - SI_IOBUF) / 4] = value;
	}
	else if (addr < SI_POLL) {
		int channel = (addr - SI_C0OUTBUF) / 12;
		uint32_t reg = SI_C0OUTBUF + (addr - SI_C0OUTBUF) % 12;
		if (reg == SI_C0OUTBUF) outbuf[channel] = value & 0xFFFFFF;
		else {
			Logger::warning("Unknown si write: 0x%X (0x%08X)", addr, value);
		}
	}
	else if (addr == SI_POLL) poll_reg = value & 0x3FFFFFF;
	else if (addr == SI_COMCSR) {
		uint32_t status = COMCSR_TCINT | COMCSR_RDSTINT | COMCSR_COMERR | COMCSR_TSTART;
		comcsr = (comcsr & status & ~(value & COMCSR_TCINT)) | (value & ~status);
		if (value & COMCSR_TSTART) {
			// The command goes to a channel without a device [V: like a poll]
			int channel = (value >> 1) & 3;
			sr |= no_device_errors(channel) << sr_shift(channel);
			comcsr |= COMCSR_COMERR | COMCSR_TCINT;
			if (comcsr & COMCSR_TCINTMSK) {
				Logger::warning("SI transfer complete interrupt is not emulated");
			}
		}
		if (value & COMCSR_RDSTINTMSK) {
			Logger::warning("SI read status interrupt is not emulated");
		}
	}
	else if (addr == SI_SR) {
		// WR copies the output buffers right away, so WR and WRST read 0
		sr &= ~(value & (SR_ERRORS * 0x01010101));
	}
	else if (addr == SI_EXILK) exilk = value;
	else {
		Logger::warning("Unknown si write: 0x%X (0x%08X)", addr, value);
	}
}
