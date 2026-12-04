
#include "hardware/di.h"
#include "hardware/odd.h"

#include "common/logger.h"


// Bits of DI_SR and DI_CVR as on the Wii [R: wiibrew, Hardware/Drive
// Interface]: interrupt masks are read/write, interrupt flags are cleared by
// writing 1. A retail console without a disc reads DI_SR 0 and DI_CVR 1 [B].
enum SRBits {
	SR_BRK = 1 << 0,
	SR_DEINTMASK = 1 << 1,
	SR_DEINT = 1 << 2,
	SR_TCINTMASK = 1 << 3,
	SR_TCINT = 1 << 4,
	SR_BRKINTMASK = 1 << 5,
	SR_BRKINT = 1 << 6
};

enum CVRBits {
	CVR_OPEN = 1 << 0,
	CVR_CVRINTMASK = 1 << 1,
	CVR_CVRINT = 1 << 2
};


DIController::DIController(ODDDevice *drive) {
	this->drive = drive;
}

void DIController::reset() {
	sr = 0;
	cvr = 0;
}

uint32_t DIController::read(uint32_t addr) {
	switch (addr) {
		case DI_SR: return sr;
		case DI_CVR: return cvr | (drive->disc_present() ? 0 : CVR_OPEN);
		case DI_CR: return 0;
	}

	Logger::warning("Unknown di read: 0x%X", addr);
	return 0;
}

void DIController::write(uint32_t addr, uint32_t value) {
	if (addr == DI_SR) {
		sr = (sr & ~(value & (SR_DEINT | SR_TCINT | SR_BRKINT))) & ~(SR_DEINTMASK | SR_TCINTMASK | SR_BRKINTMASK);
		sr |= value & (SR_DEINTMASK | SR_TCINTMASK | SR_BRKINTMASK);
	}
	else if (addr == DI_CVR) {
		cvr = (cvr & ~(value & CVR_CVRINT)) & ~CVR_CVRINTMASK;
		cvr |= value & CVR_CVRINTMASK;
	}
	else if (addr == DI_CR) {
		if (value & 1) Logger::warning("DI commands are not emulated");
	}
	else {
		Logger::warning("Unknown di write: 0x%X (0x%08X)", addr, value);
	}
}
