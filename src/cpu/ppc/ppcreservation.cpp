
#include "ppcreservation.h"

PPCReservation::PPCReservation() {
	reset();
}

void PPCReservation::reset() {
	for (int i = 0; i < 3; i++) {
		granules[i] = INVALID;
	}
}

void PPCReservation::reserve(int core, uint32_t addr) {
	std::lock_guard<std::mutex> guard(mutex);
	granules[core] = addr & ~0x1F;
}

void PPCReservation::cancel(uint32_t granule) {
	for (int i = 0; i < 3; i++) {
		if (granules[i] == granule) {
			granules[i] = INVALID;
		}
	}
}
