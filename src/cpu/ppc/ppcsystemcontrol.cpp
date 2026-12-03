#include "cpu/ppc/ppcsystemcontrol.h"


PPCSystemControl::PPCSystemControl() {
	reset();
}

void PPCSystemControl::reset() {
	scr = 0;
	for (int i = 0; i < 3; i++) {
		requests[i] = 0;
		handled[i] = 0;
	}
}

uint32_t PPCSystemControl::read() {
	return scr;
}

void PPCSystemControl::write(uint32_t value) {
	uint32_t old = scr.exchange(value);
	uint32_t raised = value & ~old & 0x1C0000;
	for (int i = 0; i < 3; i++) {
		if (raised & (0x100000 >> i)) {
			requests[i]++;
		}
	}
}

bool PPCSystemControl::checkInterrupt(int core) {
	uint32_t count = requests[core];
	if (count != handled[core]) {
		handled[core] = count;
		return true;
	}
	return false;
}
