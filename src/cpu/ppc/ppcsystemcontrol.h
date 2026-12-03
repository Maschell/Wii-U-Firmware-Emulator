#pragma once

#include <cstdint>
#include <atomic>


// SCR (SPR 947) is one register shared by the three PPC cores. Core 0 writes
// the wake up bits of core 1 and 2 into it. Setting bit 0x100000 >> n
// requests an inter-core interrupt (ICI, vector 0x1700) on core n; the
// kernel's ICI handler clears the bits again. A rising bit is latched for
// the target core, so a later write by another core does not lose the
// request.
class PPCSystemControl {
public:
	PPCSystemControl();

	void reset();

	uint32_t read();
	void write(uint32_t value);

	// Returns true once for every ICI that was requested for the core
	bool checkInterrupt(int core);

private:
	std::atomic<uint32_t> scr;
	std::atomic<uint32_t> requests[3];
	uint32_t handled[3];
};
