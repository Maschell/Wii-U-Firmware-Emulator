#pragma once

#include <cstdint>


class Emulator;
class PPCProcessor;

// [HACK] HLE debug aids on the PPC (Cafe OS kernel), the counterpart of
// ARMHacks: off unless their option is given. They depend on fixed addresses of the retail 5.5.x
// kernel and check the kernel code there before they act. The hook point is
// the start of PPCProcessor::execute: a hook address is only seen when a slice
// starts there (true for both addresses below: they are only reached by a
// branch from another page, and execute starts a slice for isHookPage).
//
// --idle-skip: a core without a ready thread runs the coreinit
// idle loop, which calls syscall 0x2C (KeProcYieldCore) again and again.
// Most of the host time of an idle core goes into that syscall. When the
// last real call did not switch the process, the next calls are skipped:
// the core returns from the handler at once and its time advances by the
// instructions of the last real call. Every REAL_CALLS-th call runs, so a
// process switch is still seen.
class PPCHacks {
public:
	PPCHacks(Emulator *emulator, PPCProcessor *cpu);

	// True if a command line option enabled a hack
	bool isActive() const { return active; }

	// The core is reset: forget the measurements and check the kernel again
	void reset();

	// The page of the hook addresses
	static bool isHookPage(uint32_t page) { return page == 0xFFF10000; }

	// Called before each slice while active. True if the hack moved the core
	// on (the pc changed), then the block must not run.
	bool check();

	// Skipped kernel calls (status line)
	uint64_t skippedCalls;

private:
	bool enterYield();
	void leaveYield();
	bool checkKernel();
	bool readDeferFlag(uint8_t *flag);

	Emulator *emulator;
	PPCProcessor *cpu;

	bool active;

	// The kernel code at the hook addresses: 0 = not checked, 1 = matches,
	// -1 = differs (the hack does nothing)
	int kernelState;

	// Last real call of KeProcYieldCore
	bool inCall;
	bool noSwitch;
	uint8_t deferFlag;
	uint64_t entryClock;
	uint32_t callInstrs;
	uint32_t skips;
};
