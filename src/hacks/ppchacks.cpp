
#include "hacks/ppchacks.h"
#include "cpu/ppc/ppcprocessor.h"
#include "emulator.h"

#include "common/endian.h"
#include "common/logger.h"


// SC2C_ProcYield (KeProcYieldCore), the handler of syscall 0x2C in the retail
// 5.5.x kernel ([RE] Ghidra,
// DispatchSyscall 0xFFF01EC0 calls it with bctr and LR = 0xFFF01FCC):
//   if (per core defer flag) KeDeferYieldCore(0) and its callback
//   if (KiProcYieldCore() != 0) save the context and switch the process
// YIELD_RETURN is the instruction after "bl KiProcYieldCore", r3 is its result.
static const uint32_t YIELD_ENTRY = 0xFFF10AD4;
static const uint32_t YIELD_RETURN = 0xFFF10B28;

// The code from YIELD_ENTRY up to its blr, assembled from the Ghidra listing
// (devkitPPC as), checked before the hack acts
static const uint32_t YIELD_CODE[] = {
	0x7C0802A6, 0x9421FFF8, 0x7D9EFAA6, 0x558CA83E, 0x9001000C, 0x392C00A8,
	0x810C00B4, 0x7D2940AE, 0x2C090000, 0x4182002C, 0x38600000, 0x4BFFD0E1,
	0x2C030000, 0x4182001C, 0x7CBEFAA6, 0x54A5A83E, 0x80850174, 0x7C8903A6,
	0x80850058, 0x4E800421, 0x480063B9, 0x2C030000, 0x41820048, 0x7D9EFAA6,
	0x558CA83E, 0x386C0198, 0x808C0058, 0x4BFF27ED, 0x7CCFFAA6, 0x7D9EFAA6,
	0x558CA83E, 0x1CC60038, 0x3CA0FFE9, 0x60A57D88, 0x386C0198, 0x7CA53214,
	0x80850008, 0x7C852378, 0x4BFF6485, 0x48006421, 0x8001000C, 0x7C0803A6,
	0x38210008, 0x4E800020
};
static const int YIELD_WORDS = sizeof(YIELD_CODE) / 4;

// Instructions from YIELD_RETURN to the blr when there is no switch: cmpwi,
// beq, lwz, mtlr, addi, blr
static const uint32_t YIELD_TAIL = 6;

// Every REAL_CALLS-th call runs for real [V]: a call costs about 15 time
// base ticks (20 instructions per tick; the ratio varies with --timing free),
// so a process switch is seen at most about 4 us late
static const uint32_t REAL_CALLS = 16;

// A real call that took longer is not taken as the cost of a skipped one
// (interrupted, or a slow path) [V]
static const uint32_t MAX_CALL_INSTRS = 2000;

// SPR 1022 (mfspr r12,spr3fe): per core kernel data, rotated left by 21
// gives its address. Index in PPCCore::sprs as mapped by convertSpr.
static const int SPR_KERNEL_CORE = 0x1FE;


PPCHacks::PPCHacks(Emulator *emulator, PPCProcessor *cpu) :
	emulator(emulator),
	cpu(cpu)
{
	active = emulator->options.idleSkip;
	skippedCalls = 0;
	reset();
}

void PPCHacks::reset() {
	kernelState = 0;
	inCall = false;
	noSwitch = false;
	deferFlag = 0;
	entryClock = 0;
	callInstrs = 0;
	skips = 0;
}

bool PPCHacks::check() {
	// Supervisor mode with instruction translation on and external
	// interrupts off, as after sc: then the instructions between the hooks
	// are only those of the call
	if ((cpu->core.msr & 0xC020) != 0x20) return false;

	if (cpu->core.pc == YIELD_ENTRY) return enterYield();
	if (cpu->core.pc == YIELD_RETURN) leaveYield();
	return false;
}

// Compares the code at YIELD_ENTRY with YIELD_CODE once
bool PPCHacks::checkKernel() {
	if (kernelState != 0) return kernelState > 0;

	kernelState = 1;
	for (int i = 0; i < YIELD_WORDS; i++) {
		uint32_t addr = YIELD_ENTRY + i * 4;
		uint32_t word = 0;
		if (cpu->mmu.translate(&addr, MemoryAccess::Instruction, true, true)) {
			word = *(uint32_t *)emulator->physmem.hostPointer(addr);
			Endian::swap(&word);
		}
		if (word != YIELD_CODE[i]) {
			Logger::warning(
				"--idle-skip: PPC core %i: 0x%08X is 0x%08X, not 0x%08X: not the retail 5.5.x kernel, no idle skipping",
				cpu->index - 1, YIELD_ENTRY + i * 4, word, YIELD_CODE[i]
			);
			kernelState = -1;
			return false;
		}
	}
	Logger::info("--idle-skip: PPC core %i: KeProcYieldCore found", cpu->index - 1);
	return true;
}

// The byte that SC2C_ProcYield tests before KeDeferYieldCore
bool PPCHacks::readDeferFlag(uint8_t *flag) {
	uint32_t base = cpu->core.sprs[SPR_KERNEL_CORE];
	base = (base << 21) | (base >> 11);

	uint32_t addr = base + 0xB4;
	if (!cpu->mmu.translate(&addr, MemoryAccess::DataRead, true, true)) return false;
	uint32_t offset = emulator->physmem.read<uint32_t>(addr);

	addr = base + 0xA8 + offset;
	if (!cpu->mmu.translate(&addr, MemoryAccess::DataRead, true, true)) return false;
	*flag = emulator->physmem.read<uint8_t>(addr);
	return true;
}

bool PPCHacks::enterYield() {
	if (!checkKernel()) return false;

	uint8_t flag;
	if (!readDeferFlag(&flag)) return false;

	if (noSwitch && flag == 0 && callInstrs != 0 && skips < REAL_CALLS - 1) {
		// The stores of the real call that stay visible: the saved LR in the
		// frame of DispatchSyscall (stwu r1,-8(r1); stw r0,0xc(r1))
		uint32_t lr = cpu->core.sprs[PPCCore::LR];
		uint32_t addr = cpu->core.regs[1] + 4;
		if (!cpu->mmu.translate(&addr, MemoryAccess::DataWrite, true, true)) return false;
		emulator->physmem.writeFromCPU<uint32_t>(addr, lr);

		// The registers that the real call leaves defined: r0 = LR (lwz
		// r0,0xc(r1)), r3 = 0 (the result of KiProcYieldCore, returned to
		// the user), cr0 of "cmpwi r3,0". The other volatile registers keep
		// their values instead of the leftovers of the callees.
		cpu->core.regs[0] = lr;
		cpu->core.regs[3] = 0;
		cpu->core.cr.set(PPCCore::LT, false);
		cpu->core.cr.set(PPCCore::GT, false);
		cpu->core.cr.set(PPCCore::EQ, true);
		cpu->core.cr.set(PPCCore::LT >> 3, cpu->core.sprs[PPCCore::XER] & PPCCore::SO);
		cpu->core.pc = lr;

		cpu->skipInstrs(callInstrs);
		skips++;
		skippedCalls++;
		return true;
	}

	// Real call: measure it
	skips = 0;
	inCall = true;
	noSwitch = false;
	deferFlag = flag;
	entryClock = cpu->instrClock();
	return false;
}

void PPCHacks::leaveYield() {
	if (!inCall) return;
	inCall = false;

	uint64_t instrs = cpu->instrClock() - entryClock + YIELD_TAIL;
	noSwitch = cpu->core.regs[3] == 0 && deferFlag == 0 && instrs <= MAX_CALL_INSTRS;
	callInstrs = noSwitch ? (uint32_t)instrs : 0;
}
