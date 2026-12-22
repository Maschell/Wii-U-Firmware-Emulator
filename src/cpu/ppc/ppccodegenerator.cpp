
#include "cpu/ppc/ppcinstruction.h"
#include "cpu/ppc/ppcprocessor.h"
#include "cpu/x86codegenerator.h"

#include "common/exceptions.h"
#include "common/endian.h"

#include "common/platform.h"

#include <cstring>
#include <type_traits>


#define PC offsetof(PPCProcessor, core.pc)
#define CR offsetof(PPCProcessor, core.cr)

#define REG(i) (offsetof(PPCProcessor, core.regs) + (i) * 4)
#define SPR(r) (offsetof(PPCProcessor, core.sprs[PPCCore::r]))

#define PAGEBASE offsetof(PPCProcessor, jitPageBase)
#define BUDGET offsetof(PPCProcessor, jitBudget)
#define HOSTPAGE offsetof(PPCProcessor, jitHostPage)
#define CODECHANGED offsetof(PPCProcessor, jitCodeChanged)
#define SLICE offsetof(PPCProcessor, jitSlice)
#define SLICEEND offsetof(PPCProcessor, jitSliceEnd)
#define MEMBASE offsetof(PPCProcessor, jitMemBase)
#define DATATAG offsetof(PPCProcessor, jitDataTag)
#define READTLB offsetof(PPCProcessor, jitReadTLB)
#define WRITETLB offsetof(PPCProcessor, jitWriteTLB)
#define CHAINTAG offsetof(PPCProcessor, jitChainTag)
#define CHAIN offsetof(PPCProcessor, jitChain)
#define RESERVATION offsetof(PPCProcessor, reservation)



static uint32_t genmask(int start, int end) {
	if (start <= end) {
		return (0xFFFFFFFF >> (31 - (end - start))) << (31 - end);
	}
	return (0xFFFFFFFF >> start) | (0xFFFFFFFF << (31 - end));
}


JIT_ABI void executeInstr(PPCProcessor *cpu, PPCInstruction instr) {
	#if STATS
	cpu->jit.instrsExecuted--;
	#endif
	
	instr.execute(cpu);
}

// An instruction without fast path whose interpreter function was looked
// up when the page was translated (decode at run time is skipped)
JIT_ABI void executeFunc(PPCProcessor *cpu, PPCInstruction instr, PPCInstrFunc func) {
	#if STATS
	cpu->jit.instrsExecuted--;
	#endif
	
	func(&instr, cpu);
}

// The same for a floating point instruction: MSR[FP] is checked when it runs,
// as in PPCInstruction::execute
JIT_ABI void executeFloat(PPCProcessor *cpu, PPCInstruction instr, PPCInstrFunc func) {
	#if STATS
	cpu->jit.instrsExecuted--;
	#endif

	if (!(cpu->core.msr & 0x2000)) {
		cpu->core.triggerException(PPCCore::FloatingPointUnavailable);
		return;
	}
	func(&instr, cpu);
}

JIT_ABI void throwInstr(PPCProcessor *cpu, PPCInstruction instr) {
	runtime_error("PPC instruction: 0x%08X (at 0x%08X)", instr.value, cpu->core.pc);
}

#if METRICS
JIT_ABI void updateMetrics(PPCProcessor *cpu, PPCInstruction instr) {
	cpu->metrics.update(instr);
}
#endif

// The memory helpers get the page offset of the next instruction: the pc is
// only stored when the code leaves the page, but a DSI needs it.
template <class T>
static JIT_ABI bool loadMemory(PPCProcessor *cpu, uint32_t addr, uint32_t *ptr, uint32_t next) {
	cpu->core.pc = cpu->jitPageBase + next;
	
	T value;
	if (!cpu->read<T>(addr, &value)) {
		return false;
	}
	*ptr = value;
	return true;
}

template <class T>
static JIT_ABI bool storeMemory(PPCProcessor *cpu, uint32_t addr, uint32_t value, uint32_t next) {
	cpu->core.pc = cpu->jitPageBase + next;
	return cpu->write<T>(addr, value);
}


PPCCodeGenerator::PPCCodeGenerator() : generator(0x20000) {
	index = 0;
	codeSize = 0;
	isolatedInstr = false;
}

char *PPCCodeGenerator::get() {
	return generator.get();
}

size_t PPCCodeGenerator::size() {
	return codeSize;
}

// void (PPCProcessor *cpu, char *hostPage, char *entry): the way from C++ into
// the code of a page. Two pushes keep the stack as callHelper expects it.
void PPCCodeGenerator::generateEnter() {
	generator.seek(0);
	generator.pushReg64(RBX);
	generator.pushReg64(RBP);
	generator.movReg64(RBP, RSI);
	generator.loadMem32(RBX, RDI, BUDGET);
	generator.jumpReg64(RDX);
	codeSize = generator.tell();
}

// Back to the caller of the enter code; a tail call may follow instead of ret
void PPCCodeGenerator::generateLeave() {
	generator.storeMem32(RDI, BUDGET, RBX);
	generator.popReg64(RBP);
	generator.popReg64(RBX);
}

void PPCCodeGenerator::generatePage(const uint32_t *words) {
	// Pass 1: which instructions run on their own (generateIsolated)
	for (int i = 0; i < 0x400; i++) {
		PPCInstruction instr;
		instr.value = words[i];
		
		index = i;
		isolatedInstr = false;
		generator.seek(0);
		generateInstr(instr);
		isolated[i] = isolatedInstr;
	}
	fixups.clear();
	
	// Pass 2: the code. The entry table (a 5 byte jump per instruction)
	// comes first, then the label table (the same for the labels, the
	// targets of blr/bctr in the page).
	generator.seek(0x400 * 10);
	for (int i = 0; i < 0x400; i++) {
		PPCInstruction instr;
		instr.value = words[i];
		index = i;
		
		labels[i] = generator.tell();
		if (isolated[i]) {
			// Reached from the previous instruction or a branch in the page:
			// the code leaves the page before it.
			generator.movImm32(RAX, i * 4);
			jumpTo(TO_EXIT, 0);
		}
		entries[i] = generator.tell();
		
		// checkCode: before an instruction runs, compare it with the word
		// it was translated from and translate its page again if the word
		// changed. The instruction cache is not snooped,
		// so code written as data without icbi runs once the old
		// lines are gone. Aroma patches kernel code that way (KernelCopyData
		// with the MMU off).
		uint32_t swapped = words[i];
		Endian::swap(&swapped);
		generator.cmpMemImm32(RBP, i * 4, swapped);
		jumpIf(COND_NE, TO_MISMATCH_STUB, i);
		
		generateInstr(instr);
	}
	
	// Stubs that leave the page: EAX = page offset of the pc
	for (int i = 0; i < 0x400; i++) {
		nextStubs[i] = generator.tell();
		generator.movImm32(RAX, i * 4 + 4);
		jumpTo(TO_CHAIN, 0);

		mismatchStubs[i] = generator.tell();
		generator.movImm32(RAX, i * 4);
		jumpTo(TO_MISMATCH, 0);
	}

	// An instruction raised an exception (the pc is already set) or changed
	// the pc
	exceptionExit = generator.tell();
	generator.decReg32(RBX);
	generateLeave();
	generator.ret();

	// EAX = page offset (chainCommon) or virtual address (chainAbsolute) of
	// the next instruction: go on in the code of its page if the budget is
	// not used up and the page is in PPCProcessor::jitChain
	chainCommon = generator.tell();
	generator.addRegMem32(RAX, RDI, PAGEBASE);
	chainAbsolute = generator.tell();
	size_t leave[3];
	generator.testReg32(RBX, RBX);
	leave[0] = generator.jumpIfRel32(COND_E);
	generator.testRegImm32(RAX, 3); // the pc keeps the low bits
	leave[1] = generator.jumpIfRel32(COND_NE);
	generator.movReg32(RCX, RAX);
	generator.shrImm32(RCX, 12);
	generator.andImm32(RCX, PPCProcessor::JIT_CHAIN_ENTRIES - 1);
	generator.shlImm32(RCX, 5); // sizeof(JITChainEntry)
	generator.movReg32(RDX, RAX);
	generator.andImm32(RDX, ~0xFFF);
	generator.addRegMem64(RDX, RDI, CHAINTAG);
	generator.cmpRegMemIndex64(RDX, RDI, RCX, CHAIN + offsetof(PPCProcessor::JITChainEntry, tag));
	leave[2] = generator.jumpIfRel32(COND_NE);
	generator.storeMem32(RDI, PAGEBASE, RDX);
	generator.loadMemIndex64(RBP, RDI, RCX, CHAIN + offsetof(PPCProcessor::JITChainEntry, hostPage));
	generator.storeMem64(RDI, HOSTPAGE, RBP);
	generator.andImm32(RAX, 0xFFF);
	generator.shrImm32(RAX, 2);
	generator.imulRegImm32(RAX, RAX, 5);
	generator.loadMemIndex64(RCX, RDI, RCX, CHAIN + offsetof(PPCProcessor::JITChainEntry, code));
	generator.addRegReg64(RCX, RAX);
	generator.jumpReg64(RCX);
	for (int i = 0; i < 3; i++) {
		generator.patchRel32(leave[i], generator.tell());
	}
	generator.storeMem32(RDI, PC, RAX);
	generateLeave();
	generator.ret();

	// EAX = page offset of the pc: back to the processor
	exitCommon = generator.tell();
	generator.addRegMem32(RAX, RDI, PAGEBASE);
	generator.storeMem32(RDI, PC, RAX);
	generateLeave();
	generator.ret();

	// An instruction that needs the time base of now, but instructions ran
	// since the last PPCProcessor::updateTimer: end the slice before it
	timedCommon = generator.tell();
	generator.addRegMem32(RAX, RDI, PAGEBASE);
	generator.storeMem32(RDI, PC, RAX);
	generator.storeMemImm8(RDI, SLICEEND, 1);
	generateLeave();
	generator.ret();

	// The instruction differs from the word it was translated from: the
	// processor translates the page again and continues there
	mismatchCommon = generator.tell();
	generator.addRegMem32(RAX, RDI, PAGEBASE);
	generator.storeMem32(RDI, PC, RAX);
	generator.storeMemImm8(RDI, CODECHANGED, 1);
	generateLeave();
	generator.ret();

	codeSize = generator.tell();
	
	for (const Fixup &fixup : fixups) {
		size_t target = 0;
		if (fixup.kind == TO_LABEL) target = labels[fixup.index];
		else if (fixup.kind == TO_NEXT_STUB) target = nextStubs[fixup.index];
		else if (fixup.kind == TO_MISMATCH_STUB) target = mismatchStubs[fixup.index];
		else if (fixup.kind == TO_EXCEPTION) target = exceptionExit;
		else if (fixup.kind == TO_EXIT) target = exitCommon;
		else if (fixup.kind == TO_CHAIN) target = chainCommon;
		else if (fixup.kind == TO_CHAIN_ABSOLUTE) target = chainAbsolute;
		else if (fixup.kind == TO_TIMED) target = timedCommon;
		else if (fixup.kind == TO_MISMATCH) target = mismatchCommon;
		else if (fixup.kind == TO_LABEL_TABLE) target = 0x400 * 5;
		generator.patchRel32(fixup.pos, target);
	}
	
	generator.seek(0);
	for (int i = 0; i < 0x400; i++) {
		size_t pos = generator.jumpRel32();
		generator.patchRel32(pos, entries[i]);
	}
	for (int i = 0; i < 0x400; i++) {
		size_t pos = generator.jumpRel32();
		generator.patchRel32(pos, labels[i]);
	}
}

void PPCCodeGenerator::jumpTo(FixupKind kind, int index) {
	Fixup fixup = {generator.jumpRel32(), kind, index};
	fixups.push_back(fixup);
}

void PPCCodeGenerator::jumpIf(Condition cond, FixupKind kind, int index) {
	Fixup fixup = {generator.jumpIfRel32(cond), kind, index};
	fixups.push_back(fixup);
}

// EAX = virtual address of the next instruction
void PPCCodeGenerator::loadNextPC(Register reg) {
	generator.loadMem32(reg, RDI, PAGEBASE);
	generator.addRegImm32(reg, index * 4 + 4);
}

void PPCCodeGenerator::generateInstr(PPCInstruction instr) {
	#if METRICS
	generateMetricsUpdate(instr);
	#endif
	
	int type = instr.opcode();
	if (type == 4) {
		int type = instr.opcode2();
		if (type == 0) generateUnimplemented(instr); // ps_cmpu0
		else if (type == 64) generateUnimplemented(instr); // ps_cmpu1
		else if (type == 96) generateUnimplemented(instr); // ps_cmpo1
		else if (type == 18) generateUnimplemented(instr);
		else if (type == 20) generateUnimplemented(instr);
		else if (type == 21) generateUnimplemented(instr);
		else if (type == 32) generateUnimplemented(instr);
		else if (type == 40) generateUnimplemented(instr);
		else if (type == 72) generateUnimplemented(instr);
		else if (type == 136) generateUnimplemented(instr);
		else if (type == 264) generateUnimplemented(instr);
		else if (type == 528) generateUnimplemented(instr);
		else if (type == 560) generateUnimplemented(instr);
		else if (type == 592) generateUnimplemented(instr);
		else if (type == 624) generateUnimplemented(instr);
		else if (type == 1014) endInstr(); // dcbz_l
		else if (((instr.value >> 1) & 0x3F) == 6) generateUnimplemented(instr); // psq_lx
		else if (((instr.value >> 1) & 0x3F) == 7) generateUnimplemented(instr); // psq_stx
		else if (((instr.value >> 1) & 0x3F) == 38) generateUnimplemented(instr); // psq_lux
		else if (((instr.value >> 1) & 0x3F) == 39) generateUnimplemented(instr); // psq_stux
		else {
			int type = instr.opcode3();
			if (type == 10) generateUnimplemented(instr);
			else if (type == 11) generateUnimplemented(instr);
			else if (type == 12) generateUnimplemented(instr);
			else if (type == 13) generateUnimplemented(instr);
			else if (type == 14) generateUnimplemented(instr);
			else if (type == 15) generateUnimplemented(instr);
			else if (type == 23) generateUnimplemented(instr); // ps_sel
			else if (type == 24) generateUnimplemented(instr); // ps_res
			else if (type == 26) generateUnimplemented(instr); // ps_rsqrte
			else if (type == 25) generateUnimplemented(instr);
			else if (type == 28) generateUnimplemented(instr);
			else if (type == 29) generateUnimplemented(instr);
			else if (type == 30) generateUnimplemented(instr);
			else if (type == 31) generateUnimplemented(instr);
			else {
				generateError(instr);
			}
		}
	}
	else if (type == 7) generateMulli(instr);
	else if (type == 8) generateSubfic(instr);
	else if (type == 10) generateCompare(instr, false, true);
	else if (type == 11) generateCompare(instr, true, true);
	else if (type == 12) generateAddic(instr, false);
	else if (type == 13) generateAddic(instr, true);
	else if (type == 14) generateAddi(instr);
	else if (type == 15) generateAddis(instr);
	else if (type == 16) generateBc(instr);
	else if (type == 17) generateIsolated(instr); // sc
	else if (type == 18) generateB(instr);
	else if (type == 19) {
		int type = instr.opcode2();
		if (type == 0) generateUnimplemented(instr); // mcrf
		else if (type == 16) generateBclr(instr);
		else if (type == 33) generateCrLogical(instr, CR_NOR);
		else if (type == 50) generateIsolated(instr); // rfi
		else if (type == 129) generateCrLogical(instr, CR_ANDC);
		else if (type == 150) endInstr(); // isync
		else if (type == 193) generateCrLogical(instr, CR_XOR);
		else if (type == 225) generateCrLogical(instr, CR_NAND);
		else if (type == 257) generateCrLogical(instr, CR_AND);
		else if (type == 289) generateCrLogical(instr, CR_EQV);
		else if (type == 417) generateCrLogical(instr, CR_ORC);
		else if (type == 449) generateCrLogical(instr, CR_OR);
		else if (type == 528) generateBcctr(instr);
		else {
			generateError(instr);
		}
	}
	else if (type == 20) generateRlwimi(instr);
	else if (type == 21) generateRlwinm(instr);
	else if (type == 23) generateRlwnm(instr);
	else if (type == 24) generateOri(instr);
	else if (type == 25) generateOris(instr);
	else if (type == 26) generateXori(instr);
	else if (type == 27) generateXoris(instr);
	else if (type == 28) generateAndi(instr);
	else if (type == 29) generateAndis(instr);
	else if (type == 31) {
		int type = instr.opcode2();
		if (type == 0) generateCompare(instr, true, false);
		else if (type == 8) generateUnimplemented(instr);
		else if (type == 10) generateUnimplemented(instr);
		else if (type == 11) generateUnimplemented(instr);
		else if (type == 19) generateMfcr(instr);
		else if (type == 20) generateUnimplemented(instr);
		else if (type == 23) generateLoadx<uint32_t>(instr);
		else if (type == 24) generateUnimplemented(instr);
		else if (type == 26) generateUnimplemented(instr);
		else if (type == 28) generateLogical(instr, LOGIC_AND);
		else if (type == 32) generateCompare(instr, false, false);
		else if (type == 40) generateSubf(instr);
		else if (type == 54) endInstr(); // dcbst
		else if (type == 55) generateUnimplemented(instr);
		else if (type == 60) generateLogical(instr, LOGIC_ANDC);
		else if (type == 75) generateUnimplemented(instr);
		else if (type == 83) generateUnimplemented(instr);
		else if (type == 86) endInstr(); // dcbf
		else if (type == 87) generateLoadx<uint8_t>(instr);
		else if (type == 104) generateNeg(instr);
		else if (type == 119) generateUnimplemented(instr);
		else if (type == 124) generateLogical(instr, LOGIC_NOR);
		else if (type == 136) generateUnimplemented(instr);
		else if (type == 138) generateUnimplemented(instr);
		else if (type == 144) generateMtcrf(instr);
		else if (type == 146) generateIsolated(instr); // mtmsr
		else if (type == 150) generateUnimplemented(instr);
		else if (type == 151) generateStorex<uint32_t>(instr);
		else if (type == 183) generateUnimplemented(instr);
		else if (type == 200) generateUnimplemented(instr);
		else if (type == 202) generateUnimplemented(instr);
		else if (type == 232) generateUnimplemented(instr); // subfme
		else if (type == 246) endInstr(); // dcbtst
		else if (type == 278) endInstr(); // dcbt
		else if (type == 284) generateLogical(instr, LOGIC_EQV);
		else if (type == 476) generateLogical(instr, LOGIC_NAND);
		else if (type == 790) generateUnimplemented(instr); // lhbrx
		else if (type == 918) generateUnimplemented(instr); // sthbrx
		else if (type == 210) generateIsolated(instr); // mtsr
		else if (type == 215) generateStorex<uint8_t>(instr);
		else if (type == 234) generateUnimplemented(instr);
		else if (type == 235) generateMullw(instr);
		else if (type == 247) generateUnimplemented(instr);
		else if (type == 266) generateAdd(instr);
		else if (type == 279) generateLoadx<uint16_t>(instr);
		else if (type == 306) generateIsolated(instr); // tlbie
		else if (type == 311) generateUnimplemented(instr);
		else if (type == 316) generateLogical(instr, LOGIC_XOR);
		else if (type == 339) generateMfspr(instr);
		else if (type == 343) generateLoadx<int16_t>(instr);
		else if (type == 371) generateTimed(instr, false); // mftb
		else if (type == 375) generateUnimplemented(instr);
		else if (type == 407) generateStorex<uint16_t>(instr);
		else if (type == 412) generateLogical(instr, LOGIC_ORC);
		else if (type == 439) generateUnimplemented(instr);
		else if (type == 444) generateLogical(instr, LOGIC_OR);
		else if (type == 459) generateUnimplemented(instr);
		else if (type == 467) generateMtspr(instr);
		else if (type == 470) endInstr(); // dcbi
		else if (type == 491) generateUnimplemented(instr);
		else if (type == 534) generateLwbrx(instr);
		else if (type == 535) generateUnimplemented(instr);
		else if (type == 536) generateUnimplemented(instr);
		else if (type == 567) generateUnimplemented(instr);
		else if (type == 595) generateUnimplemented(instr);
		else if (type == 597) generateUnimplemented(instr);
		else if (type == 598) endInstr(); // sync
		else if (type == 599) generateUnimplemented(instr);
		else if (type == 631) generateUnimplemented(instr);
		else if (type == 662) generateStwbrx(instr);
		else if (type == 663) generateUnimplemented(instr);
		else if (type == 695) generateUnimplemented(instr);
		else if (type == 725) generateUnimplemented(instr);
		else if (type == 727) generateUnimplemented(instr);
		else if (type == 759) generateUnimplemented(instr);
		else if (type == 792) generateUnimplemented(instr);
		else if (type == 824) generateSrawi(instr);
		else if (type == 854) endInstr(); // eieio
		else if (type == 922) generateExts(instr, false);
		else if (type == 954) generateExts(instr, true);
		else if (type == 982) generateIsolated(instr); // icbi
		else if (type == 983) generateUnimplemented(instr);
		else if (type == 1014) generateUnimplemented(instr);
		else {
			generateError(instr);
		}
	}
	else if (type == 32) generateLoad<uint32_t>(instr);
	else if (type == 33) generateLoadu<uint32_t>(instr);
	else if (type == 34) generateLoad<uint8_t>(instr);
	else if (type == 35) generateLoadu<uint8_t>(instr);
	else if (type == 36) generateStore<uint32_t>(instr);
	else if (type == 37) generateStoreu<uint32_t>(instr);
	else if (type == 38) generateStore<uint8_t>(instr);
	else if (type == 39) generateStoreu<uint8_t>(instr);
	else if (type == 40) generateLoad<uint16_t>(instr);
	else if (type == 41) generateLoadu<uint16_t>(instr);
	else if (type == 42) generateLoad<int16_t>(instr);
	else if (type == 43) generateLoadu<int16_t>(instr);
	else if (type == 44) generateStore<uint16_t>(instr);
	else if (type == 45) generateStoreu<uint16_t>(instr);
	else if (type == 46) generateUnimplemented(instr);
	else if (type == 47) generateUnimplemented(instr);
	else if (type == 48) generateUnimplemented(instr);
	else if (type == 49) generateUnimplemented(instr);
	else if (type == 50) generateUnimplemented(instr);
	else if (type == 51) generateUnimplemented(instr);
	else if (type == 52) generateUnimplemented(instr);
	else if (type == 53) generateUnimplemented(instr);
	else if (type == 54) generateUnimplemented(instr);
	else if (type == 55) generateUnimplemented(instr);
	else if (type == 56) generateUnimplemented(instr);
	else if (type == 57) generateUnimplemented(instr); // psq_lu
	else if (type == 59) {
		int type = instr.opcode3();
		if (type == 18) generateUnimplemented(instr);
		else if (type == 20) generateUnimplemented(instr);
		else if (type == 21) generateUnimplemented(instr);
		else if (type == 24) generateUnimplemented(instr);
		else if (type == 25) generateUnimplemented(instr);
		else if (type == 28) generateUnimplemented(instr);
		else if (type == 29) generateUnimplemented(instr);
		else if (type == 30) generateUnimplemented(instr);
		else if (type == 31) generateUnimplemented(instr);
		else {
			generateError(instr);
		}
	}
	else if (type == 60) generateUnimplemented(instr);
	else if (type == 61) generateUnimplemented(instr); // psq_stu
	else if (type == 63) {
		int type = instr.opcode2();
		if (type == 0) generateUnimplemented(instr);
		else if (type == 12) generateUnimplemented(instr);
		else if (type == 14) generateUnimplemented(instr); // fctiw
		else if (type == 15) generateUnimplemented(instr);
		else if (type == 32) generateUnimplemented(instr); // fcmpo
		else if (type == 38) generateUnimplemented(instr); // mtfsb1
		else if (type == 64) generateUnimplemented(instr); // mcrfs
		else if (type == 70) generateUnimplemented(instr); // mtfsb0
		else if (type == 134) generateUnimplemented(instr); // mtfsfi
		else if (type == 136) generateUnimplemented(instr); // fnabs
		else if (type == 18) generateUnimplemented(instr);
		else if (type == 20) generateUnimplemented(instr);
		else if (type == 21) generateUnimplemented(instr);
		else if (type == 26) generateUnimplemented(instr);
		else if (type == 40) generateUnimplemented(instr);
		else if (type == 72) generateUnimplemented(instr);
		else if (type == 264) generateUnimplemented(instr);
		else if (type == 583) generateUnimplemented(instr);
		else if (type == 711) generateUnimplemented(instr);
		else {
			int type = instr.opcode3();
			if (type == 23) generateUnimplemented(instr);
			else if (type == 25) generateUnimplemented(instr);
			else if (type == 28) generateUnimplemented(instr);
			else if (type == 29) generateUnimplemented(instr);
			else if (type == 30) generateUnimplemented(instr);
			else if (type == 31) generateUnimplemented(instr);
			else {
				generateError(instr);
			}
		}
	}
	else {
		generateError(instr);
	}
}

#if METRICS
void PPCCodeGenerator::generateMetricsUpdate(PPCInstruction instr) {
	generator.movImm32(RSI, instr.value);
	callHelper((uint64_t)updateMetrics);
}
#endif

void PPCCodeGenerator::generateError(PPCInstruction instr) {
	isolatedInstr = true;
	loadNextPC(RAX);
	generator.storeMem32(RDI, PC, RAX);
	generator.decReg32(RBX);
	generator.movImm32(RSI, instr.value);
	generateLeave();
	generator.jumpAbs(RAX, (uint64_t)throwInstr);
}

// Puts the interpreter function of the instruction in EDX (null: the
// instruction goes through PPCInstruction::execute)
static uint64_t interpreterCall(PPCInstruction instr, uint64_t *func) {
	PPCInstrFunc decoded = instr.decode();
	if (decoded) {
		// Same as PPCInstruction::execute: only floating point
		// instructions depend on MSR[FP]
		*func = (uint64_t)decoded;
		return instr.isFloatingPoint() ? (uint64_t)executeFloat : (uint64_t)executeFunc;
	}
	*func = 0;
	return (uint64_t)executeInstr;
}

// An instruction without fast path that may run in the middle of a block:
// it only changes registers and memory. If it raised an exception or
// branched, the code leaves the page.
void PPCCodeGenerator::generateUnimplemented(PPCInstruction instr) {
	uint64_t func;
	uint64_t helper = interpreterCall(instr, &func);
	
	loadNextPC(RAX);
	generator.storeMem32(RDI, PC, RAX);
	generator.movImm32(RSI, instr.value);
	if (func) generator.movImm64(RDX, func);
	callHelper(helper);
	
	loadNextPC(RAX);
	generator.cmpMemReg32(RDI, PC, RAX);
	jumpIf(COND_NE, TO_EXCEPTION, 0);
	endInstr();
}

// An instruction that changes the state the translated code depends on (MSR,
// translation, code). It always starts a block of its own (the code of the
// previous instruction leaves the page before it), and PPCProcessor::execute
// sets the state again after it.
void PPCCodeGenerator::generateIsolated(PPCInstruction instr) {
	isolatedInstr = true;
	generateTailCall(instr);
}

// Runs the interpreter function as the last thing of a block
void PPCCodeGenerator::generateTailCall(PPCInstruction instr) {
	uint64_t func;
	uint64_t helper = interpreterCall(instr, &func);

	loadNextPC(RAX);
	generator.storeMem32(RDI, PC, RAX);
	generator.decReg32(RBX);
	generator.movImm32(RSI, instr.value);
	if (func) generator.movImm64(RDX, func);
	generateLeave();
	generator.jumpAbs(RAX, helper);
}

// An instruction that reads or writes the time base or the decrementer, which
// only advance at the end of a slice (PPCProcessor::updateTimer): it must be
// the first instruction of a slice, and a write ends the slice, because the
// budget depends on the decrementer.
void PPCCodeGenerator::generateTimed(PPCInstruction instr, bool write) {
	generator.cmpRegMem32(RBX, RDI, SLICE);
	size_t first = generator.jumpIfRel32(COND_E);
	generator.movImm32(RAX, index * 4);
	jumpTo(TO_TIMED, 0);
	generator.patchRel32(first, generator.tell());
	if (write) {
		generator.storeMemImm8(RDI, SLICEEND, 1);
	}
	generateTailCall(instr);
}

// The instruction is done: continue with the next one unless the budget is
// used up or the page ends
void PPCCodeGenerator::endInstr() {
	generator.decReg32(RBX);
	jumpIf(COND_E, TO_NEXT_STUB, index);
	if (index == 0x3FF) {
		jumpTo(TO_NEXT_STUB, index);
	}
}

// Calls a helper (System V ABI, it keeps RBX and RBP)
void PPCCodeGenerator::callHelper(uint64_t func) {
	generator.pushReg64(RDI);
	generator.callAbs(RAX, func);
	generator.popReg64(RDI);
}

// Calls a memory helper and leaves the page if it raised an exception
void PPCCodeGenerator::callMemoryHelper(uint64_t func) {
	generator.movImm32(RCX, index * 4 + 4);
	callHelper(func);
	generator.testReg8(RAX, RAX);
	jumpIf(COND_E, TO_EXCEPTION, 0);
}

// ESI = (rA|0) + d
void PPCCodeGenerator::generateAddressD(PPCInstruction instr) {
	if (instr.rA()) {
		generator.loadMem32(RSI, RDI, REG(instr.rA()));
		generator.addRegImm32(RSI, instr.d());
	}
	else {
		generator.movImm32(RSI, instr.d());
	}
}

// ESI = (rA|0) + rB
void PPCCodeGenerator::generateAddressX(PPCInstruction instr) {
	generator.loadMem32(RSI, RDI, REG(instr.rB()));
	if (instr.rA()) {
		generator.addRegMem32(RSI, RDI, REG(instr.rA()));
	}
}

// ESI = effective address. Looks its 128 KB block up in the translations of
// the core (PPCProcessor::jitReadTLB/jitWriteTLB): RCX = host address.
// Everything else jumps to the slow path (the positions are stored in slow,
// the count is returned), which calls PPCProcessor::read/write: blocks that
// were not used yet, watchpoints, MMIO, the block of the write gather pipe
// (PPCProcessor::jitCacheBlock), and for stores the granules reserved by a
// core (PPCReservation::store takes the lock then).
int PPCCodeGenerator::generateTranslate(bool write, size_t *slow) {
	static_assert(PPCProcessor::JIT_TLB_ENTRIES == 256, "index of the TLB is 8 bits");
	uint32_t table = write ? WRITETLB : READTLB;
	int count = 0;
	generator.movReg32(RAX, RSI);
	generator.shrImm32(RAX, 17);
	generator.movzx8(RCX, RAX);
	generator.shlImm32(RCX, 4); // sizeof(JITTLBEntry)
	generator.addRegMem64(RAX, RDI, DATATAG);
	generator.cmpRegMemIndex64(RAX, RDI, RCX, table + offsetof(PPCProcessor::JITTLBEntry, tag));
	slow[count++] = generator.jumpIfRel32(COND_NE);
	generator.loadMemIndex64(RCX, RDI, RCX, table + offsetof(PPCProcessor::JITTLBEntry, offset));

	// The upper half of RSI is 0 (every address is computed in ESI)
	generator.addRegReg64(RCX, RSI);

	if (write) {
		// EDX = granule of the physical address
		generator.movReg64(RDX, RCX);
		generator.subRegMem64(RDX, RDI, MEMBASE);
		generator.andImm32(RDX, ~0x1F);
		generator.loadMem64(RAX, RDI, RESERVATION);
		for (int core = 0; core < 3; core++) {
			generator.cmpRegMem32(RDX, RAX, PPCReservation::granulesOffset() + core * 4);
			slow[count++] = generator.jumpIfRel32(COND_E);
		}
	}
	return count;
}

// ESI = effective address; loads into rD (reverse: byte reversed, lwbrx)
template <class T>
void PPCCodeGenerator::generateLoadAccess(int reg, bool reverse) {
	size_t slow[8];
	int count = generateTranslate(false, slow);
	if (sizeof(T) == 1) {
		generator.loadMem8zx(RAX, RCX, 0);
	}
	else if (sizeof(T) == 2) {
		generator.loadMem16zx(RAX, RCX, 0);
		generator.swap16(RAX);
		if (std::is_signed<T>::value) {
			generator.movsx16(RAX, RAX);
		}
	}
	else {
		generator.loadMem32(RAX, RCX, 0);
		if (!reverse) {
			generator.swap32(RAX);
		}
	}
	generator.storeMem32(RDI, REG(reg), RAX);
	size_t done = generator.jumpRel32();
	
	for (int i = 0; i < count; i++) {
		generator.patchRel32(slow[i], generator.tell());
	}
	generator.lea64(RDX, RDI, REG(reg));
	callMemoryHelper((uint64_t)loadMemory<T>);
	if (reverse) {
		generator.loadMem32(RAX, RDI, REG(reg));
		generator.swap32(RAX);
		generator.storeMem32(RDI, REG(reg), RAX);
	}
	generator.patchRel32(done, generator.tell());
}

// ESI = effective address; stores rS (reverse: byte reversed, stwbrx)
template <class T>
void PPCCodeGenerator::generateStoreAccess(int reg, bool reverse) {
	size_t slow[8];
	int count = generateTranslate(true, slow);
	generator.loadMem32(RAX, RDI, REG(reg));
	if (sizeof(T) == 1) {
		generator.storeMem8(RCX, 0, RAX);
	}
	else if (sizeof(T) == 2) {
		generator.swap16(RAX);
		generator.storeMem16(RCX, 0, RAX);
	}
	else {
		if (!reverse) {
			generator.swap32(RAX);
		}
		generator.storeMem32(RCX, 0, RAX);
	}
	size_t done = generator.jumpRel32();
	
	for (int i = 0; i < count; i++) {
		generator.patchRel32(slow[i], generator.tell());
	}
	generator.loadMem32(RDX, RDI, REG(reg));
	if (reverse) {
		generator.swap32(RDX);
	}
	callMemoryHelper((uint64_t)storeMemory<T>);
	generator.patchRel32(done, generator.tell());
}

template <class T>
void PPCCodeGenerator::generateLoad(PPCInstruction instr) {
	generateAddressD(instr);
	generateLoadAccess<T>(instr.rD(), false);
	endInstr();
}

template <class T>
void PPCCodeGenerator::generateLoadu(PPCInstruction instr) {
	generator.loadMem32(RSI, RDI, REG(instr.rA()));
	generator.addRegImm32(RSI, instr.d());
	generateLoadAccess<T>(instr.rD(), false);
	generator.addMemImm32(RDI, REG(instr.rA()), instr.d());
	endInstr();
}

template <class T>
void PPCCodeGenerator::generateLoadx(PPCInstruction instr) {
	generateAddressX(instr);
	generateLoadAccess<T>(instr.rD(), false);
	endInstr();
}

template <class T>
void PPCCodeGenerator::generateStore(PPCInstruction instr) {
	generateAddressD(instr);
	generateStoreAccess<T>(instr.rS(), false);
	endInstr();
}

template <class T>
void PPCCodeGenerator::generateStoreu(PPCInstruction instr) {
	generator.loadMem32(RSI, RDI, REG(instr.rA()));
	generator.addRegImm32(RSI, instr.d());
	generateStoreAccess<T>(instr.rS(), false);
	generator.addMemImm32(RDI, REG(instr.rA()), instr.d());
	endInstr();
}

template <class T>
void PPCCodeGenerator::generateStorex(PPCInstruction instr) {
	generateAddressX(instr);
	generateStoreAccess<T>(instr.rS(), false);
	endInstr();
}

void PPCCodeGenerator::generateLwbrx(PPCInstruction instr) {
	generateAddressX(instr);
	generateLoadAccess<uint32_t>(instr.rD(), true);
	endInstr();
}

void PPCCodeGenerator::generateStwbrx(PPCInstruction instr) {
	generateAddressX(instr);
	generateStoreAccess<uint32_t>(instr.rS(), true);
	endInstr();
}

// Jumps over the rest of the branch if the condition (bo, bi) is false. The
// CTR is decremented like in the opcode 16 fast path. Returns the positions
// of the jumps that have to be patched to the not taken path.
int PPCCodeGenerator::generateConditionCheck(PPCInstruction instr, size_t *jumps) {
	int count = 0;
	int bo = instr.bo();
	if (!(bo & 4)) {
		generator.decMem32(RDI, SPR(CTR));
		jumps[count++] = generator.jumpIfRel32(bo & 2 ? COND_NE : COND_E);
	}
	if (!(bo & 0x10)) {
		generator.bitTestMem32(RDI, CR, 31 - instr.bi());
		jumps[count++] = generator.jumpIfRel32(bo & 8 ? COND_AE : COND_B);
	}
	return count;
}

// The branch is taken: continue at the target if it is in the page and the
// budget allows it, else leave the page
void PPCCodeGenerator::generateBranchTaken(bool absolute, int displacement) {
	generator.decReg32(RBX);
	if (absolute) {
		generator.movImm32(RAX, displacement);
		jumpTo(TO_CHAIN_ABSOLUTE, 0);
		return;
	}

	int target = index * 4 + displacement;
	if (target >= 0 && target < 0x1000) {
		jumpIf(COND_NE, TO_LABEL, target / 4);
	}
	generator.movImm32(RAX, target);
	jumpTo(TO_CHAIN, 0);
}

void PPCCodeGenerator::generateB(PPCInstruction instr) {
	if (instr.lk()) {
		loadNextPC(RAX);
		generator.storeMem32(RDI, SPR(LR), RAX);
	}
	generateBranchTaken(instr.aa(), instr.li());
}

void PPCCodeGenerator::generateBc(PPCInstruction instr) {
	if (instr.lk()) {
		loadNextPC(RAX);
		generator.storeMem32(RDI, SPR(LR), RAX);
	}
	
	size_t jumps[2];
	int count = generateConditionCheck(instr, jumps);
	generateBranchTaken(instr.aa(), instr.bd());
	for (int i = 0; i < count; i++) {
		generator.patchRel32(jumps[i], generator.tell());
	}
	endInstr();
}

// bclr and bcctr (bcctr with CTR decrement is an invalid form; like the
// interpreter, it branches to the decremented CTR). A target in the same page
// is reached through the label table while the budget allows it; a target
// with the low bits set leaves the page like before (the interpreter keeps
// them in the pc).
void PPCCodeGenerator::generateBranchSpr(PPCInstruction instr, uint32_t spr) {
	size_t jumps[2];
	int count = generateConditionCheck(instr, jumps);
	generator.loadMem32(RAX, RDI, spr);
	if (instr.lk()) {
		loadNextPC(RDX);
		generator.storeMem32(RDI, SPR(LR), RDX);
	}
	generator.decReg32(RBX);
	size_t budgetEnd = generator.jumpIfRel32(COND_E);
	
	// EDX = page offset of the target
	generator.movReg32(RDX, RAX);
	generator.subRegMem32(RDX, RDI, PAGEBASE);
	generator.movReg32(RCX, RDX);
	generator.andImm32(RCX, 0xFFFFF003);
	size_t otherPage = generator.jumpIfRel32(COND_NE);
	
	generator.shrImm32(RDX, 2);
	generator.imulRegImm32(RDX, RDX, 5);
	generator.leaRip64(RCX);
	Fixup fixup = {generator.tell() - 4, TO_LABEL_TABLE, 0};
	fixups.push_back(fixup);
	generator.addRegReg64(RCX, RDX);
	generator.jumpReg64(RCX);
	
	generator.patchRel32(budgetEnd, generator.tell());
	generator.patchRel32(otherPage, generator.tell());
	jumpTo(TO_CHAIN_ABSOLUTE, 0);
	for (int i = 0; i < count; i++) {
		generator.patchRel32(jumps[i], generator.tell());
	}
	endInstr();
}

void PPCCodeGenerator::generateBclr(PPCInstruction instr) {
	generateBranchSpr(instr, SPR(LR));
}

void PPCCodeGenerator::generateBcctr(PPCInstruction instr) {
	generateBranchSpr(instr, SPR(CTR));
}

void PPCCodeGenerator::generateAddi(PPCInstruction instr) {
	if (instr.rA()) {
		generator.loadMem32(RAX, RDI, REG(instr.rA()));
		generator.addRegImm32(RAX, instr.simm());
		generator.storeMem32(RDI, REG(instr.rD()), RAX);
	}
	else {
		generator.storeMemImm32(RDI, REG(instr.rD()), instr.simm());
	}
	endInstr();
}

void PPCCodeGenerator::generateAddis(PPCInstruction instr) {
	if (instr.rA()) {
		generator.loadMem32(RAX, RDI, REG(instr.rA()));
		generator.addRegImm32(RAX, instr.simm() << 16);
		generator.storeMem32(RDI, REG(instr.rD()), RAX);
	}
	else {
		generator.storeMemImm32(RDI, REG(instr.rD()), instr.simm() << 16);
	}
	endInstr();
}

// EAX holds the result: store it to rD and update CR0 if rc
void PPCCodeGenerator::generateResult(int reg, bool rc) {
	generator.storeMem32(RDI, REG(reg), RAX);
	if (rc) {
		generator.testReg32(RAX, RAX);
		generateCRField(0, true);
	}
	endInstr();
}

// Sets LT, GT and EQ of a CR field from the flags of a compare (or test),
// keeps SO (like the interpreter, which never copies XER[SO]).
// Clobbers ECX and EDX.
void PPCCodeGenerator::generateCRField(int field, bool isSigned) {
	int shift = 4 * field;
	generator.movImm32(RCX, PPCCore::EQ >> shift);
	generator.movImm32(RDX, PPCCore::GT >> shift);
	generator.cmov(isSigned ? COND_G : COND_A, RCX, RDX);
	generator.movImm32(RDX, PPCCore::LT >> shift);
	generator.cmov(isSigned ? COND_L : COND_B, RCX, RDX);
	generator.loadMem32(RDX, RDI, CR);
	generator.andImm32(RDX, ~(0xE0000000 >> shift));
	generator.orReg32(RDX, RCX);
	generator.storeMem32(RDI, CR, RDX);
}

void PPCCodeGenerator::generateCompare(PPCInstruction instr, bool isSigned, bool immediate) {
	generator.loadMem32(RAX, RDI, REG(instr.rA()));
	if (immediate) {
		generator.compareImm32(RAX, isSigned ? instr.simm() : instr.uimm());
	}
	else {
		generator.cmpRegMem32(RAX, RDI, REG(instr.rB()));
	}
	generateCRField(instr.crfD(), isSigned);
	endInstr();
}

void PPCCodeGenerator::generateRlwimi(PPCInstruction instr) {
	uint32_t mask = genmask(instr.mb(), instr.me());
	
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.rolImm32(RAX, instr.sh());
	generator.andImm32(RAX, mask);
	generator.loadMem32(RDX, RDI, REG(instr.rA()));
	generator.andImm32(RDX, ~mask);
	generator.orReg32(RAX, RDX);
	generateResult(instr.rA(), instr.rc());
}

void PPCCodeGenerator::generateRlwinm(PPCInstruction instr) {
	uint32_t mask = genmask(instr.mb(), instr.me());
	
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.rolImm32(RAX, instr.sh());
	generator.andImm32(RAX, mask);
	generateResult(instr.rA(), instr.rc());
}

void PPCCodeGenerator::generateRlwnm(PPCInstruction instr) {
	uint32_t mask = genmask(instr.mb(), instr.me());
	
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.loadMem32(RCX, RDI, REG(instr.rB()));
	generator.rolReg32(RAX);
	generator.andImm32(RAX, mask);
	generateResult(instr.rA(), instr.rc());
}

void PPCCodeGenerator::generateOri(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.orImm32(RAX, instr.uimm());
	generateResult(instr.rA(), false);
}

void PPCCodeGenerator::generateOris(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.orImm32(RAX, instr.uimm() << 16);
	generateResult(instr.rA(), false);
}

void PPCCodeGenerator::generateXori(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.xorImm32(RAX, instr.uimm());
	generateResult(instr.rA(), false);
}

void PPCCodeGenerator::generateXoris(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.xorImm32(RAX, instr.uimm() << 16);
	generateResult(instr.rA(), false);
}

void PPCCodeGenerator::generateAndi(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.andImm32(RAX, instr.uimm());
	generateResult(instr.rA(), true);
}

void PPCCodeGenerator::generateAndis(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.andImm32(RAX, instr.uimm() << 16);
	generateResult(instr.rA(), true);
}

void PPCCodeGenerator::generateLogical(PPCInstruction instr, LogicalOp op) {
	if (op == LOGIC_ANDC || op == LOGIC_ORC) {
		generator.loadMem32(RAX, RDI, REG(instr.rB()));
		generator.notReg32(RAX);
		if (op == LOGIC_ANDC) generator.andRegMem32(RAX, RDI, REG(instr.rS()));
		else generator.orRegMem32(RAX, RDI, REG(instr.rS()));
	}
	else {
		generator.loadMem32(RAX, RDI, REG(instr.rS()));
		if (op == LOGIC_AND || op == LOGIC_NAND) generator.andRegMem32(RAX, RDI, REG(instr.rB()));
		else if (op == LOGIC_OR || op == LOGIC_NOR) generator.orRegMem32(RAX, RDI, REG(instr.rB()));
		else generator.xorRegMem32(RAX, RDI, REG(instr.rB()));
		if (op == LOGIC_NAND || op == LOGIC_NOR || op == LOGIC_EQV) {
			generator.notReg32(RAX);
		}
	}
	generateResult(instr.rA(), instr.rc());
}

void PPCCodeGenerator::generateExts(PPCInstruction instr, bool byte) {
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	if (byte) generator.movsx8(RAX, RAX);
	else generator.movsx16(RAX, RAX);
	generateResult(instr.rA(), instr.rc());
}

void PPCCodeGenerator::generateAdd(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rA()));
	generator.addRegMem32(RAX, RDI, REG(instr.rB()));
	generateResult(instr.rD(), instr.rc());
}

void PPCCodeGenerator::generateSubf(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rB()));
	generator.subRegMem32(RAX, RDI, REG(instr.rA()));
	generateResult(instr.rD(), instr.rc());
}

void PPCCodeGenerator::generateNeg(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rA()));
	generator.negReg32(RAX);
	generateResult(instr.rD(), instr.rc());
}

void PPCCodeGenerator::generateMullw(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rA()));
	generator.imulRegMem32(RAX, RDI, REG(instr.rB()));
	generateResult(instr.rD(), instr.rc());
}

void PPCCodeGenerator::generateMulli(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, REG(instr.rA()));
	generator.imulRegImm32(RAX, RAX, instr.simm());
	generateResult(instr.rD(), false);
}

// XER[CA] = carry flag. Clobbers ECX and EDX.
void PPCCodeGenerator::generateCarryUpdate() {
	generator.sbbRegReg32(RCX, RCX);
	generator.andImm32(RCX, PPCCore::CA);
	generator.loadMem32(RDX, RDI, SPR(XER));
	generator.andImm32(RDX, ~PPCCore::CA);
	generator.orReg32(RDX, RCX);
	generator.storeMem32(RDI, SPR(XER), RDX);
}

void PPCCodeGenerator::generateAddic(PPCInstruction instr, bool rc) {
	generator.loadMem32(RAX, RDI, REG(instr.rA()));
	generator.addRegImm32(RAX, instr.simm());
	generateCarryUpdate();
	generateResult(instr.rD(), rc);
}

void PPCCodeGenerator::generateSubfic(PPCInstruction instr) {
	// ~rA + simm + 1 carries if simm >= rA (unsigned), i.e. if simm - rA
	// does not borrow
	generator.movImm32(RAX, instr.simm());
	generator.subRegMem32(RAX, RDI, REG(instr.rA()));
	generator.flipCarry();
	generateCarryUpdate();
	generateResult(instr.rD(), false);
}

void PPCCodeGenerator::generateSrawi(PPCInstruction instr) {
	int sh = instr.sh();
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	if (sh) {
		// CA = rS < 0 and one of the shifted out bits is set
		generator.movReg32(RCX, RAX);
		generator.sarImm32(RCX, 31);
		generator.andReg32(RCX, RAX);
		generator.andImm32(RCX, (1u << sh) - 1);
		generator.sarImm32(RAX, sh);
		generator.negReg32(RCX); // CF = ECX != 0
		generateCarryUpdate();
	}
	else {
		generator.andMemImm32(RDI, SPR(XER), ~PPCCore::CA);
	}
	generateResult(instr.rA(), instr.rc());
}

void PPCCodeGenerator::generateCrLogical(PPCInstruction instr, CrOp op) {
	// EAX = bit crbA, ECX = bit crbB (in bit 0)
	generator.loadMem32(RDX, RDI, CR);
	generator.movReg32(RAX, RDX);
	if (31 - instr.crbA()) generator.shrImm32(RAX, 31 - instr.crbA());
	generator.movReg32(RCX, RDX);
	if (31 - instr.crbB()) generator.shrImm32(RCX, 31 - instr.crbB());
	if (op == CR_ANDC || op == CR_ORC) generator.notReg32(RCX);
	if (op == CR_AND || op == CR_NAND || op == CR_ANDC) generator.andReg32(RAX, RCX);
	else if (op == CR_OR || op == CR_NOR || op == CR_ORC) generator.orReg32(RAX, RCX);
	else generator.xorReg32(RAX, RCX);
	if (op == CR_NAND || op == CR_NOR || op == CR_EQV) generator.notReg32(RAX);
	generator.andImm32(RAX, 1);
	if (31 - instr.crbD()) generator.shlImm32(RAX, 31 - instr.crbD());
	generator.andImm32(RDX, ~(0x80000000u >> instr.crbD()));
	generator.orReg32(RDX, RAX);
	generator.storeMem32(RDI, CR, RDX);
	endInstr();
}

void PPCCodeGenerator::generateMfcr(PPCInstruction instr) {
	generator.loadMem32(RAX, RDI, CR);
	generateResult(instr.rD(), false);
}

void PPCCodeGenerator::generateMtcrf(PPCInstruction instr) {
	uint32_t mask = 0;
	for (int i = 7; i >= 0; i--) {
		mask <<= 4;
		if (instr.crm() & (1 << i)) {
			mask |= 0xF;
		}
	}
	
	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.andImm32(RAX, mask);
	generator.loadMem32(RDX, RDI, CR);
	generator.andImm32(RDX, ~mask);
	generator.orReg32(RDX, RAX);
	generator.storeMem32(RDI, CR, RDX);
	endInstr();
}

// The time base and the decrementer: they advance with the instructions
// (PPCProcessor::updateTimer)
static bool isTimeSpr(PPCCore::SPR spr) {
	return spr == PPCCore::TBL || spr == PPCCore::TBU || spr == PPCCore::DEC;
}

// The SPRs that mfspr / mtspr read and write without side effects (see
// PPCInstr_mfspr and PPCInstr_mtspr)
bool PPCCodeGenerator::isPlainSpr(PPCCore::SPR spr, bool write) {
	if (!write) {
		return spr != PPCCore::SCR && !isTimeSpr(spr);
	}

	static const PPCCore::SPR plain[] = {
		PPCCore::LR, PPCCore::CTR, PPCCore::XER, PPCCore::SRR0, PPCCore::SRR1,
		PPCCore::DAR, PPCCore::DSISR, PPCCore::SPRG0, PPCCore::SPRG1,
		PPCCore::SPRG2, PPCCore::SPRG3
	};
	for (PPCCore::SPR other : plain) {
		if (spr == other) return true;
	}
	return spr >= PPCCore::GQR0 && spr < PPCCore::GQR0 + 8;
}

void PPCCodeGenerator::generateMfspr(PPCInstruction instr) {
	PPCCore::SPR spr = convertSpr(instr.spr());
	if (isTimeSpr(spr)) {
		generateTimed(instr, false);
		return;
	}
	if (!isPlainSpr(spr, false)) {
		generateIsolated(instr);
		return;
	}

	generator.loadMem32(RAX, RDI, offsetof(PPCProcessor, core.sprs) + spr * 4);
	generateResult(instr.rD(), false);
}

void PPCCodeGenerator::generateMtspr(PPCInstruction instr) {
	PPCCore::SPR spr = convertSpr(instr.spr());
	if (isTimeSpr(spr)) {
		generateTimed(instr, true);
		return;
	}
	if (!isPlainSpr(spr, true)) {
		generateIsolated(instr);
		return;
	}

	generator.loadMem32(RAX, RDI, REG(instr.rS()));
	generator.storeMem32(RDI, offsetof(PPCProcessor, core.sprs) + spr * 4, RAX);
	endInstr();
}
