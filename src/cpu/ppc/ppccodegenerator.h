#pragma once

#include "cpu/ppc/ppcinstruction.h"
#include "cpu/ppc/ppccore.h"
#include "cpu/x86codegenerator.h"
#include "physicalmemory.h"
#include "config.h"

#include <vector>
#include <cstdint>


class PPCProcessor;


// Translates a physical page of PPC code (1024 instructions) to x86-64. The
// code starts with a 5 byte jump per instruction (the entry points). It is
// entered through the code of generateEnter (PPCJIT::enter, System V ABI).
// Before the call the processor sets jitPageBase (virtual address of the
// page), jitBudget (instructions that may run, at least 1) and jitHostPage
// (host address of the physical page). In the code
//   RDI = processor, RBX = budget, RBP = host address of the page,
// everything else is scratch; the PPC registers stay in memory.
//
// The code of an instruction falls through to the next one. Every
// instruction first compares its word in memory with the word it was
// translated from (checkCode). After an instruction the budget is decremented;
// the code returns when it is 0, before and after an instruction that
// changes the state the code depends on (generateIsolated), or when an
// instruction raised an exception, with core.pc set to the next instruction.
// Branches to the same page jump directly to the target while the budget
// allows it (blr/bctr through the label table, a 5 byte jump per instruction
// after the entry table), branches to another page and the end of the page
// go on in the code of that page if it is in PPCProcessor::jitChain.
// jitBudget then tells how many instructions ran. If a word changed, the code
// returns before that instruction with jitCodeChanged set (jitHostPage is the
// page). Instructions that read or write the time base or the decrementer end
// the slice (jitSliceEnd, generateTimed).
class PPCCodeGenerator {
public:
	PPCCodeGenerator();
	
	char *get();
	size_t size();
	
	void generatePage(const uint32_t *words);
	void generateEnter();
	
private:
	enum FixupKind {
		TO_LABEL, TO_NEXT_STUB, TO_MISMATCH_STUB, TO_EXCEPTION, TO_EXIT,
		TO_MISMATCH, TO_LABEL_TABLE, TO_CHAIN, TO_CHAIN_ABSOLUTE, TO_TIMED
	};
	
	struct Fixup {
		size_t pos;
		FixupKind kind;
		int index;
	};
	
	enum LogicalOp {
		LOGIC_AND, LOGIC_OR, LOGIC_XOR, LOGIC_NAND, LOGIC_NOR, LOGIC_EQV,
		LOGIC_ANDC, LOGIC_ORC
	};
	
	enum CrOp {
		CR_AND, CR_OR, CR_XOR, CR_NAND, CR_NOR, CR_EQV, CR_ANDC, CR_ORC
	};
	
	void generateInstr(PPCInstruction instr);
	void generateError(PPCInstruction instr);
	void generateUnimplemented(PPCInstruction instr);
	void generateIsolated(PPCInstruction instr);
	void generateTimed(PPCInstruction instr, bool write);
	void generateTailCall(PPCInstruction instr);
	void generateLeave();
	
	void jumpTo(FixupKind kind, int index);
	void jumpIf(Condition cond, FixupKind kind, int index);
	void loadNextPC(Register reg);
	void endInstr();
	void callHelper(uint64_t func);
	void callMemoryHelper(uint64_t func);
	
	void generateAddressD(PPCInstruction instr);
	void generateAddressX(PPCInstruction instr);
	void generateResult(int reg, bool rc);
	void generateCRField(int field, bool isSigned);
	void generateCarryUpdate();
	
	int generateConditionCheck(PPCInstruction instr, size_t *jumps);
	void generateBc(PPCInstruction instr);
	void generateB(PPCInstruction instr);
	void generateBranchTaken(bool absolute, int displacement);
	void generateBranchSpr(PPCInstruction instr, uint32_t spr);
	void generateBclr(PPCInstruction instr);
	void generateBcctr(PPCInstruction instr);
	
	void generateAddi(PPCInstruction instr);
	void generateAddis(PPCInstruction instr);
	void generateAddic(PPCInstruction instr, bool rc);
	void generateSubfic(PPCInstruction instr);
	void generateMulli(PPCInstruction instr);
	void generateCompare(PPCInstruction instr, bool isSigned, bool immediate);
	void generateRlwimi(PPCInstruction instr);
	void generateRlwinm(PPCInstruction instr);
	void generateRlwnm(PPCInstruction instr);
	void generateOri(PPCInstruction instr);
	void generateOris(PPCInstruction instr);
	void generateXori(PPCInstruction instr);
	void generateXoris(PPCInstruction instr);
	void generateAndi(PPCInstruction instr);
	void generateAndis(PPCInstruction instr);
	
	void generateLogical(PPCInstruction instr, LogicalOp op);
	void generateExts(PPCInstruction instr, bool byte);
	void generateAdd(PPCInstruction instr);
	void generateSubf(PPCInstruction instr);
	void generateNeg(PPCInstruction instr);
	void generateMullw(PPCInstruction instr);
	void generateSrawi(PPCInstruction instr);
	void generateCrLogical(PPCInstruction instr, CrOp op);
	void generateMfcr(PPCInstruction instr);
	void generateMtcrf(PPCInstruction instr);
	bool isPlainSpr(PPCCore::SPR spr, bool write);
	void generateMfspr(PPCInstruction instr);
	void generateMtspr(PPCInstruction instr);
	
	void generateLwbrx(PPCInstruction instr);
	void generateStwbrx(PPCInstruction instr);
	
	int generateTranslate(bool write, size_t *slow);
	template <class T> void generateLoadAccess(int reg, bool reverse);
	template <class T> void generateStoreAccess(int reg, bool reverse);
	template <class T> void generateLoad(PPCInstruction instr);
	template <class T> void generateLoadu(PPCInstruction instr);
	template <class T> void generateLoadx(PPCInstruction instr);
	template <class T> void generateStore(PPCInstruction instr);
	template <class T> void generateStoreu(PPCInstruction instr);
	template <class T> void generateStorex(PPCInstruction instr);
	
	#if METRICS
	void generateMetricsUpdate(PPCInstruction instr);
	#endif

	X86CodeGenerator generator;
	size_t codeSize;
	
	int index; // of the instruction that is translated
	bool isolatedInstr; // set by generateIsolated / generateError
	bool isolated[0x400];
	
	size_t labels[0x400]; // fall through and branch target
	size_t entries[0x400]; // entry point (after the exit of an isolated instruction)
	size_t nextStubs[0x400];
	size_t mismatchStubs[0x400];
	size_t exceptionExit;
	size_t exitCommon;
	size_t mismatchCommon;
	size_t chainCommon;
	size_t chainAbsolute;
	size_t timedCommon;
	
	std::vector<Fixup> fixups;
};
