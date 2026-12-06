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
// code starts with a 5 byte jump per instruction (the entry points), called
// as void (PPCProcessor *cpu, char *hostPage) with the System V ABI. Before
// the call the processor sets jitPageBase (virtual address of the page),
// jitBudget (instructions that may run, at least 1) and jitHostPage (host
// address of the physical page, also passed in RSI).
//
// The code of an instruction falls through to the next one. Every
// instruction first compares its word in memory with the word it was
// translated from (checkCode). After an instruction jitBudget is decremented;
// the code returns when it is 0, when a branch leaves the page, when an
// instruction raised an exception or at the end of the page, with core.pc
// set to the next instruction. Branches to the same page jump directly to the
// target while the budget allows it (blr/bctr through the label table, a 5
// byte jump per instruction after the entry table). jitBudget then tells how many
// instructions ran. If a word changed, the code returns before that
// instruction with jitCodeChanged set.
class PPCCodeGenerator {
public:
	// memBase: host address of physical address 0 (PhysicalMemory)
	PPCCodeGenerator(char *memBase);
	
	char *get();
	size_t size();
	
	void generatePage(const uint32_t *words);
	
private:
	enum FixupKind {
		TO_LABEL, TO_NEXT_STUB, TO_MISMATCH_STUB, TO_EXCEPTION, TO_EXIT,
		TO_MISMATCH, TO_LABEL_TABLE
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
	bool isPlainSpr(PPCInstruction instr, bool write);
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
	char *memBase;
	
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
	
	std::vector<Fixup> fixups;
};
