
#pragma once

#include "cpu/arm/arminstruction.h"
#include "cpu/x86codegenerator.h"
#include "physicalmemory.h"
#include "config.h"

#include <cstdint>


class ARMProcessor;


// Translates a page of ARM code (1024 instructions) to x86-64. The code
// starts with two tables of 5 byte jumps, one per instruction:
// - entryOffset: runs one instruction (ARMProcessor::step). Before the call the
//   pc was moved to the next instruction. Also called by the blocks.
// - blockOffset: runs instructions until the budget (ARMProcessor::jitBudget)
//   is used up (ARMProcessor::stepBlock, entered through the code of
//   generateEnter). Every instruction does what step does: it compares its
//   word in memory with the translated one, writes the history and moves the
//   pc. Branches go on in the same page or, through ARMProcessor::jitChain,
//   in another one. The code returns when the mode or the Thumb bit
//   changed, behind an instruction that may change the state it depends on
//   (Kind::STATE) and, with jitCodeChanged set, before a changed word.
// In the blocks RBP = processor and RBX = budget.
class ARMCodeGenerator {
public:
	static const int BLOCK_TABLE = 0x400 * 5;

	static uint32_t blockOffset(uint32_t addr) {
		return BLOCK_TABLE + 5 * ((addr & 0xFFF) >> 2);
	}

	ARMCodeGenerator();

	// Code that enters a block: void (ARMProcessor *cpu, char *entry)
	void generateEnter();
	
	char *get();
	char *getBuffer() { return generator.get(); } // after generateEnter
	size_t size();
	
	void generate(uint32_t value);
	
private:
	// What a block has to do after an instruction
	enum class Kind {
		PLAIN, // goes on with the next instruction
		JUMP, // may have changed the pc (branch, load, exception)
		STATE // return to the processor
	};

	static Kind classify(ARMInstruction instr);
	void generateBlocks();
	void generateBlockLeave();

	void generateReadReg(Register target, int reg);
	void generateReadShifted(Register target, ARMInstruction instr, bool s);
	void generateReadShiftedReg(Register target, ARMInstruction instr, bool s);
	void generateReadShiftedImm(Register target, ARMInstruction instr, bool s);
	
	void generateFlagsUpdate(Register reg);
	void generateCarryUpdate(); // 14 bytes
	void generateOverflowUpdate();
	void generateOverflowUpdateInv();
	
	void generateAddImm(Register reg, uint32_t imm, bool s);
	void generateAddImmCarry(Register reg, uint32_t imm, bool s);
	void generateAddReg(Register reg, Register other, bool s);
	void generateAddRegCarry(Register reg, Register other, bool s);
	
	void generateSubImm(Register reg, uint32_t imm, bool s);
	void generateSubImmCarry(Register reg, uint32_t imm, bool s);
	void generateSubReg(Register reg, Register other, bool s);
	void generateSubRegCarry(Register reg, Register other, bool s);
	
	void generateInstr(ARMInstruction instr);
	void generateCondition(ARMInstruction instr); // up to 23 bytes
	void generateUnimplemented(ARMInstruction instr);
	void generateError(ARMInstruction instr);
	void generateUndefined();
	void generateSoftwareInterrupt();
	void generateBranch(ARMInstruction instr);
	void generateBranchExchange(ARMInstruction instr);
	void generateBranchLinkExchange(ARMInstruction instr);
	void generateReadStatusReg(ARMInstruction instr);
	void generateDataProcessingImm(ARMInstruction instr);
	void generateDataProcessingReg(ARMInstruction instr);
	void generateLoadStoreImm(ARMInstruction instr);
	void generateLoadStoreReg(ARMInstruction instr);
	void generateLoadStoreMultiple(ARMInstruction instr);
	
	template <class T>
	void generateLoadStore(ARMInstruction instr, bool exchange);
	
	X86CodeGenerator generator;
	uint32_t offsets[0x400];
	uint32_t words[0x400];
	int index;
};
