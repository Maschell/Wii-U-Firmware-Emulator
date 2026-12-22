#pragma once

#include "physicalmemory.h"
#include "config.h"

#include "common/platform.h"

#include <cstdint>


class PPCProcessor;

// Translated code of the PPC cores, one block of code per physical page
// (ppccodegenerator.h describes the code). The code of a page can be entered
// at every instruction; it goes on in the code of other pages through
// PPCProcessor::jitChain.
class PPCJIT {
public:
	// Runs the code at entry until it leaves (PPCCodeGenerator::generateEnter)
	typedef void (*Enter)(PPCProcessor *cpu, char *hostPage, char *entry) JIT_ABI;
	Enter enter;
	
	PPCJIT(PhysicalMemory *physmem);
	~PPCJIT();
	
	void reset();
	
	// Drops the code of the physical page that contains addr
	void invalidateBlock(uint32_t addr);
	void invalidate();
	
	// The code of the page that contains the physical address addr; the entry
	// point of an instruction is entryOffset(addr) behind it
	char *lookup(uint32_t addr) {
		char *code = table[addr >> 12];
		if (!code) {
			code = generateCode(addr & ~0xFFF);
		}
		return code;
	}

	static uint32_t entryOffset(uint32_t addr) {
		return 5 * ((addr & 0xFFF) >> 2);
	}

	// Counts the pages that were dropped: a pointer to code
	// (PPCProcessor::jitChain) is only valid as long as it stays the same
	uint64_t generation;

	#if STATS
	uint64_t instrsExecuted; // without the ones that ran in the interpreter
	uint64_t instrsCompiled;
	uint64_t instrSize;
	uint64_t blocks; // calls into the code (PPCProcessor::execute)
	uint64_t budgetEnds; // blocks that ended because the budget was used up
	uint64_t codeChanges; // pages translated again because a word changed
	#endif
	
private:
	char *generateCode(uint32_t addr);
	
	PhysicalMemory *physmem;
	
	char **table;
	uint32_t *sizes;
	uint32_t enterSize;
};
