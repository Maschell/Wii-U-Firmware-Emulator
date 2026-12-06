#pragma once

#include "physicalmemory.h"
#include "config.h"

#include "common/platform.h"

#include <cstdint>


class PPCProcessor;

// Translated code of the PPC cores, one block of code per physical page
// (ppccodegenerator.h describes the code). The code of a page can be entered
// at every instruction and runs until the instruction budget of the
// processor (PPCProcessor::jitBudget) is used up, a branch leaves the page,
// an exception is raised or the page ends.
class PPCJIT {
public:
	typedef void (*Entry)(PPCProcessor *cpu, char *hostPage) JIT_ABI;
	
	PPCJIT(PhysicalMemory *physmem);
	~PPCJIT();
	
	void reset();
	
	// Drops the code of the physical page that contains addr
	void invalidateBlock(uint32_t addr);
	void invalidate();
	
	// The entry point of the instruction at physical address addr
	Entry lookup(uint32_t addr) {
		char *code = table[addr >> 12];
		if (!code) {
			code = generateCode(addr & ~0xFFF);
		}
		return (Entry)(code + 5 * ((addr & 0xFFF) >> 2));
	}
	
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
};
