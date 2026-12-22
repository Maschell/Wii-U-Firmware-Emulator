#include "cpu/ppc/ppcjit.h"
#include "cpu/ppc/ppccodegenerator.h"

#include "common/exceptions.h"
#include "common/endian.h"

#include <cstring>


PPCJIT::PPCJIT(PhysicalMemory *physmem) {
	this->physmem = physmem;
	
	table = new char *[0x100000]();
	sizes = new uint32_t[0x100000]();
	generation = 0;

	PPCCodeGenerator generator;
	generator.generateEnter();
	enterSize = generator.size();
	enter = (Enter)exec_alloc(enterSize);
	if (!enter) {
		runtime_error("Failed to allocate memory for generated code");
	}
	memcpy((void *)enter, generator.get(), enterSize);
	
	#if STATS
	instrsExecuted = 0;
	instrsCompiled = 0;
	instrSize = 0;
	blocks = 0;
	budgetEnds = 0;
	codeChanges = 0;
	#endif
}

PPCJIT::~PPCJIT() {
	invalidate();
	delete[] table;
	delete[] sizes;
	exec_free((void *)enter, enterSize);
}

void PPCJIT::reset() {
	invalidate();
	
	#if STATS
	instrsCompiled = 0;
	instrsExecuted = 0;
	blocks = 0;
	budgetEnds = 0;
	codeChanges = 0;
	#endif
}

void PPCJIT::invalidateBlock(uint32_t addr) {
	int index = addr >> 12;
	if (table[index]) {
		generation++;
		exec_free(table[index], sizes[index]);
		table[index] = nullptr;
		
		#if STATS
		instrSize -= sizes[index];
		#endif
	}
}

void PPCJIT::invalidate() {
	generation++;
	for (int i = 0; i < 0x100000; i++) {
		if (table[i]) {
			exec_free(table[i], sizes[i]);
			table[i] = nullptr;
		}
	}
	
	#if STATS
	instrSize = 0;
	#endif
}

char *PPCJIT::generateCode(uint32_t addr) {
	if (isHardware(addr)) {
		runtime_error("PPC instruction fetch from MMIO: 0x%08X", addr);
	}
	
	uint32_t words[0x400];
	for (int i = 0; i < 0x400; i++) {
		words[i] = physmem->read<uint32_t>(addr + i * 4);
	}
	
	PPCCodeGenerator generator;
	generator.generatePage(words);
	
	size_t size = generator.size();
	char *code = (char *)exec_alloc(size);
	if (!code) {
		runtime_error("Failed to allocate memory for generated code");
	}
	memcpy(code, generator.get(), size);
	
	table[addr >> 12] = code;
	sizes[addr >> 12] = size;
	
	#if STATS
	instrsCompiled += 0x400;
	instrSize += size;
	#endif
	
	return code;
}
