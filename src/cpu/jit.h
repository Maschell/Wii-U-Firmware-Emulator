
#pragma once

#include "cpu/processor.h"

#include "physicalmemory.h"
#include "config.h"

#include "common/exceptions.h"
#include "common/platform.h"

#include <cstring>
#include <cstdlib>
#include <cstdint>


template <class TGenerator, class TValue>
class JIT {
public:
	typedef void *(*JITEntryFunc)(Processor *cpu) JIT_ABI;
	
	// checkCode: before an instruction runs, compare it with the word it was
	// translated from and translate its page again if the word changed. Code
	// that was written as data without an instruction cache invalidation
	// (e.g. the IOSU kernel filling a new thread stack) then runs as it is in
	// memory, as it does on the console once the old lines have left the
	// instruction cache, instead of the old translation staying for good.
	JIT(PhysicalMemory *physmem, Processor *cpu, bool checkCode = false) {
		this->physmem = physmem;
		this->cpu = cpu;
		this->checkCode = checkCode;
		generation = 0;
		
		memset(table, 0, sizeof(table));
		memset(words, 0, sizeof(words));
		memset(sizes, 0, sizeof(sizes));
	}
	
	void reset() {
		invalidate();
		
		#if STATS
		instrsCompiled = 0;
		instrsExecuted = 0;
		#endif
	}
	
	void invalidateBlock(uint32_t addr) {
		int index = addr >> 12;
		if (table[index]) {
			generation++;
			exec_free(table[index], sizes[index]);
			table[index] = nullptr;
			delete[] words[index];
			words[index] = nullptr;
			
			#if STATS
			instrSize -= sizes[index];
			#endif
		}
	}
	
	void invalidate() {
		generation++;
		for (int i = 0; i < 0x100000; i++) {
			if (table[i]) {
				exec_free(table[i], sizes[i]);
				table[i] = nullptr;
				delete[] words[i];
				words[i] = nullptr;
			}
		}
		
		#if STATS
		instrSize = 0;
		#endif
	}
	
	// The code of the page that contains the physical address pc (for the
	// blocks of ARMCodeGenerator, which check the words themselves)
	char *lookup(uint32_t pc) {
		char *&target = table[pc >> 12];
		if (!target) {
			target = generateCode(pc & ~0xFFF);
		}
		return target;
	}

	// Counts the pages that were dropped: a pointer to code is only valid as
	// long as it stays the same
	uint64_t generation;

	void execute(uint32_t pc) {
		char *target = table[pc >> 12];
		if (target && checkCode) {
			if (physmem->read<TValue>(pc) != words[pc >> 12][(pc & 0xFFF) / sizeof(TValue)]) {
				invalidateBlock(pc);
				target = nullptr;
			}
		}
		if (!target) {
			target = generateCode(pc & ~0xFFF);
			table[pc >> 12] = target;
		}
		
		target = target + 5 * ((pc & 0xFFF) / sizeof(TValue));
		
		#if STATS
		instrsExecuted++;
		#endif
		
		((JITEntryFunc)target)(cpu);
	}
	
	#if STATS
	uint64_t instrsExecuted;
	uint64_t instrsCompiled;
	uint64_t instrSize;
	#endif
	
private:
	char *generateCode(uint32_t pc) {
		TValue *code = nullptr;
		if (checkCode) {
			code = new TValue[0x1000 / sizeof(TValue)];
			words[pc >> 12] = code;
		}
		
		TGenerator generator;
		for (int offs = 0; offs < 0x1000; offs += sizeof(TValue)) {
			TValue value = physmem->read<TValue>(pc + offs);
			if (code) code[offs / sizeof(TValue)] = value;
			generator.generate(value);
		}
		
		#if STATS
		instrsCompiled += 0x1000 / sizeof(TValue);
		instrSize += generator.size();
		#endif
		
		char *buffer = generator.get();
		size_t size = generator.size();
		
		sizes[pc >> 12] = size;
		
		char *jit = (char *)exec_alloc(size);
		if (!jit) {
			runtime_error("Failed to allocate memory for generated code");
		}
		memcpy(jit, buffer, size);
		return jit;
	}
	
	PhysicalMemory *physmem;
	Processor *cpu;
	bool checkCode;
	
	char *table[0x100000];
	uint32_t sizes[0x100000];
	TValue *words[0x100000]; // the words each page was translated from (checkCode)
};
