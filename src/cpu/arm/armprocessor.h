
#pragma once

#include "cpu/arm/armcore.h"
#include "cpu/arm/armmmu.h"
#include "cpu/arm/armcodegenerator.h"
#include "cpu/arm/armthumbgenerator.h"
#include "cpu/processor.h"
#include "cpu/jit.h"
#include "logger.h"
#include "enum.h"
#include "config.h"
#include "hacks/armhacks.h"

#include <cstdint>


class Emulator;

class ARMProcessor : public Processor {
public:
	enum ConditionType {
		EQ, NE, CS, CC, MI, PL, VS, VC, HI, LS, GE, LT, GT, LE, AL
	};
	
	ARMProcessor(Emulator *emulator);
	
	template <class T>
	bool read(uint32_t addr, T *value) {
		#if STATS
		dataReads++;
		#endif
		
		#if WATCHPOINTS
		checkWatchpoints(false, true, addr, sizeof(T));
		#endif
		
		bool supervisor = core.getMode() != ARMCore::User;
		if (!mmu.translate(&addr, MemoryAccess::DataRead, supervisor)) {
			core.triggerException(ARMCore::DataAbort);
			return false;
		}
		
		#if WATCHPOINTS
		checkWatchpoints(false, false, addr, sizeof(T));
		#endif
		
		*value = physmem->read<T>(addr);
		return true;
	}
	
	template <class T>
	bool write(uint32_t addr, T value) {
		#if STATS
		dataWrites++;
		#endif
		
		#if WATCHPOINTS
		checkWatchpoints(true, true, addr, sizeof(T));
		#endif
		
		bool supervisor = core.getMode() != ARMCore::User;
		if (!mmu.translate(&addr, MemoryAccess::DataWrite, supervisor)) {
			core.triggerException(ARMCore::DataAbort);
			return false;
		}
		
		#if WATCHPOINTS
		checkWatchpoints(true, false, addr, sizeof(T));
		#endif
		
		physmem->writeFromCPU<T>(addr, value);
		return true;
	}
	
	~ARMProcessor();

	void reset();

	// Executes one instruction (debugger, Thumb code) or a block of ARM
	// instructions (ARMCodeGenerator)
	JIT_ABI void step();
	JIT_ABI void stepBlock();
	
	bool coprocessorRead(int coproc, int opc, uint32_t *value, int rn, int rm, int type);
	bool coprocessorWrite(int coproc, int opc, uint32_t value, int rn, int rm, int type);
	
	bool fetchInstr(uint32_t *pc);
	
	ARMCore core;
	ARMMMU mmu;
	
	JIT<ARMCodeGenerator, uint32_t> jit;
	JIT<ARMThumbGenerator, uint16_t> thumb;

	// State of the block that is running (ARMCodeGenerator)
	uint32_t jitPageBase; // virtual address of the page
	uint32_t jitBudget; // instructions that may run
	uint32_t jitMode; // mode and Thumb bit of the CPSR
	char *jitHostPage; // host address of the physical page
	bool jitCodeChanged;

	// Code of the pages that ran last, for branches to another page. tag:
	// jitChainTag + virtual address of the page. The upper half of
	// jitChainTag holds the generation of the translations and of the code
	// and the privilege level, so invalid entries never match.
	struct JITChainEntry {
		uint64_t tag;
		char *hostPage;
		char *blocks; // block table
		uint64_t unused;
	};
	static const int JIT_CHAIN_ENTRIES = 256;
	JITChainEntry jitChain[JIT_CHAIN_ENTRIES];
	uint64_t jitChainTag;
	
	#if STATS
	uint64_t armInstrs;
	uint64_t dataReads;
	uint64_t dataWrites;
	#endif

	#if HISTORY
	// Last executed instructions (debugger "armhistory"): virtual pc
	// (bit 0 set for Thumb) and cpsr, oldest entry at historyPos.
	static const int HISTORY_SIZE = 1024;
	uint32_t historyPC[HISTORY_SIZE];
	uint32_t historyCPSR[HISTORY_SIZE];
	uint32_t historyPos;
	#endif
	
	#if BREAKPOINTS
	// Debugger "armtrap": break before an instruction whose virtual
	// address is in [trapStart, trapEnd), once.
	bool trapEnabled;
	uint32_t trapStart, trapEnd;
	#endif

private:
	void stepThumb();
	void stepARM();
	void updateTimer(int instrs);

	bool hasDebugPoints();
	bool isStepPage(uint32_t page);

	void checkDebugPoints();
	void checkInterrupts();
	
	int timer;

	uint64_t jitEra; // of jitChainTag, see stepBlock
	typedef void (*EnterFunc)(ARMProcessor *cpu, char *entry) JIT_ABI;
	EnterFunc enterBlock; // ARMCodeGenerator::generateEnter
	size_t enterSize;
	
	ConsoleLogger printer;
	FileLogger console;
	FileLogger syslog;

	// [HACK] HLE debug aids (--replace-rpx, --coldboot), off by default
	ARMHacks hacks;
};
