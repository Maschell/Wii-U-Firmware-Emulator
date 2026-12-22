
#include "emulator.h"
#include "armprocessor.h"
#include "arminstruction.h"
#include "armthumbinstr.h"
#include "strings.h"

#include "common/exceptions.h"
#include "common/logger.h"
#include "common/sys.h"

#include <cstring>


ARMProcessor::ARMProcessor(Emulator *emulator) :
	Processor(emulator, 0, true),
	mmu(&emulator->physmem, &core),
	jit(&emulator->physmem, this, true),
	thumb(&emulator->physmem, this, true),
	hacks(emulator, this)
{
	printer.init("ARM");
	
	console.init(emulator->options.logFile("iosu.txt"));
	syslog.init(emulator->options.logFile("syslog.txt"));
	
	#if HISTORY
	memset(historyPC, 0, sizeof(historyPC));
	memset(historyCPSR, 0, sizeof(historyCPSR));
	historyPos = 0;
	#endif
	
	#if BREAKPOINTS
	trapEnabled = false;
	trapStart = trapEnd = 0;
	#endif

	ARMCodeGenerator generator;
	generator.generateEnter();
	enterSize = generator.size();
	void *code = exec_alloc(enterSize);
	if (!code) {
		runtime_error("Failed to allocate memory for generated code");
	}
	memcpy(code, generator.getBuffer(), enterSize);
	enterBlock = (EnterFunc)code;

	jitEra = 0;
	memset(jitChain, 0, sizeof(jitChain));
}

ARMProcessor::~ARMProcessor() {
	exec_free((void *)enterBlock, enterSize);
}

void ARMProcessor::reset() {
	core.reset();
	mmu.reset();
	jit.reset();
	thumb.reset();
	
	timer = 100;

	jitPageBase = 0;
	jitBudget = 0;
	jitMode = 0;
	jitHostPage = nullptr;
	jitCodeChanged = false;
	jitChainTag = 0;

	#if STATS
	armInstrs = 0;
	#endif
}

void ARMProcessor::step() {
	uint32_t pc = core.regs[ARMCore::PC];
	
	#if BREAKPOINTS
	if (trapEnabled && trapStart <= pc && pc < trapEnd) {
		Sys::out->write("ARM trap: pc=0x%08X in [0x%08X, 0x%08X)\n", pc, trapStart, trapEnd);
		trapEnabled = false; // once; set it again with "armtrap"
		requestBreak();
		return;
	}
	#endif
	
	#if HISTORY
	historyPC[historyPos] = pc | (core.isThumb() ? 1 : 0);
	historyCPSR[historyPos] = core.cpsr;
	historyPos = (historyPos + 1) % HISTORY_SIZE;
	#endif
	
	bool supervisor = core.getMode() != ARMCore::User;
	if (mmu.translate(&pc, MemoryAccess::Instruction, supervisor)) {
		if (core.isThumb()) {
			core.regs[ARMCore::PC] += 2;
			thumb.execute(pc);
		}
		else {
			#if STATS
			armInstrs++;
			#endif
			
			core.regs[ARMCore::PC] += 4;
			jit.execute(pc);
		}
	}
	else {
		core.triggerException(ARMCore::PrefetchAbort);
	}
	
	updateTimer(1);
	checkDebugPoints();
	if (hacks.isActive()) {
		hacks.check(); // HLE debug aids, src/hacks/armhacks.cpp
	}
	
	#if BREAKPOINTS
	checkBreakpoints(core.regs[ARMCore::PC]);
	#endif
}

// The debugger needs every instruction and memory access in step
bool ARMProcessor::hasDebugPoints() {
	#if BREAKPOINTS
	if (!breakpoints.empty() || trapEnabled) return true;
	#endif

	#if WATCHPOINTS
	for (int write = 0; write < 2; write++) {
		for (int virt = 0; virt < 2; virt++) {
			if (!watchpoints[write][virt].empty()) return true;
		}
	}
	#endif

	return false;
}

// The addresses that checkDebugPoints looks for
static const uint32_t BOOT1_PRINT = 0x0D400AEC;
static const uint32_t SEMIHOSTING = 0x0812DD20;
static const uint32_t SYSLOG_WRITE = 0x05055294;

// The pc is checked after every instruction in the pages of the addresses
// above and of the hooks of ARMHacks
bool ARMProcessor::isStepPage(uint32_t page) {
	return page == (BOOT1_PRINT & ~0xFFF) || page == (SEMIHOSTING & ~0xFFF) ||
		page == (SYSLOG_WRITE & ~0xFFF) || (hacks.isActive() && hacks.isHookPage(page));
}

// Runs ARM code up to the next timer update, with the same effects as step for
// each instruction. Everything else goes through step.
void ARMProcessor::stepBlock() {
	uint32_t pc = core.regs[ARMCore::PC];
	uint32_t page = pc & ~0xFFF;
	bool supervisor = core.getMode() != ARMCore::User;

	uint32_t addr = pc;
	if (core.isThumb() || (pc & 3) || isStepPage(page) || hasDebugPoints() ||
		!mmu.translate(&addr, MemoryAccess::Instruction, supervisor)) {
		step();
		return;
	}

	char *blocks = jit.lookup(addr) + ARMCodeGenerator::BLOCK_TABLE;

	// The tag holds 30 bits of the generation: start again with an empty table
	// before they repeat
	uint64_t generation = mmu.epoch() + jit.generation;
	if ((generation >> 30) != jitEra) {
		jitEra = generation >> 30;
		memset(jitChain, 0, sizeof(jitChain));
	}
	uint32_t tag = 0x80000000 | ((uint32_t)generation & 0x3FFFFFFF) << 1 | supervisor;
	jitChainTag = (uint64_t)tag << 32;

	jitPageBase = page;
	jitHostPage = physmem->hostPointer(addr & ~0xFFF);
	jitMode = core.cpsr & (ARMCore::T | ARMCore::Mode);
	jitBudget = timer;

	JITChainEntry &entry = jitChain[(page >> 12) % JIT_CHAIN_ENTRIES];
	entry.tag = jitChainTag + page;
	entry.hostPage = jitHostPage;
	entry.blocks = blocks;

	enterBlock(this, blocks + 5 * ((pc & 0xFFF) >> 2));

	if (jitCodeChanged) {
		// The code may have gone on to another page
		jitCodeChanged = false;
		jit.invalidateBlock(jitHostPage - physmem->hostPointer(0));
	}

	int instrs = timer - jitBudget;
	if (!instrs) return;

	#if STATS
	armInstrs += instrs;
	jit.instrsExecuted += instrs;
	#endif

	updateTimer(instrs);
	checkDebugPoints();
	if (hacks.isActive()) {
		hacks.check();
	}
}

void ARMProcessor::checkDebugPoints() {
	if (core.regs[ARMCore::PC] == BOOT1_PRINT) {
		std::string message = physmem->read<std::string>(core.regs[ARMCore::R0]);
		
		int args = 0;
		for (char c : message) {
			if (c == '%') {
				args++;
			}
		}
		
		std::string text;
		if (args == 0) text = message;
		else if (args == 1) text = StringUtils::format(message, core.regs[ARMCore::R1]);
		else {
			Logger::warning("Boot1 debug message has unsupported number of arguments");
			return;
		}
		
		printer.write(text);
		console.write(text);
	}
	else if (core.regs[ARMCore::PC] == SEMIHOSTING) {
		uint16_t instr;
		read(core.regs[ARMCore::LR] - 2, &instr);
		
		if (instr == 0xDFAB) {
			int op = core.regs[ARMCore::R0];
			
			if (op == 4) { //SYS_WRITE0
				uint32_t addr = core.regs[ARMCore::R1];
				mmu.translate(&addr, MemoryAccess::DataRead, true);
				
				std::string message = physmem->read<std::string>(addr);
				printer.write(message);
				console.write(message);
			}
			
			else {
				Logger::warning("Unknown semihosting operation: %i", op);
			}
		}
	}
	#if SYSLOG
	else if (core.regs[ARMCore::PC] == SYSLOG_WRITE) {
		uint32_t addr = core.regs[ARMCore::R1];
		mmu.translate(&addr, MemoryAccess::DataRead, true);
		
		std::string message = physmem->read<std::string>(addr);
		syslog.write(message);
	}
	#endif
}

void ARMProcessor::updateTimer(int instrs) {
	timer -= instrs;
	if (timer == 0) {
		hardware->update();
		checkInterrupts();
		timer = 100;
		
		// The ARM thread drives the EmulatedClock, so its time is the clock
		syncTo(hardware->clock.now() * TimeSync::TICKS_PER_CLOCK);
	}
}

void ARMProcessor::checkInterrupts() {
	if (hardware->check_interrupts_arm()) {
		core.triggerException(ARMCore::InterruptRequest);
	}
}

bool ARMProcessor::coprocessorRead(int coproc, int opc, uint32_t *value, int rn, int rm, int type) {
	if (coproc == 15) { // System control coprocessor
		if (rn == 1) { // Control register
			if (type == 0) { // Control register
				*value = core.control;
				return true;
			}
		}
		else if (rn == 5) { // Fault status
			if (type == 0) {
				*value = core.dfsr;
				return true;
			}
			else if (type == 1) {
				*value = core.ifsr;
				return true;
			}
		}
		else if (rn == 6) { // Fault address register
			*value = core.far;
			return true;
		}
		else if (rn == 7) { // Cache management functions
			if (rm == 10 && type == 3) { // Test and clean
				*value = ARMCore::Z;
				return true;
			}
			else if (rm == 14 && type == 3) { // Test, clean and invalidate
				*value = ARMCore::Z;
				return true;
			}
		}
	}
	Logger::warning("Unknown coprocessor read: %i %i %i %i %i", coproc, opc, rn, rm, type);
	return false;
}

bool ARMProcessor::coprocessorWrite(int coproc, int opc, uint32_t value, int rn, int rm, int type) {
	if (coproc == 15) { // System control coprocessor
		if (rn == 1) { // Control register
			if (type == 0) { // Control register
				core.control = value;
				return true;
			}
		}
		else if (rn == 2) { // Translation table base
			if (type == 0) {
				core.ttbr = value;
				mmu.changeTable();
				return true;
			}
		}
		else if (rn == 3) { // Domain access control
			core.domain = value;
			return true;
		}
		else if (rn == 5) { // Fault status
			if (type == 0) {
				core.dfsr = value;
				return true;
			}
			else if (type == 1) {
				core.ifsr = value;
				return true;
			}
		}
		else if (rn == 6) { // Fault address register
			if (type == 0) {
				core.far = value;
				return true;
			}
		}
		else if (rn == 7) { // Cache management functions
			if (rm == 0 && type == 4) { // Wait for interrupt
				// The clock runs on without ARM instructions; the time is
				// reported as in updateTimer, so the PPC cores keep up and
				// the ARM waits for them (TimeSync)
				while (!hardware->check_interrupts_arm()) {
					if (isPaused()) {
						// Wait again after the debugger
						core.regs[ARMCore::PC] -= 4;
						return true;
					}
					hardware->update();
					syncTo(hardware->clock.now() * TimeSync::TICKS_PER_CLOCK);
				}
				core.triggerException(ARMCore::InterruptRequest);
				return true;
			}
			else if (rm == 5 && type == 0) { // Invalidate entire instruction cache
				jit.invalidate();
				thumb.invalidate();
				return true;
			}
			else if (rm == 6 && type == 0) return true; // Invalidate entire data cache
			else if (rm == 6 && type == 1) return true; // Invalidate data cache line
			else if (rm == 10 && type == 1) return true; // Clean data cache line
			else if (rm == 10 && type == 4) return true; // Data synchronization barrier
		}
		else if (rn == 8) { // TLB functions
			if (rm == 7 && type == 0) {
				mmu.cache.invalidate(); // Invalidate entire instruction and data TLBs
				return true;
			}
		}
	}
	
	Logger::warning("Unknown coprocessor write: %i %i %i %i %i (0x%08X)", coproc, opc, rn, rm, type, value);
	return false;
}
