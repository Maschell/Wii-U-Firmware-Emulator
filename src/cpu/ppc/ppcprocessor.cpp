
#include "ppcprocessor.h"
#include "ppcinstruction.h"
#include "emulator.h"

#include "common/exceptions.h"
#include "common/logger.h"


PPCProcessor::PPCProcessor(Emulator *emulator, PPCReservation *reservation, PPCSystemControl *control, PPCSnoop *snoop, int index) :
	Processor(emulator, index + 1, true),
	mmu(&emulator->physmem, &core),
	jit(&emulator->physmem),
	hacks(emulator, this)
{
	this->reservation = reservation;
	this->control = control;
	this->snoop = snoop;
	instrsPerTick = emulator->options.ppcInstrsPerTick;

	wg = &emulator->hardware.pi.wg[index];
	
	printer.init("PPC");
	
	coslog.init(emulator->options.logFile("coslog.txt"));
}

void PPCProcessor::reset() {
	jit.reset();
	core.reset();
	hacks.reset();
	core.sprs[PPCCore::PIR] = index - 1;
	core.sprs[PPCCore::PVR] = 0x70010201;
	
	#if STATS
	instrsExecuted = 0;
	#endif
	
	#if METRICS
	metrics.reset();
	#endif
	
	timer = 0;
	tickInstrs = 0;
	
	jitPageBase = 0;
	jitBudget = 0;
	jitHostPage = nullptr;
	jitCodeChanged = false;
	for (int i = 0; i < MMUCache::ENTRIES; i++) {
		jitNoEntries[i] = {1, 0, 0xFFFFFFFF};
	}
	jitReadEntry = jitNoEntries;
	jitWriteEntry = jitNoEntries;

	batsLogged.clear();
}

bool PPCProcessor::loadReserved(uint32_t addr, uint32_t *value) {
	#if WATCHPOINTS
	checkWatchpoints(false, true, addr, 4);
	#endif

	bool supervisor = !(core.msr & 0x4000);
	if (!mmu.translate(&addr, MemoryAccess::DataRead, supervisor)) {
		core.sprs[PPCCore::DAR] = addr;
		core.sprs[PPCCore::DSISR] = mmu.fault;
		core.triggerException(PPCCore::DSI);
		return false;
	}

	#if WATCHPOINTS
	checkWatchpoints(false, false, addr, 4);
	#endif

	// Reserve before the load, so a store by another core after the load
	// cancels the reservation.
	reservation->reserve(index - 1, addr);
	*value = physmem->read<uint32_t>(addr);
	return true;
}

bool PPCProcessor::storeConditional(uint32_t addr, uint32_t value, bool *success) {
	#if WATCHPOINTS
	checkWatchpoints(true, true, addr, 4);
	#endif

	bool supervisor = !(core.msr & 0x4000);
	if (!mmu.translate(&addr, MemoryAccess::DataWrite, supervisor)) {
		core.sprs[PPCCore::DAR] = addr;
		core.sprs[PPCCore::DSISR] = mmu.fault | 0x02000000; // DSISR[6]: store
		core.triggerException(PPCCore::DSI);
		return false;
	}

	#if WATCHPOINTS
	checkWatchpoints(true, false, addr, 4);
	#endif

	*success = reservation->storeConditional(index - 1, addr, [&] {
		physmem->writeFromCPU<uint32_t>(addr, value);
	});
	return true;
}

void PPCProcessor::copy(uint32_t dst, uint32_t src, uint32_t length) {
	#if WATCHPOINTS
	checkWatchpoints(false, true, src, length);
	checkWatchpoints(true, true, dst, length);
	#endif
		
	bool supervisor = !(core.msr & 0x4000);
	
	if (!mmu.translate(&dst, MemoryAccess::DataWrite, supervisor)) {
		runtime_error("LC DMA address translation failed");
	}
	
	if (!mmu.translate(&src, MemoryAccess::DataRead, supervisor)) {
		runtime_error("LC DMA address translation failed");
	}
	
	#if WATCHPOINTS
	checkWatchpoints(false, false, src, length);
	checkWatchpoints(true, false, dst, length);
	#endif

	Buffer data = physmem->read(src, length);
	physmem->write(dst, data);
}

void PPCProcessor::invalidateCode(uint32_t addr) {
	jit.invalidateBlock(addr);
	snoop->icbi(index - 1, addr);
}

void PPCProcessor::invalidateTranslations() {
	mmu.cache.invalidate();
	snoop->tlbie(index - 1);
}

void PPCProcessor::applySnoop() {
	std::set<uint32_t> pages;
	bool tlb;
	snoop->take(index - 1, &pages, &tlb);
	for (uint32_t page : pages) {
		jit.invalidateBlock(page);
	}
	if (tlb) {
		mmu.cache.invalidate();
	}
}

void PPCProcessor::step() {
	// 0 if the code of the page was translated again
	while (!execute(1));
}

void PPCProcessor::stepBlock() {
	#if PPC_BLOCK_JIT
	execute(100);
	#else
	execute(1);
	#endif
}

// The pc of the syslog tap in checkDebugPoints
static const uint32_t DEBUG_POINT = 0xFFF1AB34;

bool PPCProcessor::hasDebugPoints() {
	#if BREAKPOINTS
	if (!breakpoints.empty()) return true;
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

// Executes up to limit instructions in the JIT code of one page (at least
// one unless the code had to be translated again). The block stops before the
// timer would raise the decrementer exception or check the interrupts, so
// both happen after the same instruction as with one instruction per call.
// Returns the number of instructions.
// Filled with {1, 0, 0xFFFFFFFF} by the constructor: (addr & ~mask) is
// always 0
MMUCacheEntry PPCProcessor::jitNoEntries[MMUCache::ENTRIES];

uint32_t PPCProcessor::execute(uint32_t limit) {
	if (snoop->pending(index - 1)) {
		applySnoop();
	}

	// Not with breakpoints or watchpoints: a skip would pass them by
	if (hacks.isActive() && !hasDebugPoints() && hacks.check()) {
		return 1; // the hack moved the core on (src/hacks/ppchacks.cpp)
	}

	uint32_t addr = core.pc;
	uint32_t instrs = 1;
	
	bool supervisor = !(core.msr & 0x4000);
	if (mmu.translate(&addr, MemoryAccess::Instruction, supervisor)) {
		uint32_t budget = limit;
		if (budget > (uint32_t)(100 - timer)) {
			budget = 100 - timer;
		}
		
		// DEC becomes -1 after DEC + 1 time base ticks
		uint64_t decrementer = ((uint64_t)core.sprs[PPCCore::DEC] + 1) * instrsPerTick - tickInstrs;
		if (budget > decrementer) {
			budget = decrementer;
		}
		
		// The pc must be checked after every instruction
		bool debugPoints = hasDebugPoints();
		if ((core.pc & ~0xFFF) == (DEBUG_POINT & ~0xFFF) || debugPoints) {
			budget = 1;
		}
		
		jitPageBase = core.pc & ~0xFFF;
		jitBudget = budget;
		jitHostPage = physmem->hostPointer(addr & ~0xFFF);
		
		if ((core.msr & 0x10) && !debugPoints) {
			jitReadEntry = mmu.cache.entrySet(MemoryAccess::DataRead, supervisor);
			jitWriteEntry = mmu.cache.entrySet(MemoryAccess::DataWrite, supervisor);
		}
		else {
			jitReadEntry = jitNoEntries;
			jitWriteEntry = jitNoEntries;
		}
		
		PPCJIT::Entry entry = jit.lookup(addr);
		entry(this, jitHostPage);
		
		instrs = budget - jitBudget;
		
		#if STATS
		jit.blocks++;
		if (!jitBudget) jit.budgetEnds++;
		if (jitCodeChanged) jit.codeChanges++;
		#endif
		
		if (jitCodeChanged) {
			jitCodeChanged = false;
			jit.invalidateBlock(addr);
			if (!instrs) return 0;
		}
		
		#if STATS
		instrsExecuted += instrs;
		jit.instrsExecuted += instrs;
		#endif
	}
	else {
		// SRR1[1-4] tell the cause
		core.triggerException(PPCCore::ISI);
		core.sprs[PPCCore::SRR1] |= mmu.fault;
	}
	
	updateTimer(instrs);
	checkDebugPoints();
	
	#if BREAKPOINTS
	checkBreakpoints(core.pc);
	#endif
	
	return instrs;
}

void PPCProcessor::checkDebugPoints() {
	if (core.pc == DEBUG_POINT) {
		uint32_t addr = core.regs[6];
		uint32_t length = core.regs[7];
		mmu.translate(&addr, MemoryAccess::DataRead, true, true);
		
		Buffer data = physmem->read(addr, length);
		std::string string = data.tostring();
		if (length > 0 && string[length - 1] != '\n') {
			string += '\n';
		}
		
		printer.write(string);
		coslog.write(string);
	}
}

// One time base tick per instrsPerTick instructions; the decrementer counts
// time base ticks. execute ends a block at the instruction that makes DEC -1
// or the timer 100.
void PPCProcessor::updateTimer(uint32_t instrs) {
	tickInstrs += instrs;
	uint32_t ticks = tickInstrs / instrsPerTick;
	tickInstrs %= instrsPerTick;
	
	if (ticks) {
		uint64_t tb = ((uint64_t)core.sprs[PPCCore::TBU] << 32) | core.sprs[PPCCore::TBL];
		tb += ticks;
		core.sprs[PPCCore::TBL] = (uint32_t)tb;
		core.sprs[PPCCore::TBU] = tb >> 32;
		
		core.sprs[PPCCore::DEC] -= ticks;
		if (core.sprs[PPCCore::DEC] == 0xFFFFFFFF) {
			core.triggerException(PPCCore::Decrementer);
		}
	}
	
	timer += instrs;
	if (timer == 100) {
		checkInterrupts();
		timer = 0;
	}
	
	// Emulated time against the other cores (TimeSync), not the guest
	// time base, which the guest can write
	syncTo(syncTime + ticks);
}

void PPCProcessor::skipInstrs(uint32_t instrs) {
	while (instrs > 0) {
		// Stop at the same boundaries as a block in execute
		uint32_t chunk = instrs;
		if (chunk > (uint32_t)(100 - timer)) {
			chunk = 100 - timer;
		}
		uint64_t decrementer = ((uint64_t)core.sprs[PPCCore::DEC] + 1) * instrsPerTick - tickInstrs;
		if (chunk > decrementer) {
			chunk = decrementer;
		}
		updateTimer(chunk);
		instrs -= chunk;
	}
}

void PPCProcessor::checkInterrupts() {
	if (hardware->check_interrupts_ppc(index - 1)) {
		core.triggerException(PPCCore::ExternalInterrupt);
	}

	if (control->checkInterrupt(index - 1)) {
		core.triggerException(PPCCore::ICI);
	}
}

void PPCProcessor::resetGatherPipe() {
	wg->clear_data();
}

void PPCProcessor::logBATWrite(int spr, uint32_t value) {
	// The kernel rewrites some BATs on every context switch, so every
	// register/value pair is only logged once.
	uint64_t key = ((uint64_t)spr << 32) | value;
	if (batsLogged.insert(key).second) {
		Logger::debug("PPC core %i: BAT write: spr %i = 0x%08X", index - 1, spr, value);
	}
}
