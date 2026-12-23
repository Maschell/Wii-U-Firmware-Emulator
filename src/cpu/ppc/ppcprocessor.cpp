
#include "ppcprocessor.h"
#include "ppcinstruction.h"
#include "emulator.h"

#include "common/exceptions.h"
#include "common/logger.h"

#include <algorithm>
#include <cstring>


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
	instrsCounted = 0;
	nextFollow = emulator->options.timeCoupling ? UINT64_MAX : 0;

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
	instrsPerTick = emulator->options.ppcInstrsPerTick;
	
	jitPageBase = 0;
	jitBudget = 0;
	jitSlice = 0;
	jitHostPage = nullptr;
	jitMemBase = physmem->hostPointer(0);
	jitCodeChanged = false;
	jitSliceEnd = false;
	jitDataTag = JIT_NO_TAG;
	jitChainTag = JIT_NO_TAG;
	jitEra = 0;
	clearJITTables();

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

void PPCProcessor::clearJITTables() {
	memset(jitReadTLB, 0, sizeof(jitReadTLB));
	memset(jitWriteTLB, 0, sizeof(jitWriteTLB));
	memset(jitChain, 0, sizeof(jitChain));
}

// Called before the translated code runs, after everything that may have
// changed the MSR or dropped translations or code
void PPCProcessor::setJITTags(bool debugPoints) {
	// The tags hold 29 bits of the generations: start again with empty tables
	// before they repeat
	uint64_t era = (mmu.cache.generation >> 28) + ((mmu.cache.generation + jit.generation) >> 28);
	if (era != jitEra) {
		jitEra = era;
		clearJITTables();
	}

	// Breakpoints and watchpoints need every instruction and access in C++
	jitDataTag = debugPoints ? JIT_NO_TAG : dataTag();
	jitChainTag = debugPoints ? JIT_NO_TAG : chainTag();
}

// Pages that are only entered at the start of a slice, for the checks there:
// the syslog tap and the hooks of PPCHacks
bool PPCProcessor::startsSlice(uint32_t page) {
	return page == (DEBUG_POINT & ~0xFFF) || (hacks.isActive() && hacks.isHookPage(page));
}

// Executes a slice: up to limit instructions (at least one unless the code
// had to be translated again) in one or more blocks of JIT code. The slice
// stops before the timer would raise the decrementer exception or check the
// interrupts, so both happen after the same instruction as with one
// instruction per call, and before an instruction that needs the current time
// base (jitSliceEnd). Returns the number of instructions.
uint32_t PPCProcessor::execute(uint32_t limit) {
	if (snoop->pending(index - 1)) {
		applySnoop();
	}

	// Not with breakpoints or watchpoints: a skip would pass them by
	bool debugPoints = hasDebugPoints();
	if (hacks.isActive() && !debugPoints && hacks.check()) {
		return 1; // the hack moved the core on (src/hacks/ppchacks.cpp)
	}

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
	if ((core.pc & ~0xFFF) == (DEBUG_POINT & ~0xFFF) || debugPoints) {
		budget = 1;
	}

	jitSlice = budget;
	jitBudget = budget;
	jitSliceEnd = false;

	while (jitBudget && !jitSliceEnd) {
		uint32_t page = core.pc & ~0xFFF;
		bool special = startsSlice(page);
		if (special && jitBudget != budget) break;

		if (snoop->pending(index - 1)) {
			applySnoop();
		}

		uint32_t addr = core.pc;
		bool supervisor = !(core.msr & 0x4000);
		if (!mmu.translate(&addr, MemoryAccess::Instruction, supervisor)) {
			// SRR1[1-4] tell the cause
			core.triggerException(PPCCore::ISI);
			core.sprs[PPCCore::SRR1] |= mmu.fault;
			jitBudget--;
			continue;
		}

		char *code = jit.lookup(addr);
		jitPageBase = page;
		jitHostPage = physmem->hostPointer(addr & ~0xFFF);

		setJITTags(debugPoints);
		if (!special && !debugPoints) {
			JITChainEntry &entry = jitChain[(page >> 12) % JIT_CHAIN_ENTRIES];
			entry.tag = jitChainTag + page;
			entry.hostPage = jitHostPage;
			entry.code = code;
		}

		jit.enter(this, jitHostPage, code + PPCJIT::entryOffset(addr));

		#if STATS
		jit.blocks++;
		if (!jitBudget) jit.budgetEnds++;
		if (jitCodeChanged) jit.codeChanges++;
		#endif

		if (jitCodeChanged) {
			// The code may have gone on to another page
			jitCodeChanged = false;
			jit.invalidateBlock(jitHostPage - jitMemBase);
		}
	}

	uint32_t instrs = budget - jitBudget;

	#if STATS
	instrsExecuted += instrs;
	jit.instrsExecuted += instrs;
	#endif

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
	instrsCounted += instrs;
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
	if (instrsCounted >= nextFollow) {
		followARM();
	}
}

// --timing free: a PPC core runs at host speed, and its time follows the time
// of the ARM, which drives the devices. The further the core is ahead, the
// more instructions it runs per time base tick, instead of waiting; a core
// that is behind catches up with one instruction per tick (the ARM waits for
// it at TimeSync::WINDOW_FREE). With a fixed ratio of 1 the time of the PPC
// runs away from the devices and the GPU, and the guest gives up waiting:
// GX2WaitTimeStamp after 1000 ms [RE tcl.rpl TCLWaitTimestamp], then "GX2:Hang
// detected" and a GPU reset. "User Heartbeat Timeout" while core 1 polls the
// audio interface at the Cafe OS start probably has the same cause [V].
void PPCProcessor::followARM() {
	nextFollow = instrsCounted + FOLLOW_INSTRS;

	uint64_t arm = emulator->timeSync.time(0);
	uint64_t ahead = syncTime > arm ? syncTime - arm : 0;

	// 2^(ahead / FOLLOW_STEP) in steps of a quarter: 1, 1.25, 1.5, 1.75, 2, ...
	uint64_t quarters = std::min<uint64_t>(ahead * 4 / FOLLOW_STEP, FOLLOW_MAX_SHIFT * 4);
	instrsPerTick = ((4 + quarters % 4) << (quarters / 4)) / 4;

	// Less than a tick is left over, as execute and skipInstrs expect
	tickInstrs %= instrsPerTick;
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
