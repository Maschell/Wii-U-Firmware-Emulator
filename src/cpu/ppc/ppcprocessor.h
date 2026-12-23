
#pragma once

#include "cpu/ppc/ppccore.h"
#include "cpu/ppc/ppcmetrics.h"
#include "cpu/ppc/ppcreservation.h"
#include "cpu/ppc/ppcsystemcontrol.h"
#include "cpu/ppc/ppcsnoop.h"
#include "cpu/ppc/ppccodegenerator.h"
#include "cpu/ppc/ppcmmu.h"
#include "cpu/processor.h"
#include "cpu/ppc/ppcjit.h"
#include "hacks/ppchacks.h"

#include "hardware/pi.h"
#include "logger.h"
#include "config.h"
#include "enum.h"

#include <set>


class Emulator;

class PPCProcessor : public Processor {
public:
	PPCProcessor(Emulator *emulator, PPCReservation *reservation, PPCSystemControl *control, PPCSnoop *snoop, int index);
	
	template <class T>
	bool read(uint32_t addr, T *value) {
		uint32_t virt = addr;

		#if WATCHPOINTS
		checkWatchpoints(false, true, addr, sizeof(T));
		#endif
		
		bool supervisor = !(core.msr & 0x4000);
		if (!mmu.translate(&addr, MemoryAccess::DataRead, supervisor)) {
			core.sprs[PPCCore::DAR] = addr;
			core.sprs[PPCCore::DSISR] = mmu.fault;
			core.triggerException(PPCCore::DSI);
			return false;
		}
		
		#if WATCHPOINTS
		checkWatchpoints(false, false, addr, sizeof(T));
		#endif
		
		jitCacheBlock(jitReadTLB, virt, addr, false);
		*value = physmem->read<T>(addr);
		return true;
	}
	
	template <class T>
	bool write(uint32_t addr, T value) {
		uint32_t virt = addr;

		#if WATCHPOINTS
		checkWatchpoints(true, true, addr, sizeof(T));
		#endif
		
		bool supervisor = !(core.msr & 0x4000);
		if (!mmu.translate(&addr, MemoryAccess::DataWrite, supervisor)) {
			core.sprs[PPCCore::DAR] = addr;
			core.sprs[PPCCore::DSISR] = mmu.fault | 0x02000000; // DSISR[6]: store
			core.triggerException(PPCCore::DSI);
			return false;
		}
		
		#if WATCHPOINTS
		checkWatchpoints(true, false, addr, sizeof(T));
		#endif
		
		if (addr == (core.sprs[PPCCore::WPAR] & ~0x1F)) {
			if (core.sprs[PPCCore::HID2] & 0x40000000) {
				// The pipe gathers the bytes of stores of any size
				Endian::swap(&value);
				wg->write_data(&value, sizeof(T));
				return true;
			}
		}
		
		jitCacheBlock(jitWriteTLB, virt, addr, true);
		reservation->store(addr, [&] {
			physmem->writeFromCPU<T>(addr, value);
		});
		return true;
	}

	// lwarx / stwcx. (atomic with respect to the other cores, see
	// PPCReservation). Return false if a DSI was raised.
	bool loadReserved(uint32_t addr, uint32_t *value);
	bool storeConditional(uint32_t addr, uint32_t value, bool *success);
	
	// mtspr to a BAT register, logged once per register and value
	void logBATWrite(int spr, uint32_t value);
	
	void copy(uint32_t dst, uint32_t src, uint32_t size);

	// Drops the bytes in the write gather pipe that were not written yet
	void resetGatherPipe();
	
	// icbi / tlbie: drop the JIT code of a physical page or the cached
	// translations on this core and, through the snoop, on the other cores
	void invalidateCode(uint32_t addr);
	void invalidateTranslations();
	
	// Executes one instruction (debugger) or a block of instructions
	JIT_ABI void step();
	JIT_ABI void stepBlock();
	void reset();
	
	PPCCore core;
	PPCMMU mmu;
	PPCReservation *reservation;
	PPCSystemControl *control;
	PPCSnoop *snoop;
	
	PPCJIT jit;
	
	// State of the translated code that is running (PPCCodeGenerator)
	uint32_t jitPageBase;
	uint32_t jitBudget;
	uint32_t jitSlice; // jitBudget at the start of the slice (execute)
	char *jitHostPage;
	char *jitMemBase; // host address of physical address 0
	bool jitCodeChanged;
	bool jitSliceEnd; // the code needs an updateTimer (time base, decrementer)

	// Tags of the two tables below: the upper half holds the generation of
	// the translations (and of the code) and the MSR bits that the entries
	// depend on, so an entry of another generation or mode never matches and
	// an invalidation does not have to clear the tables. JIT_NO_TAG never
	// matches an entry.
	static const uint64_t JIT_NO_TAG = 0x7FFFFFFFull << 32;
	uint64_t jitDataTag;
	uint64_t jitChainTag;

	// Translations of the 128 KB blocks that loads and stores used (BAT
	// blocks and pages are never smaller, PPCMMU): the code accesses RAM
	// inline on a hit. Filled by read and write. tag: dataTag + number of the
	// block, offset: host address - effective address
	struct JITTLBEntry {
		uint64_t tag;
		uint64_t offset;
	};
	static const int JIT_TLB_ENTRIES = 256;
	JITTLBEntry jitReadTLB[JIT_TLB_ENTRIES];
	JITTLBEntry jitWriteTLB[JIT_TLB_ENTRIES];

	// Code of the pages that ran last: a branch to another page does not have
	// to return to execute. tag: chainTag + virtual address of the page
	struct JITChainEntry {
		uint64_t tag;
		char *hostPage;
		char *code;
		uint64_t unused;
	};
	static const int JIT_CHAIN_ENTRIES = 256;
	JITChainEntry jitChain[JIT_CHAIN_ENTRIES];

	uint64_t dataTag() {
		uint32_t mode = ((core.msr >> 4) & 1) | ((core.msr >> 13) & 2); // DR, PR
		return makeTag(mmu.cache.generation, mode);
	}

	uint64_t chainTag() {
		uint32_t mode = ((core.msr >> 5) & 1) | ((core.msr >> 13) & 2); // IR, PR
		return makeTag(mmu.cache.generation + jit.generation, mode);
	}

	#if STATS
	uint64_t instrsExecuted;
	#endif

	// Instructions that the time of the core counted, with those of skipInstrs
	uint64_t instrClock() { return instrsCounted; }

	// Moves the time on as if instrs instructions ran (decrementer and
	// interrupt checks as in execute); for the HLE debug aids (PPCHacks)
	void skipInstrs(uint32_t instrs);

	// HLE debug aids of src/hacks, called by execute while one is enabled
	PPCHacks hacks;
	
	#if METRICS
	PPCMetrics metrics;
	#endif

private:
	friend class PPCHacks;

	JIT_ABI uint32_t execute(uint32_t limit);
	bool startsSlice(uint32_t page);
	void setJITTags(bool debugPoints);
	void clearJITTables();

	static uint64_t makeTag(uint64_t generation, uint32_t mode) {
		uint32_t tag = 0x80000000 | ((uint32_t)generation & 0x1FFFFFFF) << 2 | mode;
		return (uint64_t)tag << 32;
	}

	// An access was translated: remember its block for the translated code if
	// it is RAM. The block of the write gather pipe is left out for stores
	// (a mtspr to WPAR or HID2 invalidates the translations).
	void jitCacheBlock(JITTLBEntry *table, uint32_t virt, uint32_t phys, bool write) {
		if (isHardware(phys)) return;
		if (write && (core.sprs[PPCCore::HID2] & 0x40000000) &&
			(core.sprs[PPCCore::WPAR] >> 17) == (phys >> 17)) return;

		JITTLBEntry &entry = table[(virt >> 17) % JIT_TLB_ENTRIES];
		entry.tag = dataTag() + (virt >> 17);
		entry.offset = (uint64_t)jitMemBase + phys - virt;
	}

	uint64_t jitEra; // of the tags, see setJITTags
	void updateTimer(uint32_t instrs);
	void followARM();
	bool hasDebugPoints();
	void checkDebugPoints();
	void checkInterrupts();
	void applySnoop();

	std::set<uint64_t> batsLogged;

	// Instructions per time base tick (time base: bus / 4 = 62.16 MHz, core
	// 1.24 GHz [R], 20 cycles per tick): Options::ppcInstrsPerTick (--timing).
	// Measured with ppc_bench, console time base ticks against the
	// instructions of the same kernels: 0.65 (cache misses) to 33, median
	// 19.9. --timing free changes it all
	// the time (followARM).
	uint32_t instrsPerTick;
	uint64_t instrsCounted;
	uint64_t nextFollow; // instrsCounted at the next followARM

	// --timing free: the ratio doubles for every FOLLOW_STEP time base ticks
	// that the core is ahead of the ARM, up to 2^FOLLOW_MAX_SHIFT [V, tuned:
	// a core that runs 20 instructions per tick is 0.28 ms ahead, about
	// TimeSync::WINDOW]
	static const int FOLLOW_STEP = 4096;
	// Instructions between two calls [V]: a fixed number of ticks would take
	// long at a high ratio, when the ARM goes on after it waited for the GPU
	static const int FOLLOW_INSTRS = 16384;
	static const int FOLLOW_MAX_SHIFT = 10;
	
	int timer;
	uint32_t tickInstrs;
	
	WGController *wg;
	
	ConsoleLogger printer;
	FileLogger coslog;
};

