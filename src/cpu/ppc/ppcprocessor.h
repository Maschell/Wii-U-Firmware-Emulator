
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
		
		*value = physmem->read<T>(addr);
		return true;
	}
	
	template <class T>
	bool write(uint32_t addr, T value) {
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
	char *jitHostPage;
	bool jitCodeChanged;
	
	// MMU cache entries (MMUCache::ENTRIES) of the data reads and writes of
	// the block (the MSR does not change in a block): the code accesses RAM
	// inline on a hit. With data translation off or watchpoints set they
	// point to jitNoEntries, which never match, and every access calls
	// read/write.
	MMUCacheEntry *jitReadEntry;
	MMUCacheEntry *jitWriteEntry;
	static MMUCacheEntry jitNoEntries[MMUCache::ENTRIES];
	
	#if STATS
	uint64_t instrsExecuted;
	#endif

	// Instructions since the core joined the emulated time (TimeSync)
	uint64_t instrClock() { return syncTime * instrsPerTick + tickInstrs; }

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

	uint32_t execute(uint32_t limit);
	void updateTimer(uint32_t instrs);
	bool hasDebugPoints();
	void checkDebugPoints();
	void checkInterrupts();
	void applySnoop();

	std::set<uint64_t> batsLogged;

	// Instructions per time base tick (time base: bus / 4 = 62.16 MHz, core
	// 1.24 GHz [R], 20 cycles per tick): Options::ppcInstrsPerTick (--timing).
	// Measured with ppc_bench, console time base ticks against the
	// instructions of the same kernels: 0.65 (cache misses) to 33, median
	// 19.9.
	uint32_t instrsPerTick;
	
	int timer;
	uint32_t tickInstrs;
	
	WGController *wg;
	
	ConsoleLogger printer;
	FileLogger coslog;
};

