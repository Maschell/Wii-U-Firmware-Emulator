
#pragma once

#include "cpu/ppc/ppccore.h"
#include "cpu/ppc/ppcmetrics.h"
#include "cpu/ppc/ppcreservation.h"
#include "cpu/ppc/ppccodegenerator.h"
#include "cpu/ppc/ppcmmu.h"
#include "cpu/processor.h"
#include "cpu/jit.h"

#include "hardware/pi.h"
#include "logger.h"
#include "config.h"
#include "enum.h"

#include <atomic>


class Emulator;

class PPCProcessor : public Processor {
public:
	PPCProcessor(Emulator *emulator, PPCReservation *reservation, int index);
	
	template <class T>
	bool read(uint32_t addr, T *value) {
		#if WATCHPOINTS
		checkWatchpoints(false, true, addr, sizeof(T));
		#endif
		
		bool supervisor = !(core.msr & 0x4000);
		if (!mmu.translate(&addr, MemoryAccess::DataRead, supervisor)) {
			core.sprs[PPCCore::DAR] = addr;
			core.sprs[PPCCore::DSISR] = 0x40000000;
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
			core.sprs[PPCCore::DSISR] = 0x42000000;
			core.triggerException(PPCCore::DSI);
			return false;
		}
		
		#if WATCHPOINTS
		checkWatchpoints(true, false, addr, sizeof(T));
		#endif
		
		if (addr == (core.sprs[PPCCore::WPAR] & ~0x1F)) {
			if (core.sprs[PPCCore::HID2] & 0x40000000) {
				wg->write_data(value);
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
	
	void copy(uint32_t dst, uint32_t src, uint32_t size);
	
	void step();
	void reset();
	
	PPCCore core;
	PPCMMU mmu;
	PPCReservation *reservation;
	
	JIT<PPCCodeGenerator, uint32_t> jit;
	
	#if STATS
	uint64_t instrsExecuted;
	#endif
	
	#if METRICS
	PPCMetrics metrics;
	#endif

	// SCR (SPR 947) is shared by all PPC cores (core 0 writes the wake up
	// bits of core 1 and 2 into it). Setting bit 0x100000 >> n requests an
	// inter-core interrupt (ICI, vector 0x1700) on core n; the kernel's ICI
	// handler clears the bits again. A rising bit is latched for the target
	// core, so a later clear by another core does not lose the request.
	static uint32_t readSCR();
	static void writeSCR(uint32_t value);

private:
	void updateTimer();
	void checkDebugPoints();
	void checkInterrupts();

	static std::atomic<uint32_t> scr;
	static std::atomic<uint32_t> iciRequests[3];
	uint32_t iciHandled;

	int timer;
	
	WGController *wg;
	
	ConsoleLogger printer;
	FileLogger coslog;
};

