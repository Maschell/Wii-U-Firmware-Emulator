
#pragma once

#include "cpu/ppc/ppccore.h"
#include "cpu/mmucache.h"
#include "physicalmemory.h"
#include "enum.h"

#include <vector>
#include <cstdint>


class PPCMMU {
public:
	PPCMMU(PhysicalMemory *physmem, PPCCore *core);
	
	void reset();
	
	// Causes of a failed translation, as DSISR bits for data accesses and
	// SRR1 bits for instruction fetches
	static const uint32_t FAULT_PAGE = 0x40000000; // DSISR[1], SRR1[1]: no PTE
	static const uint32_t FAULT_PROTECTION = 0x08000000; // DSISR[4], SRR1[4]
	static const uint32_t FAULT_DIRECT_STORE = 0x04000000; // DSISR[5]: SR[T] = 1
	static const uint32_t FAULT_FETCH = 0x10000000; // SRR1[3]: SR[N], SR[T] or guarded
	
	// Called on every instruction fetch and memory access: translation off
	// and hits in the cache are handled inline. On failure fault holds the
	// cause. probe: a translation for the emulator itself (debugger, syslog
	// tap, the pages that icbi drops): neither the cache nor the R and C bits
	// of the page table change.
	bool translate(uint32_t *addr, MemoryAccess type, bool supervisor, bool probe = false) {
		bool enabled = type == MemoryAccess::Instruction ? core->msr & 0x20 : core->msr & 0x10;
		if (enabled && !cache.translate(addr, type, supervisor)) {
			if (!translateUncached(addr, type, supervisor, probe)) {
				return false;
			}
		}
		translatePhysical(addr);
		return true;
	}
	
	MMUCache cache;
	uint32_t fault;
	
private:
	void translatePhysical(uint32_t *addr) {
		if (*addr >= 0xFFE00000) {
			*addr = *addr - 0xFFE00000 + 0x08000000;
		}
	}
	
	enum Result {
		MATCH, NO_MATCH, PROTECTION, GUARDED
	};
	
	bool translateUncached(uint32_t *addr, MemoryAccess type, bool supervisor, bool probe);
	Result translateBAT(uint32_t *addr, int bat, MemoryAccess type, bool supervisor, bool probe);
	Result translateBATCached(uint32_t *addr, int bat, MemoryAccess type, bool supervisor, bool probe);
	Result searchPageTable(
		uint32_t *addr, uint32_t vsid, uint32_t pageIndex, uint32_t hash,
		bool secondary, int key, MemoryAccess type, bool supervisor, bool probe
	);
	
	// Result of translateBAT for every 128 KB block of the effective address
	// space, per access type and privilege level. The BAT match only depends
	// on these and on the BAT registers, and every BAT write invalidates the
	// MMUCache, so an entry is valid while its generation is the one of
	// the MMUCache. block: physical block number (address >> 17) on a MATCH.
	struct BATResult {
		uint64_t generation;
		Result result;
		uint32_t block;
	};
	
	std::vector<BATResult> batResults;
	
	PhysicalMemory *physmem;
	PPCCore *core;
};
