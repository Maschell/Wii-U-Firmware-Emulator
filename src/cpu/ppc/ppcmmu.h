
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
	
	// Called on every instruction fetch and memory access: translation off
	// and hits in the cache are handled inline
	bool translate(uint32_t *addr, MemoryAccess type, bool supervisor) {
		bool enabled = type == MemoryAccess::Instruction ? core->msr & 0x20 : core->msr & 0x10;
		if (enabled && !cache.translate(addr, type, supervisor)) {
			if (!translateUncached(addr, type, supervisor)) {
				return false;
			}
		}
		translatePhysical(addr);
		return true;
	}
	
	MMUCache cache;
	
private:
	void translatePhysical(uint32_t *addr) {
		if (*addr >= 0xFFE00000) {
			*addr = *addr - 0xFFE00000 + 0x08000000;
		}
	}
	
	bool translateUncached(uint32_t *addr, MemoryAccess type, bool supervisor);
	bool translateBAT(uint32_t *addr, int bat, MemoryAccess type, bool supervisor);
	bool translateBATCached(uint32_t *addr, int bat, MemoryAccess type, bool supervisor);
	bool searchPageTable(
		uint32_t *addr, uint32_t vsid, uint32_t pageIndex, uint32_t hash,
		bool secondary, int key, MemoryAccess type, bool supervisor
	);
	
	// Result of translateBAT for every 128 KB block of the effective address
	// space, per access type and privilege level. The BAT match only depends
	// on these and on the BAT registers, and every BAT write invalidates the
	// MMUCache, so an entry is valid while its generation is the one of
	// the MMUCache. block: physical block number (address >> 17) or
	// BAT_NO_MATCH.
	struct BATResult {
		uint64_t generation;
		uint32_t block;
	};
	
	static const uint32_t BAT_NO_MATCH = 0xFFFFFFFF;
	
	std::vector<BATResult> batResults;
	
	PhysicalMemory *physmem;
	PPCCore *core;
};
