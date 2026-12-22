
#pragma once

#include "cpu/arm/armcore.h"
#include "cpu/mmucache.h"
#include "physicalmemory.h"
#include "enum.h"

#include <vector>
#include <cstdint>


class ARMMMU {
public:
	ARMMMU(PhysicalMemory *physmem, ARMCore *core);
	
	void reset();
	
	// Called on every instruction fetch and memory access (inline)
	bool translate(uint32_t *addr, MemoryAccess type, bool supervisor) {
		if (!(core->control & 1)) return true;
		if (cache.translate(addr, type, supervisor)) {
			return true;
		}
		return translateCached(addr, type, supervisor);
	}
	
	// The translation table base changed (CP15 c2)
	void changeTable();
	
	MMUCache cache;

	// Changes whenever a translation may have become invalid
	uint64_t epoch() { return cache.generation + tableChanges; }

private:
	bool translateCached(uint32_t *addr, MemoryAccess type, bool supervisor);
	bool translateFromTable(uint32_t *addr, MemoryAccess type, bool supervisor, uint32_t *base, uint32_t *mask);
	bool checkPermissions(MemoryAccess type, bool supervisor, int ap);
	void signalFault(MemoryAccess type, uint32_t addr, int domain, int status);
	
	// Results of the table walk per 4 KB page (direct mapped), per access
	// type and privilege level. An entry is valid while its epoch is
	// current: every TLB invalidation (MMUCache) and every write of the
	// translation table base makes all entries invalid. Small pages whose
	// subpages have different access permissions and faults are not
	// cached, so a hit gives the same result as the walk.
	struct TLBEntry {
		uint64_t epoch;
		uint32_t page; // virtual address >> 12
		uint32_t base;
		uint32_t mask;
	};
	
	static const int TLB_SIZE = 4096;
	
	std::vector<TLBEntry> tlb;
	uint64_t tableChanges;
	
	PhysicalMemory *physmem;
	ARMCore *core;
};
