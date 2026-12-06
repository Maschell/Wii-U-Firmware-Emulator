
#pragma once

#include "enum.h"
#include "config.h"

#include <cstdint>


struct MMUCacheEntry {
	uint32_t vaddr;
	uint32_t paddr;
	uint32_t mask;
};


// Translations per access type and privilege level, ENTRIES of them
// indexed by bits 12-17 of the virtual address (an entry may cover more than
// one 4 KB page: BAT blocks, ARM sections)
class MMUCache {
public:
	static const int ENTRIES = 64;
	
	static int indexOf(uint32_t vaddr) {
		return (vaddr >> 12) & (ENTRIES - 1);
	}
	
	MMUCache();
	
	void reset();
	void invalidate();
	void update(MemoryAccess type, bool supervisor, uint32_t vaddr, uint32_t paddr, uint32_t mask);
	
	// Called on every instruction fetch and memory access (inline)
	bool translate(uint32_t *addr, MemoryAccess type, bool supervisor) {
		MMUCacheEntry &entry = entries[(int)type * 2 + supervisor][indexOf(*addr)];
		uint32_t mask = entry.mask;
		if ((*addr & ~mask) == entry.vaddr) {
			*addr = (*addr & mask) | entry.paddr;
			#if STATS
			hits++;
			#endif
			return true;
		}
		#if STATS
		misses++;
		#endif
		return false;
	}
	
	// The ENTRIES entries that translate uses (read by the PPC JIT code)
	MMUCacheEntry *entrySet(MemoryAccess type, bool supervisor) {
		return entries[(int)type * 2 + supervisor];
	}
	
	// Incremented by every invalidate(): lets other translation caches
	// (PPCMMU::translateBATCached) drop their entries at the same time
	uint64_t generation;
	
	#if STATS
	uint64_t hits;
	uint64_t misses;
	#endif
	
private:
	MMUCacheEntry entries[6][ENTRIES];
};
