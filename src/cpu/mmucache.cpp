
#include "mmucache.h"

#include "common/logger.h"

#include <cstring>


MMUCache::MMUCache() {
	generation = 0;
	reset();
}

void MMUCache::reset() {
	invalidate();
	
	#if STATS
	hits = 0;
	misses = 0;
	#endif
}

void MMUCache::invalidate() {
	generation++;
	memset(entries, 0xFF, sizeof(entries));
}

void MMUCache::update(MemoryAccess type, bool supervisor, uint32_t vaddr, uint32_t paddr, uint32_t mask) {
	MMUCacheEntry &entry = entries[(int)type * 2 + supervisor][indexOf(vaddr)];
	entry.vaddr = vaddr & ~mask;
	entry.paddr = paddr;
	entry.mask = mask;
}

