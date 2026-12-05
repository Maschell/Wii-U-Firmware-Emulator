
#include "armmmu.h"
#include "common/logger.h"


ARMMMU::ARMMMU(PhysicalMemory *physmem, ARMCore *core) {
	this->physmem = physmem;
	this->core = core;
	
	TLBEntry invalid = {0, 0, 0, 0}; // epoch 0 is never current
	tlb.assign(3 * 2 * TLB_SIZE, invalid);
	tableChanges = 0;
	
	reset();
}

void ARMMMU::changeTable() {
	tableChanges++;
}

bool ARMMMU::translateCached(uint32_t *addr, MemoryAccess type, bool supervisor) {
	uint32_t page = *addr >> 12;
	TLBEntry &entry = tlb[((int)type * 2 + supervisor) * TLB_SIZE + (page % TLB_SIZE)];
	uint64_t current = epoch();
	if (entry.epoch == current && entry.page == page) {
		// The same as translateFromTable
		cache.update(type, supervisor, *addr, entry.base, entry.mask);
		*addr = entry.base + (*addr & entry.mask);
		return true;
	}
	
	uint32_t base, mask;
	if (!translateFromTable(addr, type, supervisor, &base, &mask)) {
		return false;
	}
	if (mask) {
		entry.epoch = current;
		entry.page = page;
		entry.base = base;
		entry.mask = mask;
	}
	return true;
}

void ARMMMU::reset() {
	cache.reset();
}

bool ARMMMU::checkPermissions(MemoryAccess type, bool supervisor, int ap) {
	if (ap == 0) return false;
	else {
		if (supervisor) return true;
		
		if (ap == 1) return false;
		if (ap == 2) return type != MemoryAccess::DataWrite;
		return true;
	}
}

void ARMMMU::signalFault(MemoryAccess type, uint32_t addr, int domain, int status) {
	core->far = addr;
	if (type == MemoryAccess::Instruction) {
		core->ifsr = status;
	}
	else {
		core->dfsr = status | (domain << 4);
		if (type == MemoryAccess::DataWrite) {
			core->dfsr |= 0x800;
		}
	}
}

// base and mask: the translation (physical base of the page or section and
// the mask of the offset), mask 0 if it must not be cached in the TLB
bool ARMMMU::translateFromTable(uint32_t *addr, MemoryAccess type, bool supervisor, uint32_t *base, uint32_t *mask) {
	uint32_t firstLevelOffs = (*addr >> 20) * 4;
	uint32_t firstLevelAddr = core->ttbr + firstLevelOffs;
	uint32_t firstLevelDesc = physmem->read<uint32_t>(firstLevelAddr);
	
	int domain = (firstLevelDesc >> 5) & 0xF;
	int firstLevelType = firstLevelDesc & 3;
	if (firstLevelType == 0) {
		signalFault(type, *addr, domain, 5);
		return false;
	}
	else if (firstLevelType == 1) {
		uint32_t secondLevelBase = firstLevelDesc & ~0x3FF;
		uint32_t secondLevelOffs = ((*addr >> 12) & 0xFF) * 4;
		uint32_t secondLevelAddr = secondLevelBase + secondLevelOffs;
		uint32_t secondLevelDesc = physmem->read<uint32_t>(secondLevelAddr);
		
		int secondLevelType = secondLevelDesc & 3;
		if (secondLevelType == 0) {
			signalFault(type, *addr, domain, 7);
			return false;
		}
		else if (secondLevelType == 2) {
			int subpage = (*addr & 0xFFF) / 0x400;
			int ap = (secondLevelDesc >> (4 + subpage * 2)) & 3;
			if (!checkPermissions(type, supervisor, ap)) {
				signalFault(type, *addr, domain, 15);
				return false;
			}
			uint32_t pageBase = secondLevelDesc & ~0xFFF;
			cache.update(type, supervisor, *addr, pageBase, 0xFFF);
			
			// The same access permissions for all four 1 KB subpages
			uint32_t aps = (secondLevelDesc >> 4) & 0xFF;
			bool uniform = aps == (aps & 3) * 0x55;
			*base = pageBase;
			*mask = uniform ? 0xFFF : 0;
			*addr = pageBase + (*addr & 0xFFF);
		}
		else {
			Logger::warning("Unsupported second-level descriptor type: %i", secondLevelType);
			return false;
		}
	}
	else if (firstLevelType == 2) {
		int ap = (firstLevelDesc >> 10) & 3;
		if (!checkPermissions(type, supervisor, ap)) {
			signalFault(type, *addr, domain, 13);
			return false;
		}
		
		uint32_t sectionBase = firstLevelDesc & ~0xFFFFF;
		cache.update(type, supervisor, *addr, sectionBase, 0xFFFFF);
		*base = sectionBase;
		*mask = 0xFFFFF;
		*addr = sectionBase + (*addr & 0xFFFFF);
	}
	else {
		Logger::warning("Unsupported first-level descriptor type: %i", firstLevelType);
		return false;
	}
	return true;
}
