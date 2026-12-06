
#include "ppcmmu.h"


PPCMMU::PPCMMU(PhysicalMemory *physmem, PPCCore *core) {
	this->physmem = physmem;
	this->core = core;
	fault = 0;
	
	BATResult invalid = {0, NO_MATCH, 0}; // generation 0 is never current
	batResults.assign(3 * 2 * 0x8000, invalid);
}

void PPCMMU::reset() {
	cache.reset();
	fault = 0;
}

// Translation is enabled and the address missed the MMUCache. The order of
// the checks follows the exception priorities (page fault, BAT protection,
// direct-store segment, TLB protection): a BAT match decides, else the segment and the page table.
bool PPCMMU::translateUncached(uint32_t *addr, MemoryAccess type, bool supervisor, bool probe) {
	bool fetch = type == MemoryAccess::Instruction;
	
	Result result = translateBATCached(addr, fetch ? PPCCore::IBAT0U : PPCCore::DBAT0U, type, supervisor, probe);
	if (result == MATCH) return true;
	if (result == PROTECTION) {
		fault = FAULT_PROTECTION;
		return false;
	}
	if (result == GUARDED) {
		fault = FAULT_FETCH;
		return false;
	}
	
	// SR[T] = 1: the Espresso has no direct-store interface: DSI with
	// DSISR[5], ISI with SRR1[3]
	uint32_t segment = core->sr[*addr >> 28];
	if (segment >> 31) {
		fault = fetch ? FAULT_FETCH : FAULT_DIRECT_STORE;
		return false;
	}
	
	// SR[N] = 1: no instruction fetch (ISI with SRR1[3])
	if (fetch && (segment & 0x10000000)) {
		fault = FAULT_FETCH;
		return false;
	}
	
	// Page translation in large page mode (128 KB pages, page index
	// EA[4:14], page offset EA[15:31]; how the page size is selected is not
	// known, the emulator always uses large pages, the page tables of Cafe OS are found with this
	// hash [V])
	uint32_t pageIndex = (*addr >> 17) & 0x7FF;
	uint32_t vsid = segment & 0xFFFFFF;
	
	bool key = supervisor ? (segment >> 30) & 1 : (segment >> 29) & 1;
	
	uint32_t primaryHash = (vsid & 0x7FFFF) ^ pageIndex;
	result = searchPageTable(addr, vsid, pageIndex, primaryHash, false, key, type, supervisor, probe);
	if (result == NO_MATCH) {
		result = searchPageTable(addr, vsid, pageIndex, ~primaryHash, true, key, type, supervisor, probe);
	}
	
	if (result == MATCH) return true;
	if (result == PROTECTION) fault = FAULT_PROTECTION;
	else if (result == GUARDED) fault = FAULT_FETCH;
	else fault = FAULT_PAGE;
	return false;
}

PPCMMU::Result PPCMMU::translateBATCached(uint32_t *addr, int bat, MemoryAccess type, bool supervisor, bool probe) {
	BATResult &cached = batResults[((int)type * 2 + supervisor) * 0x8000 + (*addr >> 17)];
	if (cached.generation != cache.generation) {
		uint32_t phys = *addr;
		cached.result = translateBAT(&phys, bat, type, supervisor, probe);
		cached.block = phys >> 17;
		cached.generation = cache.generation;
		if (cached.result == MATCH) *addr = phys;
		return cached.result;
	}
	
	if (cached.result != MATCH) {
		return cached.result;
	}
	
	// The same as translateBAT
	if (!probe) {
		cache.update(type, supervisor, *addr, cached.block << 17, 0x1FFFF);
	}
	*addr = (*addr & 0x1FFFF) | (cached.block << 17);
	return MATCH;
}

// BAT registers (PowerPC OEA). A BAT that is valid for the
// privilege level (Vs/Vp) and matches the address decides the access: a
// protection violation is a BAT protection violation, the page
// table is not searched. BAT4-7 are only used when HID4[SBE] = 1; the bit,
// HID4 bit 6, is [R] Dolphin (Broadway HID4).
PPCMMU::Result PPCMMU::translateBAT(uint32_t *addr, int bat, MemoryAccess type, bool supervisor, bool probe) {
	bool write = type == MemoryAccess::DataWrite;
	int count = core->sprs[PPCCore::HID4] & 0x02000000 ? 8 : 4;
	for (int i = 0; i < count; i++) {
		uint32_t batu = core->sprs[bat + i * 2 + i / 4 * 8];
		uint32_t batl = core->sprs[bat + i * 2 + i / 4 * 8 + 1];
		
		bool vp = batu & 1;
		bool vs = batu & 2;
		if (!((vp && !supervisor) || (vs && supervisor))) continue;
		
		uint32_t addrMask = ~((batu >> 2) & 0x7FF);
		uint32_t effectiveBlock = batu >> 17;
		uint32_t addrBlock = *addr >> 17;
		if ((effectiveBlock & addrMask) != (addrBlock & addrMask)) continue;
		
		// PP: 00 no access, x1 read only, 10 read/write
		int pp = batl & 3;
		if (!pp || ((pp & 1) && write)) return PROTECTION;
		
		// Instruction fetch from guarded memory (BATL G, WIMG in bits 25-28
		// [R] PowerPC OEA: ISI with SRR1[3])
		if (type == MemoryAccess::Instruction && (batl & 8)) return GUARDED;
		
		uint32_t brpn = batl >> 17;
		addrBlock = (addrBlock & ~addrMask) | (brpn & addrMask);
		if (!probe) {
			cache.update(type, supervisor, *addr, addrBlock << 17, 0x1FFFF);
		}
		*addr = (*addr & 0x1FFFF) | (addrBlock << 17);
		return MATCH;
	}
	return NO_MATCH;
}

// Page table search: the first PTE that matches
// decides. Its R bit is set; if the access is allowed and is a store, its C
// bit too. PTE word 1: RPN 0-19, R 23, C 24,
// WIMG 25-28, PP 30-31 ([R] PowerPC OEA).
PPCMMU::Result PPCMMU::searchPageTable(
	uint32_t *addr, uint32_t vsid, uint32_t pageIndex,
	uint32_t hash, bool secondary, int key, MemoryAccess type,
	bool supervisor, bool probe
) {
	bool write = type == MemoryAccess::DataWrite;
	uint32_t sdr1 = core->sprs[PPCCore::SDR1];
	uint32_t pageTable = sdr1 & 0xFFFF0000;
	uint32_t pageMask = sdr1 & 0x1FF;
	uint32_t maskedHash = hash & ((pageMask << 10) | 0x3FF);
	uint32_t api = pageIndex >> 5;
	
	uint32_t pteAddr = pageTable | (maskedHash << 6);
	translatePhysical(&pteAddr);
	
	for (int i = 0; i < 8; i++, pteAddr += 8) {
		// PTE reads and the R/C updates are done as in real addressing mode
		uint32_t pteHi = physmem->read<uint32_t>(pteAddr);
		uint32_t pteLo = physmem->read<uint32_t>(pteAddr + 4);
		
		if (!(pteHi >> 31)) continue;
		if (((pteHi >> 6) & 1) != secondary) continue;
		if (((pteHi >> 7) & 0xFFFFFF) != vsid) continue;
		if ((pteHi & 0x3F) != api) continue;
		
		// PP with the key of the segment: 00 no access with key 1, 01 read
		// only with key 1, 10 read/write, 11 read only
		int pp = pteLo & 3;
		bool allowed = !(key && !pp) && !(write && (pp == 3 || (key && pp == 1)));
		
		uint32_t history = 0x100; // R
		if (allowed && write) history |= 0x80; // C
		if (!probe && (pteLo & history) != history) {
			physmem->write<uint32_t>(pteAddr + 4, pteLo | history);
		}
		
		if (!allowed) return PROTECTION;
		if (type == MemoryAccess::Instruction && (pteLo & 8)) return GUARDED;
		
		// Translate address: for large pages only RPN[0:14] is used,
		// RPN[15:19] is unused
		if (!probe) {
			cache.update(type, supervisor, *addr, pteLo & 0xFFFE0000, 0x1FFFF);
		}
		*addr = (pteLo & 0xFFFE0000) | (*addr & 0x1FFFF);
		return MATCH;
	}
	return NO_MATCH;
}
