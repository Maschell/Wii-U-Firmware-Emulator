#include "cpu/ppc/ppcsnoop.h"


PPCSnoop::PPCSnoop() {
	reset();
}

void PPCSnoop::reset() {
	std::lock_guard<std::mutex> guard(mutex);
	for (int i = 0; i < 3; i++) {
		pages[i].clear();
		tlbs[i] = false;
		flags[i] = false;
	}
}

void PPCSnoop::icbi(int core, uint32_t addr) {
	std::lock_guard<std::mutex> guard(mutex);
	for (int i = 0; i < 3; i++) {
		if (i != core) {
			pages[i].insert(addr & ~0xFFF);
			flags[i].store(true, std::memory_order_release);
		}
	}
}

void PPCSnoop::tlbie(int core) {
	std::lock_guard<std::mutex> guard(mutex);
	for (int i = 0; i < 3; i++) {
		if (i != core) {
			tlbs[i] = true;
			flags[i].store(true, std::memory_order_release);
		}
	}
}

void PPCSnoop::take(int core, std::set<uint32_t> *pages, bool *tlb) {
	std::lock_guard<std::mutex> guard(mutex);
	pages->swap(this->pages[core]);
	this->pages[core].clear();
	*tlb = tlbs[core];
	tlbs[core] = false;
	flags[core] = false;
}
