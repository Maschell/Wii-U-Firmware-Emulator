#pragma once

#include <cstdint>
#include <atomic>
#include <mutex>
#include <set>


// Address-only transactions that one core puts on the bus and the other two
// cores snoop: icbi invalidates the instruction
// cache set and tlbie the TLB congruency set on every core. The cores run on
// their own host threads and a core may be running the JIT page that another
// core invalidates, so each core applies the requests of the others itself,
// before its next instruction.
class PPCSnoop {
public:
	PPCSnoop();

	void reset();

	// icbi on a core: the other cores drop the code of the physical page
	void icbi(int core, uint32_t addr);

	// tlbie on a core: the other cores drop their cached translations
	void tlbie(int core);

	// Checked before every instruction, so it does not take the lock
	bool pending(int core) {
		return flags[core].load(std::memory_order_acquire);
	}

	// Takes the requests for the core: the physical pages to invalidate and
	// whether the cached translations must be dropped
	void take(int core, std::set<uint32_t> *pages, bool *tlb);

private:
	std::mutex mutex;
	std::atomic<bool> flags[3];
	std::set<uint32_t> pages[3];
	bool tlbs[3];
};
