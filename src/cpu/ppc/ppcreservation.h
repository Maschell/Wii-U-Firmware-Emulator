#pragma once

#include <cstdint>
#include <cstddef>
#include <atomic>
#include <mutex>


// lwarx/stwcx. reservations of the three PPC cores. The cores run on their
// own host threads, so the check and the store of stwcx. must be atomic with
// respect to the other cores. Reservations are kept per core on the physical
// 32 byte granule (cache line); any store to the granule cancels them.
class PPCReservation {
public:
	PPCReservation();
	
	void reset();
	
	// lwarx: reserves the granule of the physical address for the core
	void reserve(int core, uint32_t addr);
	
	// stwcx.: stores the value if the core still holds the reservation
	// (atomically), cancels all reservations of the granule and returns
	// whether the store was done.
	template <class F>
	bool storeConditional(int core, uint32_t addr, F store) {
		std::lock_guard<std::mutex> guard(mutex);
		uint32_t granule = addr & ~0x1F;
		bool success = granules[core] == granule;
		granules[core] = INVALID;
		if (success) {
			cancel(granule);
			store();
		}
		return success;
	}
	
	// Plain store: cancels the reservations of the granule. The store is
	// done under the lock if a reservation is affected, so it cannot slip
	// between the check and the store of a stwcx. on another core.
	template <class F>
	void store(uint32_t addr, F store) {
		uint32_t granule = addr & ~0x1F;
		if (granules[0] != granule && granules[1] != granule && granules[2] != granule) {
			store();
			return;
		}
		std::lock_guard<std::mutex> guard(mutex);
		cancel(granule);
		store();
	}
	
	// Offset of the granules of the three cores (uint32_t each), the PPC JIT
	// code does the check of store inline
	static size_t granulesOffset() {
		return offsetof(PPCReservation, granules);
	}
	
private:
	static const uint32_t INVALID = 0xFFFFFFFF;
	
	void cancel(uint32_t granule);
	
	std::mutex mutex;
	std::atomic<uint32_t> granules[3];
};
