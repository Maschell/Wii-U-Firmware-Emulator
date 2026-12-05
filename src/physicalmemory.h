
#pragma once

#include "common/endian.h"
#include "common/buffer.h"
#include "hardware.h"

#include <string>
#include <vector>
#include <mutex>
#include <atomic>
#include <functional>
#include <algorithm>

#include <cstdint>
#include <cstddef>


inline bool isHardware(uint32_t addr) {
	return (addr & 0xFE400000) == 0x0C000000 || (addr & 0xFE000000) == 0xD0000000;
}


class PhysicalMemory {
public:
	PhysicalMemory(Hardware *hardware);
	~PhysicalMemory();
	
	template <class T>
	T read(uint32_t addr) {
		if (isHardware(addr)) {
			return hardware->read<T>(addr);
		}
		T value = *(T *)(mem + addr);
		Endian::swap(&value);
		return value;
	}
	
	// Writes by devices (GPU, DMA, IPC, ...) and the debugger. They are
	// checked against the device write watchpoints.
	template <class T>
	void write(uint32_t addr, T value) {
		if (isHardware(addr)) {
			hardware->write<T>(addr, value);
		}
		else {
			if (device_watch_count.load(std::memory_order_relaxed)) {
				checkDeviceWatch(addr, sizeof(T));
			}
			Endian::swap(&value);
			*(T *)(mem + addr) = value;
		}
	}

	// Writes by CPU instructions. The CPU checks its own watchpoints.
	template <class T>
	void writeFromCPU(uint32_t addr, T value) {
		if (isHardware(addr)) {
			hardware->write<T>(addr, value);
		}
		else {
			Endian::swap(&value);
			*(T *)(mem + addr) = value;
		}
	}

	// Host address of RAM (not MMIO): the PPC JIT compares the
	// instructions in place
	char *hostPointer(uint32_t addr) {
		return mem + addr;
	}
	
	void read(uint32_t addr, void *buffer, size_t size);
	void write(uint32_t addr, const void *buffer, size_t size);

	Buffer read(uint32_t addr, size_t size);
	void write(uint32_t addr, Buffer data);

	// Device write watchpoints (physical addresses). The handler is called
	// before the write, with the address and size of the write.
	void addDeviceWatch(uint32_t addr);
	bool removeDeviceWatch(uint32_t addr); // returns false if not watched
	void clearDeviceWatches();
	void setDeviceWatchHandler(std::function<void(uint32_t, uint32_t, uint32_t)> handler);

private:
	void checkDeviceWatch(uint32_t addr, size_t size);

	char *mem;

	Hardware *hardware;

	std::mutex device_watch_mutex;
	std::vector<uint32_t> device_watches;
	std::atomic<int> device_watch_count;
	std::function<void(uint32_t, uint32_t, uint32_t)> device_watch_handler;
};

template <> std::string PhysicalMemory::read<std::string>(uint32_t addr);
template <> void PhysicalMemory::write<std::string>(uint32_t addr, std::string value);
