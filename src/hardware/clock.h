#pragma once

#include <atomic>
#include <cstdint>


// Emulated time. Hardware::update() advances the clock by one tick of the
// Latte timer (LT_TIMER); all device timing is derived from it, never from
// the host clock. Measured on a retail console (LT_TIMER read from IOSU twice,
// 60 s apart): 1942273 Hz +-0.3%, i.e. the bus clock 248.625 MHz / 128 [R: wut
// OSSystemInfo busClockSpeed], not 243 MHz / 128 as on Hollywood [R: wiibrew].
class EmulatedClock {
public:
	static const uint64_t FREQUENCY = 1942382;
	
	void reset() { ticks = 0; }
	void tick() { ticks++; }
	uint64_t now() { return ticks; }
	
private:
	std::atomic<uint64_t> ticks;
};
