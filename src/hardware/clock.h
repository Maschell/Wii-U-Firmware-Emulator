#pragma once

#include <atomic>
#include <cstdint>


// Emulated time. Hardware::update() advances the clock by one tick of the
// Latte timer (LT_TIMER); all device timing is derived from it, never from
// the host clock. The tick rate follows the Hollywood timer (243 MHz / 128)
// [R: wiibrew], it is not checked on Latte yet [V].
class EmulatedClock {
public:
	static const uint64_t FREQUENCY = 1898437;
	
	void reset() { ticks = 0; }
	void tick() { ticks++; }
	uint64_t now() { return ticks; }
	
private:
	std::atomic<uint64_t> ticks;
};
