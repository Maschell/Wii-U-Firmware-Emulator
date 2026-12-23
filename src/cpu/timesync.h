
#pragma once

#include "config.h"

#include <condition_variable>
#include <atomic>
#include <mutex>
#include <cstdint>


class Processor;


// One emulated time for the ARM and the three PPC cores, which run on their
// own host threads. Every core reports
// its emulated time in PPC time base ticks (bus clock / 4, 32 per tick of the
// EmulatedClock); a core that is more than WINDOW ahead of the slowest running
// core waits until that core catches up. Without this a host stall of one
// thread (the ARM thread runs the devices, the DSP and the GPU command
// processor) lets the time of the other cores run on, and guest timeouts
// that span cores expire too early (sndcore2 stop_os_audio_transition waits
// 25 ms for the DSP). Disabled and paused cores do not hold the
// others back.
class TimeSync {
public:
	// Processor indices: 0 = ARM, 1-3 = PPC cores (the DSP is stepped by the
	// ARM thread, Hardware::update)
	static const int CORES = 4;

	// Time base ticks per tick of the EmulatedClock: bus / 4 against
	// bus / 128 [R: wut OSSystemInfo busClockSpeed, timeBaseFrequency]
	static const uint64_t TICKS_PER_CLOCK = 32;

	// Allowed lead over the slowest core: 16384 ticks = 0.26 ms. Small against
	// the guest timeouts (1 ms polls of sndcore2), large against the steps in
	// which the cores report (STEP) [V, measure].
	static const uint64_t WINDOW = 16384;

	// --timing free: allowed lead of the ARM over the slowest PPC core, 2^21
	// ticks = 33.7 ms [V]. Without it a core that the host did not run fell up
	// to 355 ms behind on a busy host (four emulators); 4.2 ms made the
	// emulator less than half as fast there, one emulator alone needs neither.
	static const uint64_t WINDOW_FREE = 0x200000;

	// A core reports its time every STEP ticks (32 EmulatedClock ticks)
	static const uint64_t STEP = 1024;

	// setLimit without a limit
	static const uint64_t NO_LIMIT = UINT64_MAX;

	// Rounds of std::this_thread::yield before a waiting core sleeps [V]
	static const int SPIN_ROUNDS = 4000;

	TimeSync();

	void reset();

	// --timing free: the PPC cores never wait, their time follows the ARM
	// (PPCProcessor::followARM). Only the ARM waits, for setLimit and for a
	// PPC core that is more than WINDOW_FREE behind.
	void setCoupled(bool coupled) { this->coupled = coupled; }
	bool isCoupled() { return coupled; }

	// The core starts running (enabled): it starts at the time of the
	// slowest running core, which is returned
	uint64_t join(int core);
	// The core stops (disabled) and no longer holds the others back
	void leave(int core);

	// Reports the time of the core and waits while it is more than WINDOW
	// ahead of the slowest other running core. Returns early when the core
	// is paused or disabled.
	void advance(Processor *cpu, int core, uint64_t time);

	// A device that works on its own host thread (the GPU command processor)
	// holds the cores at this time until its work is done (--timing free: the
	// ARM, whose time the PPC cores follow)
	void setLimit(uint64_t limit);

	// Wakes the waiting cores so that they see that they were paused
	void wake();

	uint64_t time(int core);

	#if STATS
	// Number of waits and host time spent waiting per core (status line)
	std::atomic<uint64_t> waits[CORES];
	std::atomic<uint64_t> waitedMicros[CORES];
	#endif

private:
	bool mayRun(Processor *cpu, int core, uint64_t time);

	std::atomic<uint64_t> times[CORES];
	std::atomic<bool> active[CORES];
	std::atomic<uint64_t> limit;
	std::atomic<int> waiters;
	bool coupled;

	std::mutex mutex;
	std::condition_variable changed;
};
