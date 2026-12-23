
#include "cpu/timesync.h"
#include "cpu/processor.h"

#include <chrono>
#include <thread>


TimeSync::TimeSync() {
	coupled = true;
	reset();
}

void TimeSync::reset() {
	for (int i = 0; i < CORES; i++) {
		times[i] = 0;
		active[i] = false;
		#if STATS
		waits[i] = 0;
		waitedMicros[i] = 0;
		#endif
	}
	limit = NO_LIMIT;
	waiters = 0;
}

uint64_t TimeSync::join(int core) {
	std::lock_guard<std::mutex> guard(mutex);
	uint64_t start = 0;
	bool found = false;
	for (int i = 0; i < CORES; i++) {
		if (i != core && active[i] && (!found || times[i] < start)) {
			start = times[i];
			found = true;
		}
	}
	times[core] = start;
	active[core] = true;
	return start;
}

void TimeSync::leave(int core) {
	{
		std::lock_guard<std::mutex> guard(mutex);
		active[core] = false;
	}
	changed.notify_all();
}

void TimeSync::setLimit(uint64_t limit) {
	if (this->limit.exchange(limit) >= limit) return; // lower: nobody to wake
	std::lock_guard<std::mutex> guard(mutex);
	changed.notify_all();
}

void TimeSync::wake() {
	std::lock_guard<std::mutex> guard(mutex);
	changed.notify_all();
}

uint64_t TimeSync::time(int core) {
	return times[core];
}

bool TimeSync::mayRun(Processor *cpu, int core, uint64_t time) {
	if (cpu->isPaused() || !cpu->isEnabled()) return true;
	if (!coupled && core != 0) return true;
	if (time > limit) return false;
	uint64_t window = coupled ? WINDOW : WINDOW_FREE;
	for (int i = 0; i < CORES; i++) {
		if (i != core && active[i] && time > times[i] + window) {
			return false;
		}
	}
	return true;
}

void TimeSync::advance(Processor *cpu, int core, uint64_t time) {
	// Sequentially consistent with the waiters count of the waiting cores:
	// either this core sees a waiter and wakes it, or the waiter sees the
	// new time before it sleeps
	times[core] = time;
	if (waiters > 0) {
		std::lock_guard<std::mutex> guard(mutex);
		changed.notify_all();
	}

	if (mayRun(cpu, core, time)) return;

	#if STATS
	auto start = std::chrono::steady_clock::now();
	#endif

	// Most waits are short (the slowest core reports every STEP ticks), so
	// the core spins first and sleeps only when the wait gets long: waking
	// a sleeping thread costs the reporting core a system call (on the ARM
	// thread that made the clock about 2x slower)
	bool ready = false;
	for (int i = 0; i < SPIN_ROUNDS && !ready; i++) {
		std::this_thread::yield();
		ready = mayRun(cpu, core, time);
	}

	if (!ready) {
		std::unique_lock<std::mutex> lock(mutex);
		waiters++;
		changed.wait(lock, [&] { return mayRun(cpu, core, time); });
		waiters--;
	}

	#if STATS
	auto micros = std::chrono::duration_cast<std::chrono::microseconds>(
		std::chrono::steady_clock::now() - start
	);
	waits[core]++;
	waitedMicros[core] += micros.count();
	#endif
}
