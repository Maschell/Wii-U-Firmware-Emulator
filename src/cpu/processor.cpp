
#include "common/platform.h"
#include "emulator.h"
#include "processor.h"
#include "cpu/timesync.h"
#include "config.h"

#include <algorithm>


Processor::Processor(Emulator *emulator, int index, bool threaded) {
	this->emulator = emulator;
	this->physmem = &emulator->physmem;
	this->hardware = &emulator->hardware;
	this->threaded = threaded;
	this->index = index;
	timeSync = &emulator->timeSync;
	syncTime = 0;
	nextSync = 0;
	enabled = false;
	paused = true;
}

void Processor::start() {
	paused = false;
	if (threaded && enabled) {
		thread = std::thread(threadFunc, this);
	}
}

void Processor::pause() {
	paused = true;
	if (threaded) {
		timeSync->wake();
	}
	if (threaded && thread.joinable()) {
		thread.join();
	}
}

void Processor::enable() {
	if (threaded && !enabled) {
		syncTime = timeSync->join(index);
		nextSync = syncTime + TimeSync::STEP;
	}
	enabled = true;
	if (threaded && !paused) {
		thread = std::thread(threadFunc, this);
	}
}

void Processor::disable() {
	enabled = false;
	if (threaded) {
		timeSync->leave(index);
	}
	if (threaded && thread.joinable()) {
		thread.join();
	}
	reset();
}

bool Processor::isPaused() {
	return paused;
}

bool Processor::isEnabled() {
	return enabled;
}

void Processor::setEnabled(bool enabled) {
	if (enabled) enable();
	else disable();
}

thread_local Processor *Processor::current = nullptr;

void Processor::requestBreak() {
	emulator->signal(index);
	paused = true;
}

int Processor::getIndex() {
	return index;
}

void Processor::reportTime() {
	nextSync = syncTime + TimeSync::STEP;
	if (threaded) {
		timeSync->advance(this, index, syncTime);
	}
}

void Processor::threadFunc(Processor *cpu) {
	current = cpu;
	platform_separate_cores(TimeSync::CORES);
	cpu->mainLoop();
}

void Processor::mainLoop() {
	while (!paused && enabled) {
		stepBlock();
	}
}

#if BREAKPOINTS
void Processor::checkBreakpointList(uint32_t pc) {
	if (isBreakpoint(pc)) {
		Sys::out->write("Breakpoint hit at 0x%X\n", pc);
		
		emulator->signal(index);
		paused = true;
	}
}

bool Processor::isBreakpoint(uint32_t addr) {
	for (uint32_t bp : breakpoints) {
		if (bp == addr) {
			return true;
		}
	}
	return false;
}

void Processor::addBreakpoint(uint32_t addr) {
	breakpoints.push_back(addr);
}

void Processor::removeBreakpoint(uint32_t addr) {
	breakpoints.erase(std::remove(breakpoints.begin(), breakpoints.end(), addr), breakpoints.end());
}
#endif

#if WATCHPOINTS
void Processor::checkWatchpointList(bool write, bool virt, uint32_t addr, int length) {
	if (isWatchpoint(write, virt, addr, length)) {
		Sys::out->write(
			"Watchpoint (%s) hit at %s address 0x%X\n",
			write ? "write" : "read",
			virt ? "virtual" : "physical",
			addr
		);
		
		emulator->signal(index);
		paused = true;
	}
}

bool Processor::isWatchpoint(bool write, bool virt, uint32_t addr, int length) {
	for (uint32_t wp : watchpoints[write][virt]) {
		if (addr <= wp && wp < addr + length) {
			return true;
		}
	}
	return false;
}

void Processor::addWatchpoint(bool write, bool virt, uint32_t addr) {
	watchpoints[write][virt].push_back(addr);
}

void Processor::removeWatchpoint(bool write, bool virt, uint32_t addr) {
	watchpoints[write][virt].erase(
		std::remove(watchpoints[write][virt].begin(), watchpoints[write][virt].end(), addr),
		watchpoints[write][virt].end()
	);
}
#endif
