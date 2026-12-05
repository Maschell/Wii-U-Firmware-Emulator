
#pragma once

#include "config.h"

#include "common/platform.h"

#include <vector>
#include <thread>
#include <cstdint>


class Emulator;
class PhysicalMemory;
class Hardware;


class Processor {
public:
	Processor(Emulator *emulator, int index, bool threaded);
	
	void start();
	void pause();
	
	void enable();
	void disable();
	
	bool isPaused();
	bool isEnabled();
	
	void setEnabled(bool enabled);
	
	// Stops this processor and breaks into the debugger with it selected
	// (like a breakpoint). Called from the processor's own thread.
	void requestBreak();
	int getIndex();
	
	// The processor whose thread is running the current code (null on
	// other threads, e.g. the main thread).
	static thread_local Processor *current;
	
	virtual void reset() = 0;
	// Executes one instruction. System V ABI (JIT_ABI) like the generated
	// code it calls: with the Microsoft ABI GCC would save and restore
	// XMM6-15 around every call into the JIT, i.e. on every instruction.
	// The switch now happens once, when the thread enters mainLoop.
	virtual JIT_ABI void step() = 0;
	// Called by the thread of the processor: executes one instruction or
	// more (PPCProcessor: a block, see PPCCodeGenerator)
	virtual JIT_ABI void stepBlock() { step(); }

	#if BREAKPOINTS
	bool isBreakpoint(uint32_t addr);
	void addBreakpoint(uint32_t addr);
	void removeBreakpoint(uint32_t addr);
	
	std::vector<uint32_t> breakpoints;
	#endif
	
	#if WATCHPOINTS
	bool isWatchpoint(bool write, bool virt, uint32_t addr, int size);
	void addWatchpoint(bool write, bool virt, uint32_t addr);
	void removeWatchpoint(bool write, bool virt, uint32_t addr);
	
	std::vector<uint32_t> watchpoints[2][2];
	#endif

protected:
	Emulator *emulator;
	PhysicalMemory *physmem;
	Hardware *hardware;
	int index;
	
	// Called for every instruction / memory access: the list is only
	// searched if the debugger has set a breakpoint or watchpoint
	#if BREAKPOINTS
	void checkBreakpoints(uint32_t addr) {
		if (!breakpoints.empty()) {
			checkBreakpointList(addr);
		}
	}
	#endif
	
	#if WATCHPOINTS
	void checkWatchpoints(bool write, bool virt, uint32_t addr, int size) {
		if (!watchpoints[write][virt].empty()) {
			checkWatchpointList(write, virt, addr, size);
		}
	}
	#endif

private:
	#if BREAKPOINTS
	void checkBreakpointList(uint32_t addr);
	#endif
	
	#if WATCHPOINTS
	void checkWatchpointList(bool write, bool virt, uint32_t addr, int size);
	#endif
	
	static void threadFunc(Processor *cpu);
	
	JIT_ABI void mainLoop();
	
	std::thread thread;
	bool threaded;
	bool enabled;
	bool paused;
};
