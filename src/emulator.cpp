
#include "emulator.h"

#include "common/fileutils.h"
#include "common/sys.h"

#include <thread>
#include <chrono>

#include <csignal>
#include <cstdio>
#include <string>


bool keyboard_interrupt;

void signal_handler(int signal) {
	if (signal == SIGINT) {
		keyboard_interrupt = true;
		// The Windows CRT resets the handler to SIG_DFL before calling it
		::signal(SIGINT, signal_handler);
	}
}


Emulator::Emulator() :
	physmem(&hardware),
	hardware(this),
	debugger(this),
	arm(this),
	ppc {
		{this, &reservation, 0},
		{this, &reservation, 1},
		{this, &reservation, 2}
	},
	dsp(this),
	autorun(false),
	statusInterval(0)
{
	reset();
}

void Emulator::reset() {
	Buffer buffer = FileUtils::load("files/boot0.bin");
	physmem.write(0xFFFF0000, buffer);

	arm.reset();
	arm.core.regs[ARMCore::PC] = 0xFFFF0000;
	arm.enable();
	
	reservation.reset();
	for (int i = 0; i < 3; i++) {
		ppc[i].disable();
		ppc[i].reset();
	}
	
	hardware.reset();
}

void Emulator::run() {
	running = true;
	
	::signal(SIGINT, signal_handler);
	
	if (!autorun) {
		debugger.show(0);
	}
	
	auto startTime = std::chrono::steady_clock::now();
	auto nextStatus = startTime + std::chrono::seconds(statusInterval);
	
	while (running) {
		keyboard_interrupt = false;
		core = -1;
		
		arm.start();
		for (int i = 0; i < 3; i++) {
			ppc[i].start();
		}
		dsp.start();
		
		while (core == -1 && !keyboard_interrupt) {
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
			
			if (statusInterval > 0) {
				auto now = std::chrono::steady_clock::now();
				if (now >= nextStatus) {
					std::chrono::duration<double> elapsed = now - startTime;
					printStatus(elapsed.count());
					nextStatus = now + std::chrono::seconds(statusInterval);
				}
			}
		}
		
		if (keyboard_interrupt) {
			Sys::out->write("\n");
			
			debugger.show(-1);
		}
		else {
			debugger.show(core);
		}
	}
}

void Emulator::pause() {
	arm.pause();
	for (int i = 0; i < 3; i++) {
		ppc[i].pause();
	}
	dsp.pause();
}

void Emulator::signal(int core) {
	this->core = core;
}

void Emulator::quit() {
	running = false;
}

void Emulator::setAutorun(bool autorun) {
	this->autorun = autorun;
}

void Emulator::setStatusInterval(int seconds) {
	statusInterval = seconds;
}

void Emulator::printStatus(double seconds) {
	// The processors keep running while this is printed, so the values are
	// only a snapshot for progress logging.
	char line[512];
	int pos = snprintf(line, sizeof(line), "[status %7.1fs] arm %s pc=%08X",
		seconds, arm.isEnabled() ? "on " : "off", arm.core.regs[ARMCore::PC]);
	#if STATS
	pos += snprintf(line + pos, sizeof(line) - pos, " instrs=%llu",
		(unsigned long long)arm.armInstrs);
	#endif
	for (int i = 0; i < 3; i++) {
		pos += snprintf(line + pos, sizeof(line) - pos, " | ppc%i %s pc=%08X",
			i, ppc[i].isEnabled() ? "on " : "off", ppc[i].core.pc);
		#if STATS
		pos += snprintf(line + pos, sizeof(line) - pos, " instrs=%llu",
			(unsigned long long)ppc[i].instrsExecuted);
		#endif
	}
	Sys::out->write("%s\n", std::string(line));
}
