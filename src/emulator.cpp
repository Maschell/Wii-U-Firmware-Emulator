
#include "emulator.h"

#include "common/fileutils.h"
#include "common/sys.h"
#include "common/stringutils.h"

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


Emulator::Emulator(const Options &options) :
	options(options),
	physmem(&hardware),
	hardware(this),
	debugger(this),
	arm(this),
	ppc {
		{this, &reservation, &ppcControl, &ppcSnoop, 0},
		{this, &reservation, &ppcControl, &ppcSnoop, 1},
		{this, &reservation, &ppcControl, &ppcSnoop, 2}
	},
	dsp(this)
{
	timeSync.setCoupled(options.timeCoupling);
	reset();
}

void Emulator::reset() {
	Buffer buffer = FileUtils::load("files/boot0.bin");
	physmem.write(0xFFFF0000, buffer);

	// The ARM joins the emulated time again at 0 (with the EmulatedClock)
	arm.disable();
	timeSync.reset();
	arm.reset();
	arm.core.regs[ARMCore::PC] = 0xFFFF0000;
	arm.enable();
	
	reservation.reset();
	ppcControl.reset();
	ppcSnoop.reset();
	for (int i = 0; i < 3; i++) {
		ppc[i].disable();
		ppc[i].reset();
	}
	
	hardware.reset();
}

void Emulator::run() {
	running = true;
	
	::signal(SIGINT, signal_handler);
	
	if (!options.autorun) {
		debugger.show(0);
	}
	
	auto startTime = std::chrono::steady_clock::now();
	auto nextStatus = startTime + std::chrono::seconds(options.statusInterval);
	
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
			debugger.update();
			
			if (options.statusInterval > 0) {
				auto now = std::chrono::steady_clock::now();
				if (now >= nextStatus) {
					std::chrono::duration<double> elapsed = now - startTime;
					printStatus(elapsed.count());
					nextStatus = now + std::chrono::seconds(options.statusInterval);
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

void Emulator::printStatus(double seconds) {
	// The processors keep running while this is printed, so the values are
	// only a snapshot for progress logging.
	std::string line = StringUtils::format(
		"[status %5is] arm %s pc=%08X", (int)seconds,
		std::string(arm.isEnabled() ? "on " : "off"), arm.core.regs[ARMCore::PC]
	);
	#if STATS
	line += StringUtils::format(" instrs=%i", arm.armInstrs);
	// Host time the core waited for the slower cores (TimeSync)
	line += StringUtils::format(" wait=%ims", (int)(timeSync.waitedMicros[0] / 1000));
	#endif
	for (int i = 0; i < 3; i++) {
		line += StringUtils::format(
			" | ppc%i %s pc=%08X", i,
			std::string(ppc[i].isEnabled() ? "on " : "off"), ppc[i].core.pc
		);
		#if STATS
		line += StringUtils::format(" instrs=%i", ppc[i].instrsExecuted);
		line += StringUtils::format(" wait=%ims", (int)(timeSync.waitedMicros[i + 1] / 1000));
		#endif
		if (options.idleSkip) {
			// Calls of KeProcYieldCore skipped by --idle-skip (PPCHacks)
			line += StringUtils::format(" skipped=%i", (int)ppc[i].hacks.skippedCalls);
		}
	}
	// Emulated time (EmulatedClock): compared with the wall clock it shows
	// how fast the emulation runs (1000 ms per second is real time)
	line += StringUtils::format(
		" | clock %ims", (int)(hardware.clock.now() * 1000 / EmulatedClock::FREQUENCY)
	);
	Sys::out->write("%s\n", line);

	// Redirected into a file stdout is fully buffered: without the flush the
	// status lines appear only with the next 4 KB of guest output and the
	// last ones are lost when the run is killed
	fflush(stdout);
}
