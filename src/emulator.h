
#pragma once

#include "cpu/ppc/ppcreservation.h"
#include "cpu/ppc/ppcsystemcontrol.h"
#include "cpu/ppc/ppcsnoop.h"
#include "cpu/ppc/ppcprocessor.h"
#include "cpu/arm/armprocessor.h"
#include "cpu/dsp.h"
#include "cpu/timesync.h"

#include "debugger/debugger.h"

#include "options.h"
#include "physicalmemory.h"
#include "hardware.h"


class Emulator {
public:
	Emulator(const Options &options);
	
	void run();
	void pause();
	void signal(int core);
	void reset();
	void quit();
	
	Options options;
	
	PhysicalMemory physmem;
	
	PPCReservation reservation;
	PPCSystemControl ppcControl;
	PPCSnoop ppcSnoop;
	TimeSync timeSync;
	PPCProcessor ppc[3];
	ARMProcessor arm;
	DSPInterpreter dsp;
	
	Hardware hardware;
	Debugger debugger;

private:	
	int core;
	
	bool running;
	
	void printStatus(double seconds);
};
