
#include "ppcprocessor.h"
#include "ppcinstruction.h"
#include "emulator.h"

#include "common/exceptions.h"
#include "common/logger.h"


std::atomic<uint32_t> PPCProcessor::scr;
std::atomic<uint32_t> PPCProcessor::iciRequests[3];

uint32_t PPCProcessor::readSCR() {
	return scr;
}

void PPCProcessor::writeSCR(uint32_t value) {
	uint32_t old = scr.exchange(value);
	uint32_t raised = value & ~old & 0x1C0000;
	for (int i = 0; i < 3; i++) {
		if (raised & (0x100000 >> i)) {
			iciRequests[i]++;
		}
	}
}

PPCProcessor::PPCProcessor(Emulator *emulator, PPCReservation *reservation, int index) :
	Processor(emulator, index + 1, true),
	mmu(&emulator->physmem, &core),
	jit(&emulator->physmem, this)
{
	this->reservation = reservation;
	
	wg = &emulator->hardware.pi.wg[index];
	
	printer.init("PPC");
	
	coslog.init("logs/coslog.txt");
}

void PPCProcessor::reset() {
	jit.reset();
	core.reset();
	core.sprs[PPCCore::PIR] = index - 1;
	core.sprs[PPCCore::PVR] = 0x70010201;
	
	#if STATS
	instrsExecuted = 0;
	#endif
	
	#if METRICS
	metrics.reset();
	#endif
	
	timer = 0;

	scr = 0;
	iciRequests[index - 1] = 0;
	iciHandled = 0;
}

bool PPCProcessor::loadReserved(uint32_t addr, uint32_t *value) {
	#if WATCHPOINTS
	checkWatchpoints(false, true, addr, 4);
	#endif

	bool supervisor = !(core.msr & 0x4000);
	if (!mmu.translate(&addr, MemoryAccess::DataRead, supervisor)) {
		core.sprs[PPCCore::DAR] = addr;
		core.sprs[PPCCore::DSISR] = 0x40000000;
		core.triggerException(PPCCore::DSI);
		return false;
	}

	#if WATCHPOINTS
	checkWatchpoints(false, false, addr, 4);
	#endif

	// Reserve before the load, so a store by another core after the load
	// cancels the reservation.
	reservation->reserve(index - 1, addr);
	*value = physmem->read<uint32_t>(addr);
	return true;
}

bool PPCProcessor::storeConditional(uint32_t addr, uint32_t value, bool *success) {
	#if WATCHPOINTS
	checkWatchpoints(true, true, addr, 4);
	#endif

	bool supervisor = !(core.msr & 0x4000);
	if (!mmu.translate(&addr, MemoryAccess::DataWrite, supervisor)) {
		core.sprs[PPCCore::DAR] = addr;
		core.sprs[PPCCore::DSISR] = 0x42000000;
		core.triggerException(PPCCore::DSI);
		return false;
	}

	#if WATCHPOINTS
	checkWatchpoints(true, false, addr, 4);
	#endif

	*success = reservation->storeConditional(index - 1, addr, [&] {
		physmem->writeFromCPU<uint32_t>(addr, value);
	});
	return true;
}

void PPCProcessor::copy(uint32_t dst, uint32_t src, uint32_t length) {
	#if WATCHPOINTS
	checkWatchpoints(false, true, src, length);
	checkWatchpoints(true, true, dst, length);
	#endif
		
	bool supervisor = !(core.msr & 0x4000);
	
	if (!mmu.translate(&dst, MemoryAccess::DataWrite, supervisor)) {
		runtime_error("LC DMA address translation failed");
	}
	
	if (!mmu.translate(&src, MemoryAccess::DataRead, supervisor)) {
		runtime_error("LC DMA address translation failed");
	}
	
	#if WATCHPOINTS
	checkWatchpoints(false, false, src, length);
	checkWatchpoints(true, false, dst, length);
	#endif

	Buffer data = physmem->read(src, length);
	physmem->write(dst, data);
}

void PPCProcessor::step() {
	uint32_t addr = core.pc;
	
	bool supervisor = !(core.msr & 0x4000);
	if (mmu.translate(&addr, MemoryAccess::Instruction, supervisor)) {
		#if STATS
		instrsExecuted++;
		#endif
		
		core.pc += 4;
		jit.execute(addr);
	}
	else {
		core.triggerException(PPCCore::ISI);
	}
	
	updateTimer();
	checkDebugPoints();
	
	#if BREAKPOINTS
	checkBreakpoints(core.pc);
	#endif
}

void PPCProcessor::checkDebugPoints() {
	if (core.pc == 0xFFF1AB34) {
		uint32_t addr = core.regs[6];
		uint32_t length = core.regs[7];
		mmu.translate(&addr, MemoryAccess::DataRead, true);
		
		Buffer data = physmem->read(addr, length);
		std::string string = data.tostring();
		if (length > 0 && string[length - 1] != '\n') {
			string += '\n';
		}
		
		printer.write(string);
		coslog.write(string);
	}
}

void PPCProcessor::updateTimer() {
	core.sprs[PPCCore::TBL]++;
	if (core.sprs[PPCCore::TBL] == 0) {
		core.sprs[PPCCore::TBU]++;
	}
	
	core.sprs[PPCCore::DEC]--;
	if (core.sprs[PPCCore::DEC] == -1) {
		core.triggerException(PPCCore::Decrementer);
	}
	
	timer++;
	if (timer == 100) {
		checkInterrupts();
		timer = 0;
	}
}

void PPCProcessor::checkInterrupts() {
	if (hardware->check_interrupts_ppc(index - 1)) {
		core.triggerException(PPCCore::ExternalInterrupt);
	}

	uint32_t requests = iciRequests[index - 1];
	if (requests != iciHandled) {
		iciHandled = requests;
		core.triggerException(PPCCore::ICI);
	}
}
