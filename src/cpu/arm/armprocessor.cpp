
#include "emulator.h"
#include "armprocessor.h"
#include "arminstruction.h"
#include "armthumbinstr.h"
#include "strings.h"

#include "common/exceptions.h"
#include "common/fileutils.h"
#include "common/logger.h"
#include "common/sys.h"

#include <algorithm>
#include <cstring>


// MCP_LoadFile in IOS-MCP (IOSU 5.5.x, [R] MochaPayload), see replaceLoadFile
static const uint32_t MCP_LOAD_FILE = 0x0501CAA8;

// Readers of the default title id in IOS-MCP (IOSU 5.5.x, [RE] watchpoint on
// MCP_DEFAULT_TITLE_ID), see overrideColdbootTitle
static const uint32_t MCP_READ_DEFAULT_TITLE_1 = 0x0501E41C;
static const uint32_t MCP_READ_DEFAULT_TITLE_2 = 0x0502D3A0;

// default_title_id of /sys/config/system.xml in the data of IOS-MCP (64 bit)
static const uint32_t MCP_DEFAULT_TITLE_ID = 0x050B817C;


ARMProcessor::ARMProcessor(Emulator *emulator) :
	Processor(emulator, 0, true),
	mmu(&emulator->physmem, &core),
	jit(&emulator->physmem, this, true),
	thumb(&emulator->physmem, this, true)
{
	printer.init("ARM");
	
	console.init(emulator->options.logFile("iosu.txt"));
	syslog.init(emulator->options.logFile("syslog.txt"));
	
	#if HISTORY
	memset(historyPC, 0, sizeof(historyPC));
	memset(historyCPSR, 0, sizeof(historyCPSR));
	historyPos = 0;
	#endif
	
	#if BREAKPOINTS
	trapEnabled = false;
	trapStart = trapEnd = 0;
	#endif
}

void ARMProcessor::reset() {
	core.reset();
	mmu.reset();
	jit.reset();
	thumb.reset();
	
	timer = 100;
	
	#if STATS
	armInstrs = 0;
	#endif
}

void ARMProcessor::step() {
	uint32_t pc = core.regs[ARMCore::PC];
	
	#if BREAKPOINTS
	if (trapEnabled && trapStart <= pc && pc < trapEnd) {
		Sys::out->write("ARM trap: pc=0x%08X in [0x%08X, 0x%08X)\n", pc, trapStart, trapEnd);
		trapEnabled = false; // once; set it again with "armtrap"
		requestBreak();
		return;
	}
	#endif
	
	#if HISTORY
	historyPC[historyPos] = pc | (core.isThumb() ? 1 : 0);
	historyCPSR[historyPos] = core.cpsr;
	historyPos = (historyPos + 1) % HISTORY_SIZE;
	#endif
	
	bool supervisor = core.getMode() != ARMCore::User;
	if (mmu.translate(&pc, MemoryAccess::Instruction, supervisor)) {
		if (core.isThumb()) {
			core.regs[ARMCore::PC] += 2;
			thumb.execute(pc);
		}
		else {
			#if STATS
			armInstrs++;
			#endif
			
			core.regs[ARMCore::PC] += 4;
			jit.execute(pc);
		}
	}
	else {
		core.triggerException(ARMCore::PrefetchAbort);
	}
	
	updateTimer();
	checkDebugPoints();
	
	#if BREAKPOINTS
	checkBreakpoints(core.regs[ARMCore::PC]);
	#endif
}

// [HACK] Debug aid (HLE), only active with
// --replace-rpx <name>=<file>: the IOS-MCP file loader serves the RPX <name>
// of the foreground application from a host file, so a test program can run
// in place of, for example, Health & Safety (safe.rpx) without installing it.
// Same place as the RPX redirection of MochaPayload ([R] Mocha ios_mcp
// mcp_loadfile.c): MCP_LoadFile at 0x0501CAA8 (Thumb, IOSU 5.5.x) handles
// the load file ioctl. Its argument is the IPC message; the request (ioctl
// buffer_in) has the read position at 0x10, the Cafe OS process id at 0x18
// and the file name at 0x28. The data goes into buffer_io, at most
// length_io bytes, and the function returns the number of bytes read.
void ARMProcessor::replaceLoadFile() {
	const std::string &name = emulator->options.replaceRpxName;

	uint32_t msg = core.regs[ARMCore::R0];
	if (!mmu.translate(&msg, MemoryAccess::DataRead, true)) return;
	uint32_t request = physmem->read<uint32_t>(msg + 0x28);
	uint32_t output = physmem->read<uint32_t>(msg + 0x30);
	uint32_t length = physmem->read<uint32_t>(msg + 0x34);
	if (!mmu.translate(&request, MemoryAccess::DataRead, true)) return;

	uint32_t pos = physmem->read<uint32_t>(request + 0x10);
	uint32_t pid = physmem->read<uint32_t>(request + 0x18);
	std::string file = physmem->read<std::string>(request + 0x28);
	if (pid != 7 || file != name) return; // 7 = foreground application

	if (pos == 0 || replacementFile.size() == 0) {
		replacementFile = FileUtils::load(emulator->options.replaceRpxFile);
	}

	uint32_t size = 0;
	if (pos < replacementFile.size()) {
		size = std::min<uint32_t>(length, replacementFile.size() - pos);
	}
	for (uint32_t done = 0; done < size;) {
		// The output buffer is virtual memory of IOS-MCP: copy page by page
		uint32_t addr = output + done;
		uint32_t chunk = std::min<uint32_t>(size - done, 0x1000 - (addr & 0xFFF));
		if (!mmu.translate(&addr, MemoryAccess::DataWrite, true)) {
			Logger::warning("--replace-rpx: output buffer 0x%08X not mapped", output + done);
			return;
		}
		physmem->write(addr, replacementFile.get() + pos + done, chunk);
		done += chunk;
	}

	Logger::info(
		"--replace-rpx: %s at 0x%X: 0x%X bytes from %s", file.c_str(), pos, size,
		emulator->options.replaceRpxFile.c_str()
	);

	// Return from MCP_LoadFile with the number of bytes read
	uint32_t lr = core.regs[ARMCore::LR];
	core.regs[ARMCore::R0] = size;
	core.setThumb(lr & 1);
	core.regs[ARMCore::PC] = lr & ~1;
}

// [HACK] Debug aid (HLE), only active with
// --coldboot <title>: the title that IOS-MCP boots is changed without editing
// /sys/config/system.xml, to switch quickly between the Wii U Menu and Health
// & Safety (Aroma). Same patch as [R] PayloadFromRPX instant_patches.c, which
// writes the title id to 0x050B817C of IOS-MCP. [RE] (watchpoint, IOSU 5.5.x):
// IOS-MCP parses system.xml byte by byte into its data (0x0503C8B8, default_os_id
// at 0x050B8174, default_title_id at 0x050B817C, big endian 64 bit) and reads
// the title id afterwards at 0x0501E41C (LR 0x050424E7) and at 0x0502D3A0
// (LR 0x0502B8A3). Before each of these reads the value is overwritten.
// "menu" and "hs" keep the region of the title in system.xml (Wii U Menu
// 00050010-1004x000, Health & Safety 00050010-1004Ex00, x = region).
void ARMProcessor::overrideColdbootTitle() {
	const Options &options = emulator->options;

	uint32_t addr = MCP_DEFAULT_TITLE_ID;
	if (!mmu.translate(&addr, MemoryAccess::DataWrite, true)) {
		Logger::warning("--coldboot: default title id 0x%08X not mapped", MCP_DEFAULT_TITLE_ID);
		return;
	}
	uint32_t high = physmem->read<uint32_t>(addr);
	uint32_t low = physmem->read<uint32_t>(addr + 4);

	uint64_t title = options.coldbootTitleId;
	if (options.coldbootTitle == "menu" || options.coldbootTitle == "hs") {
		uint32_t base = low & ~0xF00;
		if (high != 0x00050010 || (base != 0x10040000 && base != 0x1004E000)) {
			Logger::warning(
				"--coldboot %s: the title in system.xml (%08X-%08X) is neither the Wii U Menu nor Health & Safety, its region is unknown",
				options.coldbootTitle.c_str(), high, low
			);
			return;
		}
		uint32_t region = low & 0xF00;
		uint32_t id = options.coldbootTitle == "menu" ? 0x10040000 : 0x1004E000;
		title = 0x0005001000000000ULL | id | region;
	}

	uint32_t newHigh = title >> 32;
	uint32_t newLow = (uint32_t)title;
	if (high == newHigh && low == newLow) return;

	physmem->write<uint32_t>(addr, newHigh);
	physmem->write<uint32_t>(addr + 4, newLow);
	Logger::info(
		"--coldboot: default title %08X-%08X replaced by %08X-%08X", high, low, newHigh, newLow
	);
}

void ARMProcessor::checkDebugPoints() {
	if (core.regs[ARMCore::PC] == 0xD400AEC) {
		std::string message = physmem->read<std::string>(core.regs[ARMCore::R0]);
		
		int args = 0;
		for (char c : message) {
			if (c == '%') {
				args++;
			}
		}
		
		std::string text;
		if (args == 0) text = message;
		else if (args == 1) text = StringUtils::format(message, core.regs[ARMCore::R1]);
		else {
			Logger::warning("Boot1 debug message has unsupported number of arguments");
			return;
		}
		
		printer.write(text);
		console.write(text);
	}
	else if (core.regs[ARMCore::PC] == 0x812DD20) {
		uint16_t instr;
		read(core.regs[ARMCore::LR] - 2, &instr);
		
		if (instr == 0xDFAB) {
			int op = core.regs[ARMCore::R0];
			
			if (op == 4) { //SYS_WRITE0
				uint32_t addr = core.regs[ARMCore::R1];
				mmu.translate(&addr, MemoryAccess::DataRead, true);
				
				std::string message = physmem->read<std::string>(addr);
				printer.write(message);
				console.write(message);
			}
			
			else {
				Logger::warning("Unknown semihosting operation: %i", op);
			}
		}
	}
	else if (core.regs[ARMCore::PC] == MCP_LOAD_FILE && core.isThumb() && !emulator->options.replaceRpxFile.empty()) {
		replaceLoadFile();
	}
	else if (
		(core.regs[ARMCore::PC] == MCP_READ_DEFAULT_TITLE_1 || core.regs[ARMCore::PC] == MCP_READ_DEFAULT_TITLE_2) &&
		core.isThumb() && !emulator->options.coldbootTitle.empty()
	) {
		overrideColdbootTitle();
	}
	#if SYSLOG
	else if (core.regs[ARMCore::PC] == 0x5055294) {
		uint32_t addr = core.regs[ARMCore::R1];
		mmu.translate(&addr, MemoryAccess::DataRead, true);
		
		std::string message = physmem->read<std::string>(addr);
		syslog.write(message);
	}
	#endif
}

void ARMProcessor::updateTimer() {
	if (--timer == 0) {
		hardware->update();
		checkInterrupts();
		timer = 100;
	}
}

void ARMProcessor::checkInterrupts() {
	if (hardware->check_interrupts_arm()) {
		core.triggerException(ARMCore::InterruptRequest);
	}
}

bool ARMProcessor::coprocessorRead(int coproc, int opc, uint32_t *value, int rn, int rm, int type) {
	if (coproc == 15) { // System control coprocessor
		if (rn == 1) { // Control register
			if (type == 0) { // Control register
				*value = core.control;
				return true;
			}
		}
		else if (rn == 5) { // Fault status
			if (type == 0) {
				*value = core.dfsr;
				return true;
			}
			else if (type == 1) {
				*value = core.ifsr;
				return true;
			}
		}
		else if (rn == 6) { // Fault address register
			*value = core.far;
			return true;
		}
		else if (rn == 7) { // Cache management functions
			if (rm == 10 && type == 3) { // Test and clean
				*value = ARMCore::Z;
				return true;
			}
			else if (rm == 14 && type == 3) { // Test, clean and invalidate
				*value = ARMCore::Z;
				return true;
			}
		}
	}
	Logger::warning("Unknown coprocessor read: %i %i %i %i %i", coproc, opc, rn, rm, type);
	return false;
}

bool ARMProcessor::coprocessorWrite(int coproc, int opc, uint32_t value, int rn, int rm, int type) {
	if (coproc == 15) { // System control coprocessor
		if (rn == 1) { // Control register
			if (type == 0) { // Control register
				core.control = value;
				return true;
			}
		}
		else if (rn == 2) { // Translation table base
			if (type == 0) {
				core.ttbr = value;
				return true;
			}
		}
		else if (rn == 3) { // Domain access control
			core.domain = value;
			return true;
		}
		else if (rn == 5) { // Fault status
			if (type == 0) {
				core.dfsr = value;
				return true;
			}
			else if (type == 1) {
				core.ifsr = value;
				return true;
			}
		}
		else if (rn == 6) { // Fault address register
			if (type == 0) {
				core.far = value;
				return true;
			}
		}
		else if (rn == 7) { // Cache management functions
			if (rm == 0 && type == 4) { // Wait for interrupt
				while (!hardware->check_interrupts_arm()) {
					hardware->update();
				}
				core.triggerException(ARMCore::InterruptRequest);
				return true;
			}
			else if (rm == 5 && type == 0) { // Invalidate entire instruction cache
				jit.invalidate();
				thumb.invalidate();
				return true;
			}
			else if (rm == 6 && type == 0) return true; // Invalidate entire data cache
			else if (rm == 6 && type == 1) return true; // Invalidate data cache line
			else if (rm == 10 && type == 1) return true; // Clean data cache line
			else if (rm == 10 && type == 4) return true; // Data synchronization barrier
		}
		else if (rn == 8) { // TLB functions
			if (rm == 7 && type == 0) {
				mmu.cache.invalidate(); // Invalidate entire instruction and data TLBs
				return true;
			}
		}
	}
	
	Logger::warning("Unknown coprocessor write: %i %i %i %i %i (0x%08X)", coproc, opc, rn, rm, type, value);
	return false;
}
