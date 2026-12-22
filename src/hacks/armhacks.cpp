
#include "hacks/armhacks.h"
#include "cpu/arm/armprocessor.h"
#include "emulator.h"

#include "common/fileutils.h"
#include "common/logger.h"

#include <algorithm>


// MCP_LoadFile in IOS-MCP (IOSU 5.5.x, [R] MochaPayload), see replaceLoadFile
static const uint32_t MCP_LOAD_FILE = 0x0501CAA8;

// Readers of the default title id in IOS-MCP (IOSU 5.5.x, [RE] watchpoint on
// MCP_DEFAULT_TITLE_ID), see overrideColdbootTitle
static const uint32_t MCP_READ_DEFAULT_TITLE_1 = 0x0501E41C;
static const uint32_t MCP_READ_DEFAULT_TITLE_2 = 0x0502D3A0;

// default_title_id of /sys/config/system.xml in the data of IOS-MCP (64 bit)
static const uint32_t MCP_DEFAULT_TITLE_ID = 0x050B817C;


// IOS_ResourceReply syscall stub (0x49) of IOS-NSEC, ARM code, and the
// instruction there (udf for syscall 0x49), see ignoreClientPkiError
static const uint32_t NSEC_RESOURCE_REPLY = 0xE108EC4C;
static const uint32_t NSEC_RESOURCE_REPLY_INSTR = 0xE7F049F0;

// Error of the /dev/nsec/nssl ioctl 3 (SetClientPKI) when the client
// certificate cannot be set up ([RE] debugger, IOSU 5.5.x)
static const uint32_t NSSL_SET_CLIENT_PKI = 3;
static const uint32_t NSSL_CLIENT_PKI_ERROR = 0xFFD7FFD9;


ARMHacks::ARMHacks(Emulator *emulator, ARMProcessor *cpu) :
	emulator(emulator),
	cpu(cpu)
{
	replaceRpx = !emulator->options.replaceRpxFile.empty();
	coldboot = !emulator->options.coldbootTitle.empty();
	nsslClientPki = emulator->options.nsslIgnoreClientPki;
	active = replaceRpx || coldboot || nsslClientPki;
}

bool ARMHacks::writeVirtual(uint32_t vaddr, const void *data, size_t size) {
	const uint8_t *bytes = (const uint8_t *)data;
	for (size_t done = 0; done < size;) {
		uint32_t addr = vaddr + done;
		size_t chunk = std::min<size_t>(size - done, 0x1000 - (addr & 0xFFF));
		if (!cpu->mmu.translate(&addr, MemoryAccess::DataWrite, true)) {
			Logger::warning("writeVirtual: 0x%08X not mapped", vaddr + done);
			return false;
		}
		emulator->physmem.write(addr, bytes + done, chunk);
		done += chunk;
	}
	return true;
}

template <class T>
bool ARMHacks::writeVirtual(uint32_t vaddr, T value) {
	uint32_t addr = vaddr;
	if ((vaddr & 0xFFF) + sizeof(T) > 0x1000) {
		// Crosses a page: byte by byte, big endian
		uint8_t bytes[sizeof(T)];
		for (size_t i = 0; i < sizeof(T); i++) {
			bytes[i] = (uint8_t)((uint64_t)value >> (8 * (sizeof(T) - 1 - i)));
		}
		return writeVirtual(vaddr, bytes, sizeof(T));
	}
	if (!cpu->mmu.translate(&addr, MemoryAccess::DataWrite, true)) {
		Logger::warning("writeVirtual: 0x%08X not mapped", vaddr);
		return false;
	}
	emulator->physmem.write<T>(addr, value);
	return true;
}

template bool ARMHacks::writeVirtual<uint8_t>(uint32_t, uint8_t);
template bool ARMHacks::writeVirtual<uint16_t>(uint32_t, uint16_t);
template bool ARMHacks::writeVirtual<uint32_t>(uint32_t, uint32_t);
template bool ARMHacks::writeVirtual<uint64_t>(uint32_t, uint64_t);

bool ARMHacks::isHookPage(uint32_t page) const {
	return page == (NSEC_RESOURCE_REPLY & ~0xFFF);
}

void ARMHacks::check() {
	ARMCore &core = cpu->core;
	uint32_t pc = core.regs[ARMCore::PC];
	if (!core.isThumb()) {
		if (pc == NSEC_RESOURCE_REPLY && nsslClientPki) {
			ignoreClientPkiError();
		}
		return;
	}

	if (pc == MCP_LOAD_FILE && replaceRpx) {
		replaceLoadFile();
	}
	else if ((pc == MCP_READ_DEFAULT_TITLE_1 || pc == MCP_READ_DEFAULT_TITLE_2) && coldboot) {
		overrideColdbootTitle();
	}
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
void ARMHacks::replaceLoadFile() {
	ARMCore &core = cpu->core;
	ARMMMU &mmu = cpu->mmu;
	PhysicalMemory *physmem = &emulator->physmem;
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
// --nssl-ignore-client-pki: a console set up without dumps has no working
// NSSL client certificate (wrong SSL key in the OTP), so the /dev/nsec/nssl
// ioctl 3 (SetClientPKI) fails with 0xFFD7FFD9, NIM's EC library does not
// initialize and the Wii U Menu hangs before its first title switch.
// This turns exactly that reply into
// success; the context then has no client certificate. [RE] (debugger,
// IOSU 5.5.x): IOS-NSEC replies through its IOS_ResourceReply stub at
// 0xE108EC4C (ARM) with the request message in R0 and the result in R1. The
// message has the command at 0x00 (6 = ioctl), the ioctl number at 0x24 and
// the input length at 0x2C (8: context handle, certificate id).
void ARMHacks::ignoreClientPkiError() {
	ARMCore &core = cpu->core;
	PhysicalMemory *physmem = &emulator->physmem;

	if (core.regs[ARMCore::R1] != NSSL_CLIENT_PKI_ERROR) return;

	uint32_t code = NSEC_RESOURCE_REPLY;
	if (!cpu->mmu.translate(&code, MemoryAccess::DataRead, true)) return;
	if (physmem->read<uint32_t>(code) != NSEC_RESOURCE_REPLY_INSTR) return;

	uint32_t msg = core.regs[ARMCore::R0];
	if (!cpu->mmu.translate(&msg, MemoryAccess::DataRead, true)) return;
	uint32_t command = physmem->read<uint32_t>(msg);
	uint32_t request = physmem->read<uint32_t>(msg + 0x24);
	uint32_t length = physmem->read<uint32_t>(msg + 0x2C);
	if (command != 6 || request != NSSL_SET_CLIENT_PKI || length != 8) return;

	core.regs[ARMCore::R1] = 0;
	Logger::info("--nssl-ignore-client-pki: NSSL SetClientPKI error 0x%08X replaced by success", NSSL_CLIENT_PKI_ERROR);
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
void ARMHacks::overrideColdbootTitle() {
	const Options &options = emulator->options;
	PhysicalMemory *physmem = &emulator->physmem;

	uint32_t addr = MCP_DEFAULT_TITLE_ID;
	if (!cpu->mmu.translate(&addr, MemoryAccess::DataWrite, true)) {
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
