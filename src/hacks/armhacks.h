
#pragma once

#include "common/buffer.h"

#include <cstdint>


class Emulator;
class ARMProcessor;

// [HACK] HLE debug aids on the ARM (IOSU), kept apart from the emulation.
// They change guest code or data at fixed addresses of IOSU 5.5.x and are
// against the low level emulation of everything else; each one is off
// unless its option is given. The only hook point is ARMProcessor::step, which
// calls check after each instruction while any of them is enabled.
class ARMHacks {
public:
	ARMHacks(Emulator *emulator, ARMProcessor *cpu);

	// True if a command line option enabled a hack
	bool isActive() const { return active; }

	// Called after each instruction (and after checkDebugPoints) while active
	void check();

private:
	void replaceLoadFile();
	void overrideColdbootTitle();
	void ignoreClientPkiError();

	// Helpers: write into the virtual memory of the current ARM process.
	// The typed version writes big endian (like the guest), the buffer
	// version copies raw bytes page by page. False if a page is not mapped.
	template <class T> bool writeVirtual(uint32_t vaddr, T value);
	bool writeVirtual(uint32_t vaddr, const void *data, size_t size);

	Emulator *emulator;
	ARMProcessor *cpu;

	bool replaceRpx;
	bool coldboot;
	bool nsslClientPki;
	bool active;

	// --replace-rpx: the file, read again whenever the loader starts at pos 0
	Buffer replacementFile;
};
