#pragma once

#include <string>


// Command line options. They are parsed once in main() and passed to the
// emulator, which hands them to the components that need them.
class Options {
public:
	enum SDMode {
		SD_OVERLAY, SD_READONLY, SD_WRITE_THROUGH
	};

	Options();

	// Returns false if the command line is invalid
	bool parse(int argc, const char *argv[]);
	void printUsage(const char *program);

	// Run without waiting at the debugger prompt first
	bool autorun;

	// Print a status line every n seconds (0 = off)
	int statusInterval;

	// Debugger commands to run first, one per line
	std::string script;

	// Accept debugger commands over TCP on 127.0.0.1 (0 = off)
	int debugPort;

	// SD card in slot 0 (empty = no card) and how writes are handled:
	// overlay = copy-on-write into <image>.overlay, readonly = the card is
	// write protected, write-through = writes go into the image
	std::string sdImage;
	SDMode sdMode;

	// Dump the TV and DRC scanout surfaces into logs/scanout/ when they
	// change
	bool scanoutDump;
};
