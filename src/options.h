#pragma once

#include "common/imagefile.h"

#include <cstdint>
#include <string>


// Command line options. They are parsed once in main() and passed to the
// emulator, which hands them to the components that need them.
class Options {
public:
	Options();

	// Returns false if the command line is invalid
	bool parse(int argc, const char *argv[]);
	void printUsage(const char *program);

	// Checks which storage the console in consoleDir has (after parse;
	// throws if its NAND dumps are incomplete)
	void findConsoleStorage();

	// Path of one of the console's own files, in consoleDir
	std::string consoleFile(const std::string &name) const;

	// Path of a log file (or folder), in logDir
	std::string logFile(const std::string &name) const;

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
	ImageFile::Mode sdMode;

	// Folder with the files that belong to one console: otp.bin,
	// seeprom.bin, the NAND dumps slc.bin, slccmpt.bin and mlc.bin (if it
	// has dumps) and the overlays with everything the console wrote.
	// boot0.bin, espresso_key.bin and the DSP ROMs are the same on every
	// console and stay in files/.
	std::string consoleDir;

	// How writes to the console's own storage (slc.bin, slccmpt.bin,
	// mlc.bin, seeprom.bin) are handled: overlay = copy-on-write into
	// <dump>.overlay, write-through = writes go into the dumps
	ImageFile::Mode dumpMode;

	// Start with a blank SLC, SLCCMPT (erased, 0xFF) and MLC (32 GB eMMC,
	// zeros) instead of the dumps slc.bin, slccmpt.bin and mlc.bin: only
	// what the console writes is stored, in <name>.bin.overlay. Set by
	// --blank-storage, or by findConsoleStorage for a console without dumps.
	bool blankStorage;

	// Dump the TV and DRC scanout surfaces into <logDir>/scanout/ when they
	// change
	bool scanoutDump;

	// Show the TV and GamePad picture in a window (--window)
	bool window;

	// Renderer of the GPU draws: sw (software, default), vk (Vulkan) or
	// compare (both, the Vulkan results are checked against the software
	// renderer)
	std::string gpuBackend;

	// The battery backed RTC lost its supply before this power on, so its
	// registers come up in their reset state (boot0 then boots from SD)
	bool rtcPowerLoss;
	
	// --timing accurate|fast|free: PPC instructions per time base tick. accurate
	// is the value measured on the console (20); fast gives the PPC fewer
	// instructions per tick, so the emulated time runs faster while the PPC
	// looks slower to the guest. The cores stay coupled (TimeSync) in both modes. free: the PPC cores
	// never wait, their time follows the ARM at a changing ratio
	// (PPCProcessor::followARM); 1 is only the start value.
	uint32_t ppcInstrsPerTick;
	bool timeCoupling; // false with --timing free

	// The console's OTP (1024 bytes): keys and security level. Default:
	// otp.bin in consoleDir.
	std::string otpFile;

	// EDID of the TV on the HDMI port (empty = no TV connected). Default:
	// hdmi_edid.bin in consoleDir if it exists.
	std::string hdmiEdidFile;

	// Folder for the guest logs (iosu.txt, syslog.txt, coslog.txt, ...) and
	// the scanout dumps. Default: logs, or <consoleDir>/logs if --console
	// was given, so that several consoles can run at the same time.
	std::string logDir;

	// --replace-rpx <name>=<file>: debug aid (HLE), IOS-MCP serves the RPX <name>
	// of the foreground application from <file> (ARMHacks::replaceLoadFile, src/hacks)
	std::string replaceRpxName;
	std::string replaceRpxFile;

	// --coldboot menu|hs|<title id>: debug aid (HLE), IOS-MCP boots this title
	// instead of default_title_id of system.xml (ARMHacks::overrideColdbootTitle, src/hacks).
	// coldbootTitleId is only used for a title id (16 hex digits, optionally
	// with a '-' after the first 8, as in 00050010-10040200).
	std::string coldbootTitle;
	uint64_t coldbootTitleId;

	// --idle-skip: debug aid (HLE), an idle PPC core skips most of its calls
	// of KeProcYieldCore in the retail 5.5.x kernel (PPCHacks, src/hacks)
	bool idleSkip;

	// --nssl-ignore-client-pki: debug aid (HLE), IOS-NSEC reports success when
	// NSSL SetClientPKI fails (ARMHacks::ignoreClientPkiError, src/hacks)
	bool nsslIgnoreClientPki;
};
