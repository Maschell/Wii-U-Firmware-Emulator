#include "options.h"

#include "common/sys.h"

#include <cstring>
#include <cstdlib>


Options::Options() {
	autorun = false;
	statusInterval = 0;
	debugPort = 0;
	sdMode = ImageFile::MODE_OVERLAY;
	dumpMode = ImageFile::MODE_OVERLAY;
	scanoutDump = false;
}

bool Options::parse(int argc, const char *argv[]) {
	for (int i = 1; i < argc; i++) {
		const char *arg = argv[i];
		bool hasValue = i + 1 < argc;

		if (strcmp(arg, "--autorun") == 0) autorun = true;
		else if (strcmp(arg, "--status") == 0 && hasValue) {
			statusInterval = atoi(argv[++i]);
		}
		else if (strcmp(arg, "--script") == 0 && hasValue) {
			script = argv[++i];
		}
		else if (strcmp(arg, "--debug-port") == 0 && hasValue) {
			debugPort = atoi(argv[++i]);
		}
		else if (strcmp(arg, "--sd") == 0 && hasValue) {
			sdImage = argv[++i];
		}
		else if (strcmp(arg, "--sd-readonly") == 0) sdMode = ImageFile::MODE_READONLY;
		else if (strcmp(arg, "--sd-write-through") == 0) sdMode = ImageFile::MODE_WRITE_THROUGH;
		else if (strcmp(arg, "--dumps-write-through") == 0) dumpMode = ImageFile::MODE_WRITE_THROUGH;
		else if (strcmp(arg, "--scanout-dump") == 0) scanoutDump = true;
		else {
			return false;
		}
	}
	return true;
}

void Options::printUsage(const char *program) {
	Sys::out->write(
		"Usage: %s [options]\n"
		"    --autorun              run without waiting at the debugger prompt\n"
		"    --status <seconds>     print a status line every <seconds> seconds\n"
		"    --script <file>        run the debugger commands in <file> first\n"
		"    --debug-port <port>    accept debugger commands over TCP (127.0.0.1)\n"
		"    --sd <image>           insert an SD card backed by an image file\n"
		"                           (writes go into <image>.overlay)\n"
		"    --sd-readonly          the SD card is write protected\n"
		"    --sd-write-through     write directly into the SD image (dangerous)\n"
		"    --dumps-write-through  write directly into files/slc.bin, slccmpt.bin,\n"
		"                           mlc.bin and seeprom.bin (dangerous; by default\n"
		"                           writes go into <dump>.overlay)\n"
		"    --scanout-dump         dump the TV/DRC scanout into logs/scanout/\n",
		std::string(program)
	);
}
