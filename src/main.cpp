
#include "emulator.h"
#include "history.h"
#include "common/logger.h"
#include "common/sys.h"
#include "hardware/sdimage.h"

#include <cstring>
#include <cstdlib>
#include <string>

int main(int argc, const char *argv[]) {
	// Removes --script and --debug-port from argv (see DebugOptions)
	argc = DebugOptions::consume(argc, argv);
	// Removes --sd, --sd-readonly and --sd-write-through (see SDOptions)
	argc = SDOptions::consume(argc, argv);

	Logger::init(Logger::DEBUG);
	History::init();

	Emulator *emulator = new Emulator();
	
	for (int i = 1; i < argc; i++) {
		if (std::strcmp(argv[i], "--autorun") == 0) {
			emulator->setAutorun(true);
		}
		else if (std::strcmp(argv[i], "--status") == 0 && i + 1 < argc) {
			emulator->setStatusInterval(std::atoi(argv[++i]));
		}
		else {
			Sys::out->write("Usage: %s [--autorun] [--status <seconds>]\n", std::string(argv[0]));
			delete emulator;
			return 1;
		}
	}
	
	emulator->run();
	delete emulator;

	return 0;
}
