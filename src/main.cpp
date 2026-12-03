
#include "emulator.h"
#include "history.h"
#include "common/logger.h"
#include "hardware/sdimage.h"

int main(int argc, const char *argv[]) {
	// Removes --script and --debug-port from argv (see DebugOptions)
	argc = DebugOptions::consume(argc, argv);
	// Removes --sd, --sd-readonly and --sd-write-through (see SDOptions)
	argc = SDOptions::consume(argc, argv);

	Logger::init(Logger::DEBUG);
	History::init();

	Emulator *emulator = new Emulator();
	emulator->run();
	delete emulator;

	return 0;
}
