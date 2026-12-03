
#include "emulator.h"
#include "options.h"
#include "history.h"
#include "common/logger.h"

int main(int argc, const char *argv[]) {
	Options options;
	if (!options.parse(argc, argv)) {
		options.printUsage(argv[0]);
		return 1;
	}

	Logger::init(Logger::DEBUG);
	History::init();

	Emulator *emulator = new Emulator(options);
	emulator->run();
	delete emulator;

	return 0;
}
