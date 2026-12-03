
#include "history.h"

#include "common/platform.h"

#include <readline/history.h>
#include <string>


namespace History {
	std::string filename;

	void init() {
		using_history();
		
		std::string directory = platform_data_dir() + "/wiiu-firmware-emulator";
		
		platform_mkdir(directory.c_str());
		filename = directory + "/history";
		read_history(filename.c_str());
	}

	void append(char *line) {
		add_history(line);
		write_history(filename.c_str());
	}
}
