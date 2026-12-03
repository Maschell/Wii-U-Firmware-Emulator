
#include "history.h"

#include <readline/history.h>
#include "common/platform.h"
#include <string>
#include <cstdlib>


namespace History {
	std::string filename;

	void init() {
		using_history();
		
		std::string directory;
#ifdef _WIN32
		char *appdata = getenv("APPDATA");
		if (appdata)
			directory = std::string(appdata) + "/wiiu-firmware-emulator";
		else
			directory = "wiiu-firmware-emulator";
#else
		char *home = getenv("HOME");
		char *xdg_data = getenv("XDG_DATA_HOME");

		if (xdg_data && xdg_data[0] == '/')
			directory = std::string(xdg_data) + "/wiiu-firmware-emulator";
		else
			directory = std::string(home) + "/.local/share/wiiu-firmware-emulator";
#endif

		platform_mkdir(directory.c_str());
		filename = directory + "/history";
		read_history(filename.c_str());
	}

	void append(char *line) {
		add_history(line);
		write_history(filename.c_str());
	}
}
