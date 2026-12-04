
#pragma once

#include "common/buffer.h"
#include <string>

class FileUtils {
public:
	static Buffer load(std::string filename);
	static void save(std::string filename, Buffer data);
	static bool exists(std::string filename);

	// Creates the folder and its missing parents
	static void makeDirs(std::string path);
};
