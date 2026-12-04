
#include "common/filestreamin.h"
#include "common/filestreamout.h"
#include "common/fileutils.h"
#include "common/buffer.h"
#include "common/platform.h"

#include <cstdio>

Buffer FileUtils::load(std::string filename) {
	FileStreamIn stream(filename);
	return stream.read(stream.size());
}

void FileUtils::save(std::string filename, Buffer data) {
	FileStreamOut stream(filename);
	stream.write(data);
}

bool FileUtils::exists(std::string filename) {
	FILE *file = fopen(filename.c_str(), "rb");
	if (!file) return false;
	fclose(file);
	return true;
}

void FileUtils::makeDirs(std::string path) {
	for (size_t i = 1; i <= path.size(); i++) {
		if (i == path.size() || path[i] == '/' || path[i] == '\\') {
			platform_mkdir(path.substr(0, i).c_str());
		}
	}
}
