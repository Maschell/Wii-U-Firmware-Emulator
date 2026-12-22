#include "common/platform.h"

#include <cerrno>
#include <cstdlib>
#include <map>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#include <sys/stat.h>
#else
#include <dlfcn.h>
#include <sys/mman.h>
#include <sys/stat.h>
#endif


#ifdef _WIN32

// One executable heap for all JIT pages. VirtualAlloc would reserve 64 KiB
// address space for every 4 KiB page of guest code.
static HANDLE exec_heap() {
	static HANDLE heap = HeapCreate(HEAP_CREATE_ENABLE_EXECUTE, 0, 0);
	return heap;
}

void *exec_alloc(size_t size) {
	return HeapAlloc(exec_heap(), 0, size);
}

void exec_free(void *ptr, size_t) {
	HeapFree(exec_heap(), 0, ptr);
}

int platform_mkdir(const char *path) {
	return _mkdir(path);
}

// The CPU sets (logical processors) for platform_separate_cores: the first one
// of each core, of the L3 cache with the most cores (the calling thread's one if
// there are several) or, if that has too few, of all caches
static std::vector<ULONG> find_separate_cores(int threads) {
	ULONG size = 0;
	GetSystemCpuSetInformation(nullptr, 0, &size, GetCurrentProcess(), 0);
	std::vector<char> buffer(size);
	if (!size || !GetSystemCpuSetInformation(
		(PSYSTEM_CPU_SET_INFORMATION)buffer.data(), size, &size, GetCurrentProcess(), 0)) {
		return {};
	}
	
	struct Cache {
		std::map<int, ULONG> cores; // core index -> CPU set
		bool current = false;
	};
	std::map<int, Cache> caches;
	
	PROCESSOR_NUMBER processor;
	GetCurrentProcessorNumberEx(&processor);
	
	for (size_t pos = 0; pos < size;) {
		PSYSTEM_CPU_SET_INFORMATION info = (PSYSTEM_CPU_SET_INFORMATION)(buffer.data() + pos);
		if (info->Type == CpuSetInformation) {
			Cache &cache = caches[info->CpuSet.Group << 8 | info->CpuSet.LastLevelCacheIndex];
			cache.cores.insert({info->CpuSet.CoreIndex, info->CpuSet.Id});
			if (info->CpuSet.Group == processor.Group &&
				info->CpuSet.LogicalProcessorIndex == processor.Number) {
				cache.current = true;
			}
		}
		pos += info->Size;
	}
	
	const Cache *best = nullptr;
	for (const auto &entry : caches) {
		const Cache &cache = entry.second;
		if (!best || cache.cores.size() > best->cores.size() ||
			(cache.cores.size() == best->cores.size() && cache.current)) {
			best = &cache;
		}
	}
	
	std::vector<ULONG> sets;
	for (const auto &entry : caches) {
		const Cache &cache = entry.second;
		if (&cache == best || best->cores.size() < (size_t)threads) {
			for (const auto &core : cache.cores) sets.push_back(core.second);
		}
	}
	if (sets.size() < (size_t)threads) return {};
	return sets;
}

void platform_separate_cores(int threads) {
	static const std::vector<ULONG> sets = find_separate_cores(threads);
	if (!sets.empty()) {
		SetThreadSelectedCpuSets(GetCurrentThread(), sets.data(), (ULONG)sets.size());
	}
}

long long pread(int fd, void *buf, size_t count, uint64_t offset) {
	HANDLE file = (HANDLE)_get_osfhandle(fd);
	if (file == INVALID_HANDLE_VALUE) {
		errno = EBADF;
		return -1;
	}
	OVERLAPPED ov = {};
	ov.Offset = (DWORD)offset;
	ov.OffsetHigh = (DWORD)(offset >> 32);
	DWORD done = 0;
	if (!ReadFile(file, buf, (DWORD)count, &done, &ov)) {
		if (GetLastError() == ERROR_HANDLE_EOF) return 0;
		errno = EIO;
		return -1;
	}
	return done;
}

long long pwrite(int fd, const void *buf, size_t count, uint64_t offset) {
	HANDLE file = (HANDLE)_get_osfhandle(fd);
	if (file == INVALID_HANDLE_VALUE) {
		errno = EBADF;
		return -1;
	}
	OVERLAPPED ov = {};
	ov.Offset = (DWORD)offset;
	ov.OffsetHigh = (DWORD)(offset >> 32);
	DWORD done = 0;
	if (!WriteFile(file, buf, (DWORD)count, &done, &ov)) {
		errno = EIO;
		return -1;
	}
	return done;
}

int fsync(int fd) {
	return _commit(fd);
}

#else

void platform_separate_cores(int) {}

void *exec_alloc(size_t size) {
	void *ptr = mmap(
		NULL, size, PROT_READ | PROT_WRITE | PROT_EXEC,
		MAP_ANONYMOUS | MAP_PRIVATE, -1, 0
	);
	return ptr == MAP_FAILED ? nullptr : ptr;
}

void exec_free(void *ptr, size_t size) {
	munmap(ptr, size);
}

int platform_mkdir(const char *path) {
	return mkdir(path, 0755);
}

#endif


#ifdef _WIN32

std::string platform_data_dir() {
	const char *appdata = getenv("APPDATA");
	return appdata ? appdata : ".";
}

bool platform_file_size(const char *path, uint64_t *size) {
	struct _stat64 st;
	if (_stat64(path, &st) < 0) return false;
	*size = st.st_size;
	return true;
}

#else

std::string platform_data_dir() {
	const char *xdg_data = getenv("XDG_DATA_HOME");
	if (xdg_data && xdg_data[0] == '/') return xdg_data;
	return std::string(getenv("HOME")) + "/.local/share";
}

bool platform_file_size(const char *path, uint64_t *size) {
	struct stat st;
	if (stat(path, &st) < 0) return false;
	*size = st.st_size;
	return true;
}

#endif


// Shared libraries (the Vulkan loader)
#ifdef _WIN32

void *platform_load_library(const char *name) {
	return (void *)LoadLibraryA(name);
}

void *platform_library_symbol(void *library, const char *name) {
	return (void *)GetProcAddress((HMODULE)library, name);
}

void platform_free_library(void *library) {
	FreeLibrary((HMODULE)library);
}

#else

void *platform_load_library(const char *name) {
	return dlopen(name, RTLD_NOW | RTLD_LOCAL);
}

void *platform_library_symbol(void *library, const char *name) {
	return dlsym(library, name);
}

void platform_free_library(void *library) {
	dlclose(library);
}

#endif
