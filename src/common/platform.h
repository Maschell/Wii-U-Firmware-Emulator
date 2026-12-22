#pragma once

// Platform layer: the few things that differ between Linux and native
// Windows (MinGW-w64, UCRT64).

#include <cstddef>
#include <cstdint>
#include <string>

#ifdef _WIN32
#include <io.h>
#include <direct.h>
#include <fcntl.h>
#else
#include <unistd.h>
#include <fcntl.h>
#endif


// The JIT emits x86-64 code for the System V calling convention: the CPU
// object comes in RDI, arguments in RDI/RSI/RDX/RCX, RDI and RSI may be
// clobbered by a callee, no shadow space. On Windows the default is the
// Microsoft convention (RCX/RDX/R8/R9, 32 bytes shadow space, RDI/RSI and
// XMM6-15 callee-saved). Every C++ function that generated code calls or
// jumps to, and the function pointer type that calls into generated code,
// is therefore declared with JIT_ABI. GCC then generates the System V entry
// and handles the transition to the Microsoft convention itself (saving
// RDI/RSI/XMM6-15 around calls into the JIT, shadow space for calls from a
// helper into normal code).
#if defined(_WIN32) && defined(__x86_64__)
#define JIT_ABI __attribute__((sysv_abi))
#else
#define JIT_ABI
#endif


// Memory for generated code (read, write and execute).
void *exec_alloc(size_t size);
void exec_free(void *ptr, size_t size);


// For the threads of the emulated cores, which are busy all the time and share
// much data: lets the calling thread run only on one logical processor of each
// physical core, of the cores behind one L3 cache if it has enough of them for
// the given number of threads. Windows otherwise puts such threads on the two
// logical processors of the same core although other cores are idle (measured on
// a Ryzen 9 5950X: 1.6 times slower). Without effect on Linux and on hosts with
// too few cores.
void platform_separate_cores(int threads);


// Opens a file with O_BINARY on Windows (no newline translation).
#ifndef O_BINARY
#define O_BINARY 0
#endif

int platform_mkdir(const char *path);

// Directory for per-user data (APPDATA on Windows, XDG_DATA_HOME or
// ~/.local/share elsewhere), without a trailing slash.
std::string platform_data_dir();

// Size of a file in bytes (64 bit, the dumps are larger than 4 GiB).
// Returns false if the file does not exist.
bool platform_file_size(const char *path, uint64_t *size);

// Shared libraries: null if the library or symbol does not exist
void *platform_load_library(const char *name);
void *platform_library_symbol(void *library, const char *name);
void platform_free_library(void *library);


#ifdef _WIN32
// Positional read/write without moving a shared file offset (like POSIX).
long long pread(int fd, void *buf, size_t count, uint64_t offset);
long long pwrite(int fd, const void *buf, size_t count, uint64_t offset);
int fsync(int fd);
#endif
