CXX ?= g++

FLAGS = -std=c++14 -O2 -g -flto -Wno-invalid-offsetof

LIBS = -lreadline -lhistory -lcrypto

ifeq ($(OS),Windows_NT)
# Native Windows build with MSYS2 UCRT64 (see README, "Windows").
# - 64-bit off_t/stat for the large NAND/MLC/SD files
# - no red zone: the JIT helpers use the System V ABI (JIT_ABI), and Windows
#   may write below RSP
# - static, so main.exe runs without the MSYS2 DLLs in PATH
FLAGS += -D_FILE_OFFSET_BITS=64 -D__USE_MINGW_ANSI_STDIO=1 -mno-red-zone
LIBS += -ltermcap -lws2_32 -lcrypt32 -lgdi32 -luser32 -static
else
# dlopen of the Vulkan loader (--gpu vk)
LIBS += -ldl
endif

LDFLAGS = $(FLAGS) -pthread
SRCFLAGS = $(FLAGS) -Isrc -MMD

# A second build next to a running main.exe: make BUILD=build/x TARGET=build/x/main
BUILD ?= build
TARGET ?= main

SRC = $(shell find src/ -type f -name "*.cpp")
SRC += $(shell find src/ -type f -name "*.c")
OBJS = $(patsubst src/%,$(BUILD)/%.o,$(SRC))

$(TARGET): $(OBJS)
	$(CXX) -o $@ $(LDFLAGS) $(OBJS) $(LIBS)

$(BUILD)/%.o: src/%
	@mkdir -p $(dir $@)
	$(CXX) $(SRCFLAGS) -c -o $@ $<

clean:
	rm -rf $(BUILD)
	rm -f $(TARGET) $(TARGET).exe

-include $(OBJS:.o=.d)
