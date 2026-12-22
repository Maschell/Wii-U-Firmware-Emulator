# Wii U Firmware Emulator
This emulator emulates the Wii U processors and hardware at the lowest level. It's currently able to emulate all the way through boot0, boot1, IOSU and Cafe OS up to the Wii U menu.

This emulator used to be written in both Python and C++. You can still find the source code of this emulator in the branch 'old'.

> **Disclaimer:** compared with upstream, the changes on this branch are vibe coded: AI reverse engineering and AI coding, tested against real firmware dumps.

## Status
- With NAND dumps of a retail console (5.5.x), boot0, boot1, IOSU and Cafe OS boot to the Wii U Menu. The HOME Button Menu opens and closes, and the GamePad works through the emulated DRH (keyboard and mouse in `--window`).
- A dump of a console that coldboots into Aroma boots into Aroma with a matching SD card image (`--sd`): the IOSU and PPC exploits work in the emulator, it boots with Aroma into the Wii U Menu, and the Aroma config menu can be opened there.
- A console set up without NAND dumps (`scripts/setup_console.py`) boots to the initial setup of a new console and currently stops after `DRMAPP: Finalize`.
- The GPU renders in software or with Vulkan; GX2 test programs match the console in most cases.
- The UVD video decoder runs its firmware and decodes progressive H.264 (DuckTales Remastered plays its intro videos and reaches the title screen). Interlaced video and VC-1 are not supported yet.
- Not emulated yet: network, Pro Controller and Wiimote.

## Instructions
1. Make sure you have a g++ compiler that supports c++14, the OpenSSL and readline libraries and the Vulkan headers (`libvulkan-dev`; the Vulkan loader and a driver are only needed at run time for `--gpu vk`).
2. Dump the following files from your Wii U (with the Wii U NAND Dumper and minute for example) and put them into the 'files' folder: `boot0.bin`, `otp.bin`, `seeprom.bin`, `mlc.bin`, `slc.bin` and `slccmpt.bin`. The emulator does not write into these files: whatever the firmware writes to the SLC, SLCCMPT, MLC and SEEPROM goes into a copy-on-write overlay `files/<name>.overlay`. Delete the overlays to start again from the unchanged dumps.
3. Edit `files/otp.bin` and insert the boot1 ancast key at offset `0x3A0`.
4. Create `files/espresso_key.bin` and put the espresso ancast key into it.
5. Run `make` to compile the emulator.

Without NAND dumps only `boot0.bin` and the Espresso key have to come from a console; `scripts/setup_console.py` builds the rest from NUS titles, see [docs/SETUP_WITHOUT_DUMPS.md](docs/SETUP_WITHOUT_DUMPS.md).

### Several consoles
`--console <dir>` selects the folder with the files of one console (`otp.bin`, `seeprom.bin`, the NAND dumps if it has any, and the overlays), `files` by default. `boot0.bin`, `espresso_key.bin` and the DSP ROMs always come from `files/`. A console folder has either all three NAND dumps or none; without dumps the storage is blank (as with `--blank-storage`). With `--console` the guest logs go to `<console>/logs/`. Two emulators must never use the same console folder at the same time.

### Windows
The emulator also builds as a native Windows program with MSYS2 (UCRT64):
1. Install `mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-readline mingw-w64-ucrt-x86_64-openssl mingw-w64-ucrt-x86_64-vulkan-headers make` (for SD images also `dosfstools mingw-w64-ucrt-x86_64-mtools`).
2. Build in an UCRT64 shell with `make`. The result is a statically linked `main.exe`.

The JIT emits code for the System V calling convention; on Windows all C++ functions called from generated code are declared `JIT_ABI` (`__attribute__((sysv_abi))`, see `src/common/platform.h`).

## Configuration
`src/config.h` contains a few macros that enable/disable certain features of the emulator, such as breakpoints. Enabling a feature adds interesting commands to the debugger but may slow down the emulator a bit.

| Option | Description |
| --- | --- |
| `STATS` | Tracks some statistics about the emulator, such as the number of instructions that are executed or the number of system calls. |
| `METRICS` | Tracks even more statistics: counts how often each individual PowerPC instruction is executed and how often each system call is taken. |
| `WATCHPOINTS` | Enables memory watchpoints in the debugger. |
| `BREAKPOINTS` | Enables instruction breakpoints in the debugger. |
| `SYSLOG` | Writes the system log into `syslog.txt` in the log folder (`--log-dir`). |
| `DSPDMA` | Logs DSP DMA transfers to `logs/dspdma.txt`. |
| `HISTORY` | Records the last executed ARM instructions for the debugger command `armhistory`. |
| `GPU_SPIRV_DUMP` | Saves the shaders that the Vulkan renderer generates to `gpu_spirv/` (check them with `spirv-val --target-env vulkan1.3`). |

Additionally, you can adjust the log level in `src/main.cpp`. To disable warnings about unimplemented hardware features set the log level to `ERROR` or `NONE`.

## Command line options
| Option | Description |
| --- | --- |
| `--autorun` | Run without waiting at the debugger prompt. |
| `--status <seconds>` | Print a status line (pc of every core, emulated time) every `<seconds>` seconds. |
| `--script <file>` | Run the debugger commands in `<file>` first. |
| `--debug-port <port>` | Accept debugger commands over TCP on 127.0.0.1. One client at a time; while the emulator runs, only `pause` is accepted. |
| `--sd <image>` | Insert an SD card backed by an image file. By default writes go to a copy-on-write overlay `<image>.overlay`; the image itself is never written. |
| `--sd-readonly` | The SD card is write protected. |
| `--sd-write-through` | Write directly into the SD image. |
| `--console <dir>` | The folder with the console's own files (default `files`). |
| `--dumps-write-through` | Write directly into the console's `slc.bin`, `slccmpt.bin`, `mlc.bin` and `seeprom.bin` instead of their overlays. |
| `--blank-storage` | Start with an erased SLC and SLCCMPT and an empty 32 GB MLC even if the console has NAND dumps. |
| `--rtc-power-loss` | The RTC lost its battery power before this power on; boot0 then loads boot1 from the SD card. |
| `--otp <file>` | Use this OTP instead of `<console>/otp.bin`. |
| `--hdmi-edid <file>` | Connect a TV with this EDID to HDMI (default `<console>/hdmi_edid.bin` if it exists; otherwise no TV). |
| `--log-dir <dir>` | Folder for the guest logs and the scanout dumps (default `logs`, with `--console` `<console>/logs`). |
| `--scanout-dump` | Write the TV/DRC picture to `<log dir>/scanout/` whenever it changes (at most once per second). |
| `--window` | Show the TV and GamePad picture in a window (Windows only). The keyboard drives the GamePad (A, B, X, Y, arrow keys, Q/E = L/R, 1/3 = ZL/ZR, Enter = plus, Backspace = minus, H = home), the mouse its touch screen. |
| `--gpu <renderer>` | GPU renderer: `sw` (software, default), `vk` (Vulkan on the host GPU) or `compare` (both, the Vulkan results are compared with the software renderer). |
| `--timing <mode>` | `accurate` (default): the PPC runs 20 instructions per time base tick, as measured on the console. `fast`: 10, faster, but the PPC looks slower to the guest. `free`: 1, the cores are not coupled (diagnosis only). |

### Debug aids (HLE)
These options patch guest code or data at fixed addresses of the retail 5.5.x firmware. They are not part of the low level emulation and are off unless given.

| Option | Description |
| --- | --- |
| `--coldboot menu\|hs\|<title id>` | IOS-MCP boots this title instead of `default_title_id` of `system.xml`. `menu` (Wii U Menu) and `hs` (Health & Safety) keep the region of `system.xml`; a title id has 16 hex digits (`0005001010040200` or `00050010-10040200`). |
| `--replace-rpx <name>=<file>` | IOS-MCP serves the RPX `<name>` of the foreground application from the host file `<file>`, e.g. `safe.rpx=test.rpx` runs `test.rpx` in place of Health & Safety. |
| `--idle-skip` | An idle PPC core skips most of its yield system calls (KeProcYieldCore) and only moves its time on. Makes idle phases faster. |
| `--nssl-ignore-client-pki` | IOS-NSEC reports success when NSSL SetClientPKI fails (console set up with a wrong SSL key in the OTP). |

## Debugger
Using this emulator you can actually see what boot1, IOSU and Cafe OS look like at runtime, and even perform debugging operations on them. You can stop execution and show the debugger by pressing Ctrl+C at any point.

| Command | Description |
| --- | --- |
| `help` | Print list of commands. |
| `exit` | Stop the emulator. |
| `quit` | Same as `exit`. |
| `select arm/ppc0/ppc1/ppc2/dsp` | Select a processor to debug. |
| `step (<steps>)` | Execute a fixed number of instructions on the current processor. |
| `run (<n>s)` | Continue emulation normally. With `<n>s`, pause again after n seconds. |
| `pause` | Over TCP: break into the debugger while the emulator runs. |
| `continue-until <address>` | Continue until the current processor reaches the given address. Only valid if `BREAKPOINTS` is enabled. |
| `reset` | Reset the emulator to its initial state. |
| `restart` | Restart emulation from the beginning. This is the same as executing `reset` and then `run`. |
| `stats` | Print some interesting statistics, such as the number of instructions that have been executed so far. Only valid if `STATS` is enabled. |
| `metrics ppc0/ppc1/ppc2 category/frequency` | Print how often every PowerPC instruction has been executed on the given core, either sorted by category or sorted by frequency. Only valid if `METRICS` is enabled. |
| `syscalls ppc0/ppc1/ppc2` | Print how often each system call has been executed on the given core, sorted by frequency. Only valid if `METRICS` is enabled. |
| `break add/del <address>` | Add or remove a breakpoint. Only valid if `BREAKPOINTS` is enabled. |
| `break list` | Print breakpoint list. Only valid if `BREAKPOINTS` is enabled. |
| `break clear` | Remove all breakpoints. Only valid if `BREAKPOINTS` is enabled. |
| `watch add/del virt/phys read/write <address>` | Add/remove a memory read/write watchpoint at the given virtual or physical address. A physical write watchpoint also triggers on device (DMA) writes. Only valid if `WATCHPOINTS` is enabled. |
| `watch list` | Print watchpoint list. Only valid if `WATCHPOINTS` is enabled. |
| `watch clear` | Remove all watchpoints. Only valid if `WATCHPOINTS` is enabled. |
| `state (full)` | Print all general purpose registers on the current processor and some other important registers. If `full` is passed, many other special registers are printed as well. |
| `print <expr>` | Evaluate the given expression and print the result. |
| `trace` | Print stack trace on the current processor. |
| `armtrap <start> <end>` / `armtrap off` | Break once before the ARM executes code in `[start, end)`. Only valid if `BREAKPOINTS` is enabled. |
| `armhistory (<n>)` | Print the last executed ARM instructions. Only valid if `HISTORY` is enabled. |
| `read virt/phys <address> <length>` | Read `length` bytes at the given virtual or physical `address` and print them both in hex and ascii characters. If a virtual address is given, the MMU of the current processor is used to translate the address. |
| `read code/data <address> <length>` | Read `length` bytes at the given DSP memory address and print them in hex. |
| `write virt/phys <address> <hex bytes>` | Write bytes to memory. |
| `dump virt/phys <address> <length> <file>` | Write memory to a file. |
| `load virt/phys <address> <file>` | Load a file into memory. |
| `setreg <register> <value>` | Set a register of the current processor. |
| `translate <address>` | Translate the given virtual address and print the physical address, using the MMU of the current processor. |
| `memmap` | Print the virtual memory map of the current processor. |
| `modules` | Print the list of loaded RPL files and the starting address of their .text segment. |
| `module <name>` | Print more information about a specific module. |
| `threads` | Print thread list for IOSU or COS (depending on the current processor). |
| `thread <id>` | Print more information about a specific thread for IOSU or COS (depending on the current processor). If a thread is waiting, this command tries to figure out what it is waiting for. If a PPC processor is being debugged, this command also tries to print a stack trace for the given thread. |
| `queues` | Print list of message queues in IOSU. |
| `queue <id>` | Print more information about a specific message queue in IOSU. |
| `devices` | Print the state of all ipc devices in IOSU. |
| `hardware` | Print the content of a few hardware registers (`PI`/`GPU`/`LATTE`). |
| `screenshot tv/drc <file.png>` | Write the current scanout surface as PNG. Only linear 32 bpp surfaces are correct; tiled surfaces are written as a raw dump. |
| `ipc` | Lists pending IPC requests from the PPC cores. |
| `pad` | Print the state of the emulated GamePad (DRC 0). |
| `pad press/hold/release <buttons>` | Press (for 0.1 s of emulated time), hold or release GamePad buttons: `a b x y up down left right l r zl zr plus minus home lstick rstick tv`, or `all`. The input goes through the emulated DRH USB device, so IOSU and Cafe OS see it like a real GamePad. Apps with a low frame rate can miss a `press`; then use `hold`, `run 5s`, `release`. |
| `button power/eject` | Short press of the console's POWER or EJECT button (SMC event). |
| `pad stick l/r <x> <y>` | Move a stick; `x` and `y` go from -1 to 1, up and right are positive. |
| `volumes` | Print list of filesystem volumes in IOSU. |
| `fileclients` | Print list of filesystem clients. |
| `slccache` | Print information about SLC cache in IOSU. |
