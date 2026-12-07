
#include "debugger/debugger.h"
#include "debugger/expression.h"
#include "debugger/common.h"
#include "emulator.h"
#include "history.h"

#include "common/sys.h"
#include "common/buffer.h"

#include <readline/readline.h>
#include <algorithm>
#include <fstream>
#include <cstdlib>
#include <iterator>
#include <thread>
#include <chrono>
#include <cstring>
#include <cstdlib>


// Set by SIGINT (emulator.cpp), TCP "pause" and "run <n>s".
extern bool keyboard_interrupt;


const char *HELP_TEXT =
	"General:\n"
	"    help\n"
	"    exit\n"
	"    quit\n"
	"    select arm/ppc0/ppc1/ppc2/dsp\n"
	"\n"
	"Emulation:\n"
	"    step (<steps>)\n"
	"    run (<n>s)                         // with <n>s: pause after n seconds\n"
	"    pause                              // over TCP: break into the debugger\n"
	#if BREAKPOINTS
	"    continue-until <address>           // temporary breakpoint\n"
	#endif
	"    reset\n"
	"    restart\n"
	#if STATS
	"    stats\n"
	#endif
	#if METRICS
	"    metrics ppc0/ppc1/ppc2 category/frequency\n"
	"    syscalls ppc0/ppc1/ppc2\n"
	#endif
	#if BREAKPOINTS || WATCHPOINTS
	"\n"
	"Debugging:\n"
	#endif
	#if BREAKPOINTS
	"    break add/del <address>\n"
	"    break list\n"
	"    break clear\n"
	#endif
	#if BREAKPOINTS && WATCHPOINTS
	"    \n"
	#endif
	#if WATCHPOINTS
	"    watch add/del virt/phys read/write <address>  // phys write: also device writes\n"
	"    watch list\n"
	"    watch clear\n"
	#endif
	"\n"
	"CPU state:\n"
	"    state (full)\n"
	"    print <expr>\n"
	"    trace\n"
	#if BREAKPOINTS
	"    armtrap <start> <end> / armtrap off  // break before ARM code in [start, end), once\n"
	#endif
	#if HISTORY
	"    armhistory (<n>)                   // last executed ARM instructions\n"
	#endif
	"\n"
	"Memory state:\n"
	"    read virt/phys <address> <length>  // ARM + PPC\n"
	"    read code/data <address> <length>  // DSP\n"
	"    write virt/phys <address> <hex bytes>\n"
	"    dump virt/phys <address> <length> <file>\n"
	"    load virt/phys <address> <file>\n"
	"    setreg <register> <value>\n"
	"    translate <address>\n"
	"    memmap\n"
	"\n"
	"System state:\n"
	"    modules\n"
	"    module <name>\n"
	"    threads\n"
	"    thread <id>\n"
	"    hardware\n"
	"    screenshot tv/drc <file.png>  // tiled surfaces: raw dump\n"
	"    drawlog <count>               // log the next draws of the GPU\n"
	"    ipc\n"
	"\n"
	"Input:\n"
	"    pad                                // show the GamePad state\n"
	"    pad press/hold/release <buttons>   // a b x y up down left right l r zl zr\n"
	"                                       // plus minus home lstick rstick tv\n"
	"                                       // press: 0.1 s, release all: everything\n"
	"    pad stick l/r <x> <y>              // -1 to 1, up and right positive\n"
	"    pad touch [<x> <y>]                // 0 to 1 from the top left; no position: release\n"
	"    button power/eject                 // short press of a console button\n"
	"\n"
	"IOSU:\n"
	"    queues\n"
	"    queue <id>\n"
	"    devices\n"
	"    volumes\n"
	"    fileclients\n"
	"    slccache\n"
;


ArgParser::ArgParser(Ref<EvalContext> context, const std::vector<std::string> &args) {
	this->context = context;
	this->args = args;
	offset = 1;
}

bool ArgParser::eof() {
	return offset >= args.size();
}

bool ArgParser::finish() {
	if (!eof()) {
		Sys::out->write("Too many arguments.\n");
		return false;
	}
	return true;
}

bool ArgParser::check() {
	if (eof()) {
		Sys::out->write("Not enough arguments.\n");
		return false;
	}
	return true;
}

bool ArgParser::string(std::string *value) {
	if (!check()) return false;
	*value = args[offset++];
	return true;
}

bool ArgParser::integer(uint32_t *value) {
	if (!check()) return false;
	
	ExpressionParser parser;
	Ref<Node> expr = parser.parse(args[offset++]);
	if (!expr || !expr->evaluate(context, value)) {
		Sys::out->write("Failed to parse argument.\n");
		return false;
	}
	return true;
}


Debugger::Debugger(Emulator *emulator) :
	scanout(&emulator->physmem, &emulator->hardware.gpu, emulator->options.logFile("scanout")),
	window(&scanout, &emulator->hardware.drh)
{
	this->emulator = emulator;
	
	physmem = &emulator->physmem;
	
	arm = new ARMDebugger(physmem, &emulator->arm);
	ppc[0] = new PPCDebugger(physmem, &emulator->ppc[0], 0);
	ppc[1] = new PPCDebugger(physmem, &emulator->ppc[1], 1);
	ppc[2] = new PPCDebugger(physmem, &emulator->ppc[2], 2);
	dsp = new DSPDebugger(&emulator->dsp);
	
	core = 0;
	
	// Device write watchpoints: log, then stop the processor whose thread
	// did the write (it is selected in the debugger), or break into the
	// debugger if the write came from another thread.
	physmem->setDeviceWatchHandler([](uint32_t wp, uint32_t addr, uint32_t size) {
		static const char *names[] = {"ARM", "PPC0", "PPC1", "PPC2", "DSP"};
		Processor *cpu = Processor::current;
		int index = cpu ? cpu->getIndex() : -1;
		Sys::out->write(
			"Device write watchpoint hit at physical address 0x%X (write of %i bytes at 0x%X, %s thread)\n",
			wp, size, addr, index >= 0 && index < 5 ? names[index] : "main"
		);
		if (cpu) cpu->requestBreak();
		else keyboard_interrupt = true;
	});

	runGeneration = 0;
	
	if (!emulator->options.script.empty()) {
		std::ifstream file(emulator->options.script);
		if (!file) {
			Sys::out->write("Failed to open debugger script %s\n", emulator->options.script);
		}
		std::string line;
		while (std::getline(file, line)) {
			if (!line.empty() && line.back() == '\r') line.pop_back();
			size_t start = line.find_first_not_of(" \t");
			if (start == std::string::npos || line[start] == '#') continue;
			scriptLines.push_back(line.substr(start));
		}
	}
	
	if (emulator->options.debugPort) {
		server.reset(new DebugServer(emulator->options.debugPort));
		if (server->start()) {
			Sys::out->write("Debug server listening on 127.0.0.1:%i\n", emulator->options.debugPort);
		}
		else {
			Sys::out->write("Failed to start the debug server on port %i\n", emulator->options.debugPort);
			server.reset();
		}
	}

	if (emulator->options.window) {
		window.start();
	}
}

Debugger::~Debugger() {}

void Debugger::update() {
	if (emulator->options.scanoutDump) {
		scanout.poll();
	}
}

Ref<DebugInterface> Debugger::getInterface() {
	if (core == 0) return arm;
	if (core == 1) return ppc[0];
	if (core == 2) return ppc[1];
	if (core == 3) return ppc[2];
	if (core == 4) return dsp;
	return nullptr;
}

bool Debugger::isPPC() { return core == 1 || core == 2 || core == 3; }
bool Debugger::isDSP() { return core == 4; }

bool Debugger::nextLine(const std::string &prompt, std::string *line, bool *remote) {
	*remote = false;
	if (!scriptLines.empty()) {
		*line = scriptLines.front();
		scriptLines.pop_front();
		Sys::out->write("%s%s\n", prompt, *line);
		return true;
	}
	if (server) {
		if (!server->pop(line)) return false;
		*remote = true;
		Sys::out->write("%s%s\n", prompt, *line);
		return true;
	}
	
	char *text = readline(prompt.c_str());
	if (!text) return false;
	*line = text;
	History::append(text);
	free(text);

	return true;
}

void Debugger::removeTempBreakpoints() {
	#if BREAKPOINTS
	for (auto &bp : tempBreakpoints) {
		bp.first->removeBreakpoint(bp.second);
	}
	#endif
	tempBreakpoints.clear();
}

void Debugger::show(int core) {
	emulator->pause();
	runGeneration++; // cancels a pending "run <n>s" timer
	removeTempBreakpoints();
	
	if (core != -1) {
		this->core = core;
	}
	
	{
		DebugInterface *debugger = getInterface();
		std::string format = StringUtils::format("Stopped (%%s): %%s pc=0x%s\n", debugger->format());
		std::string message = StringUtils::format(
			format, core == -1 ? "interrupt" : "breakpoint/watchpoint", debugger->name(), debugger->pc()
		);
		Sys::out->write(message);
		
		if (server) {
			server->setPaused(true);
			server->event("@@@ stopped: " + message);
		}
	}
	
	debugging = true;
	while (debugging) {
		DebugInterface *debugger = getInterface();
		
		std::string format = StringUtils::format("%%s:%s> ", debugger->format());
		std::string prompt = StringUtils::format(format, debugger->name(), debugger->pc());
		
		std::vector<std::string> args;
		
		std::string line;
		bool remote;
		if (!nextLine(prompt, &line, &remote)) {
			ArgParser parser(debugger->getContext(), args);
			quit(&parser);
			return;
		}
		
		std::string current;
		for (char c : line) {
			if (c == ' ' || c == '\t') {
				if (!current.empty()) {
					args.push_back(current);
					current.clear();
				}
			}
			else {
				current += c;
			}
		}
		if (!current.empty()) {
			args.push_back(current);
		}
		
		std::string output;
		Ref<OutputTextStream> stdout_stream = Sys::out;
		if (remote) {
			Sys::out = new TeeOutput(stdout_stream, &output);
		}
		
		if (args.size() > 0) {
			ArgParser parser(debugger->getContext(), args);
			processCommand(args[0], &parser);
		}
		
		if (remote) {
			Sys::out = stdout_stream;
		}
		if (!debugging && server) {
			// Resuming: from now on the server only accepts "pause"
			server->setPaused(false);
		}
		if (remote) {
			server->reply(output);
		}
	}
}

void Debugger::processCommand(std::string command, ArgParser *args) {
	if (command == "help") help(args);
	else if (command == "exit") quit(args);
	else if (command == "quit") quit(args);
	else if (command == "select") select(args);
	
	else if (command == "step") step(args);
	else if (command == "run") run(args);
	else if (command == "pause") pause(args);
	#if BREAKPOINTS
	else if (command == "continue-until") continueUntil(args);
	#endif
	else if (command == "reset") reset(args);
	else if (command == "restart") restart(args);
	#if STATS
	else if (command == "stats") stats(args);
	#endif
	#if METRICS
	else if (command == "metrics") metrics(args);
	else if (command == "syscalls") syscalls(args);
	#endif
	
	#if BREAKPOINTS
	else if (command == "break") breakp(args);
	#endif
	#if WATCHPOINTS
	else if (command == "watch") watch(args);
	#endif
	
	else if (command == "state") state(args);
	else if (command == "print") print(args);
	else if (command == "trace") trace(args);
	#if BREAKPOINTS
	else if (command == "armtrap") armtrap(args);
	#endif
	#if HISTORY
	else if (command == "armhistory") armhistory(args);
	#endif
	
	else if (command == "read") read(args);
	else if (command == "write") write(args);
	else if (command == "setreg") setreg(args);
	else if (command == "dump") dump(args);
	else if (command == "load") load(args);
	else if (command == "translate") translate(args);
	else if (command == "memmap") memmap(args);
	
	else if (command == "modules") modules(args);
	else if (command == "module") module(args);
	else if (command == "threads") threads(args);
	else if (command == "thread") thread(args);
	else if (command == "queues") queues(args);
	else if (command == "queue") queue(args);
	else if (command == "devices") devices(args);
	else if (command == "hardware") hardware(args);
	else if (command == "screenshot") screenshot(args);
	else if (command == "drawlog") drawlog(args);
	else if (command == "pad") pad(args);
	else if (command == "button") button(args);
	else if (command == "ipc") ipc(args);
	
	else if (command == "volumes") volumes(args);
	else if (command == "fileclients") fileclients(args);
	else if (command == "slccache") slccache(args);
	
	else {
		Sys::out->write("Unknown command.\n");
	}
}

void Debugger::help(ArgParser *args) {
	if (!args->finish()) return;
	Sys::out->write(HELP_TEXT);
}

void Debugger::quit(ArgParser *args) {
	if (!args->finish()) return;
	emulator->quit();
	debugging = false;
}

void Debugger::select(ArgParser *args) {
	std::string name;
	if (!args->string(&name)) return;
	if (!args->finish()) return;
	
	if (name == "arm") core = 0;
	else if (name == "ppc0") core = 1;
	else if (name == "ppc1") core = 2;
	else if (name == "ppc2") core = 3;
	else if (name == "dsp") core = 4;
	else {
		Sys::out->write("Please provide a valid processor name.\n");
	}
}

void Debugger::step(ArgParser *args) {
	uint32_t count = 1;
	if (!args->eof()) {
		if (!args->integer(&count)) return;
		if (!args->finish()) return;
	}
	
	Processor *proc = getInterface()->getProcessor();
	if (!proc->isEnabled()) {
		Sys::out->write("Processor is disabled.\n");
		return;
	}
	
	for (uint32_t i = 0; i < count; i++) {
		proc->step();
	}
}

void Debugger::run(ArgParser *args) {
	// run            runs until a breakpoint, watchpoint or interrupt
	// run <n>s       runs for n seconds (wall clock), then pauses
	int seconds = 0;
	if (!args->eof()) {
		std::string time;
		if (!args->string(&time)) return;
		if (!args->finish()) return;

		char *end;
		long value = strtol(time.c_str(), &end, 10);
		if (end == time.c_str() || (*end && strcmp(end, "s") != 0) || value <= 0) {
			Sys::out->write("Usage: run (<seconds>s)\n");
			return;
		}
		seconds = value;
	}

	if (seconds) {
		uint32_t generation = ++runGeneration;
		std::thread([this, generation, seconds] {
			std::this_thread::sleep_for(std::chrono::seconds(seconds));
			if (runGeneration == generation) {
				keyboard_interrupt = true;
			}
		}).detach();
		Sys::out->write("Running for %i seconds.\n", seconds);
	}
	debugging = false;
}

void Debugger::pause(ArgParser *args) {
	// Sent over TCP while the emulator runs, it breaks into the debugger
	// (see DebugServer). While paused it only reports the state.
	if (!args->finish()) return;
	DebugInterface *debugger = getInterface();
	std::string format = StringUtils::format("Paused: %%s pc=0x%s\n", debugger->format());
	Sys::out->write(format, debugger->name(), debugger->pc());
}

#if BREAKPOINTS
void Debugger::continueUntil(ArgParser *args) {
	// Temporary breakpoint on the selected processor (all PPC cores if a
	// PPC core is selected), removed when the emulator stops again.
	uint32_t address;
	if (!args->integer(&address)) return;
	if (!args->finish()) return;

	std::vector<Processor *> cpus;
	if (isPPC()) {
		for (int i = 0; i < 3; i++) cpus.push_back(ppc[i]->getProcessor());
	}
	else {
		cpus.push_back(getInterface()->getProcessor());
	}

	for (Processor *cpu : cpus) {
		if (!cpu->isBreakpoint(address)) {
			cpu->addBreakpoint(address);
			tempBreakpoints.push_back(std::make_pair(cpu, address));
		}
	}
	Sys::out->write("Running until 0x%08X.\n", address);
	debugging = false;
}
#endif

static bool parseHex(const std::string &text, std::vector<uint8_t> *data) {
	std::string digits;
	for (char c : text) {
		if (isxdigit((unsigned char)c)) digits += c;
		else if (c != ' ' && c != '_' && c != ':') return false;
	}
	if (digits.size() > 2 && digits[0] == '0' && (digits[1] == 'x' || digits[1] == 'X')) {
		digits = digits.substr(2);
	}
	if (digits.empty() || digits.size() % 2) return false;
	for (size_t i = 0; i < digits.size(); i += 2) {
		data->push_back(strtoul(digits.substr(i, 2).c_str(), nullptr, 16));
	}
	return true;
}

// Translates a virtual range page by page (4 KiB). Returns false if a page
// is not mapped or a physical address is a hardware register.
bool Debugger::translateRange(bool virt, uint32_t address, uint32_t length, std::vector<std::pair<uint32_t, uint32_t>> *ranges) {
	uint32_t offset = 0;
	while (offset < length) {
		uint32_t addr = address + offset;
		uint32_t size = std::min<uint32_t>(length - offset, 0x1000 - (addr & 0xFFF));
		uint32_t phys = addr;
		if (virt && !getInterface()->translate(&phys)) {
			Sys::out->write("Address translation failed at 0x%08X.\n", addr);
			return false;
		}
		if (isHardware(phys) || isHardware(phys + size - 1)) {
			Sys::out->write("0x%08X is a hardware register range, use read/write with 2 or 4 bytes.\n", phys);
			return false;
		}
		ranges->push_back(std::make_pair(phys, size));
		offset += size;
	}
	return true;
}

void Debugger::write(ArgParser *args) {
	// write virt/phys <address> <hex bytes>, e.g. write phys 0x10000000 DEADBEEF
	std::string mode;
	uint32_t address;
	if (!args->string(&mode)) return;
	if (!args->integer(&address)) return;
	if (!args->check()) return;

	std::string hex;
	while (!args->eof()) {
		std::string part;
		args->string(&part);
		hex += part;
	}

	if (mode != "phys" && mode != "virt") {
		Sys::out->write("Please specify either 'phys' or 'virt'.\n");
		return;
	}
	if (isDSP()) {
		Sys::out->write("Not supported for the DSP.\n");
		return;
	}

	std::vector<uint8_t> data;
	if (!parseHex(hex, &data)) {
		Sys::out->write("Invalid hex bytes.\n");
		return;
	}

	bool virt = mode == "virt";
	uint32_t phys = address;
	if (virt && !getInterface()->translate(&phys)) {
		Sys::out->write("Address translation failed.\n");
		return;
	}

	if (isHardware(phys)) {
		// Hardware registers: one 16 or 32 bit write
		if (data.size() != 2 && data.size() != 4) {
			Sys::out->write("Hardware registers can only be written with 2 or 4 bytes.\n");
			return;
		}
		physmem->write(phys, data.data(), data.size());
		Sys::out->write("Wrote %i bytes to hardware register 0x%08X.\n", data.size(), phys);
		return;
	}

	std::vector<std::pair<uint32_t, uint32_t>> ranges;
	if (!translateRange(virt, address, data.size(), &ranges)) return;

	uint32_t offset = 0;
	for (auto &range : ranges) {
		physmem->write(range.first, data.data() + offset, range.second);
		offset += range.second;
	}
	Sys::out->write("Wrote %i bytes to %s address 0x%08X.\n", data.size(), virt ? "virtual" : "physical", address);
}

void Debugger::setreg(ArgParser *args) {
	std::string name;
	uint32_t value;
	if (!args->string(&name)) return;
	if (!args->integer(&value)) return;
	if (!args->finish()) return;

	if (getInterface()->setRegister(name, value)) {
		Sys::out->write("%s = 0x%08X\n", name, value);
	}
	else {
		Sys::out->write("Unknown register: %s\n", name);
	}
}

void Debugger::dump(ArgParser *args) {
	// dump phys/virt <address> <length> <file>
	std::string mode, filename;
	uint32_t address, length;
	if (!args->string(&mode)) return;
	if (!args->integer(&address)) return;
	if (!args->integer(&length)) return;
	if (!args->string(&filename)) return;
	if (!args->finish()) return;

	if (mode != "phys" && mode != "virt") {
		Sys::out->write("Please specify either 'phys' or 'virt'.\n");
		return;
	}
	if (isDSP()) {
		Sys::out->write("Not supported for the DSP.\n");
		return;
	}
	if (!length || address + length - 1 < address) {
		Sys::out->write("Invalid length.\n");
		return;
	}

	std::vector<std::pair<uint32_t, uint32_t>> ranges;
	if (!translateRange(mode == "virt", address, length, &ranges)) return;

	FILE *file = fopen(filename.c_str(), "wb");
	if (!file) {
		Sys::out->write("Failed to open %s.\n", filename);
		return;
	}
	std::vector<uint8_t> buffer;
	for (auto &range : ranges) {
		buffer.resize(range.second);
		physmem->read(range.first, buffer.data(), range.second);
		fwrite(buffer.data(), 1, range.second, file);
	}
	bool ok = !ferror(file);
	fclose(file);

	if (ok) Sys::out->write("Dumped 0x%X bytes from %s address 0x%08X to %s.\n", length, mode, address, filename);
	else Sys::out->write("Failed to write %s.\n", filename);
}

void Debugger::load(ArgParser *args) {
	// load phys/virt <address> <file>
	std::string mode, filename;
	uint32_t address;
	if (!args->string(&mode)) return;
	if (!args->integer(&address)) return;
	if (!args->string(&filename)) return;
	if (!args->finish()) return;

	if (mode != "phys" && mode != "virt") {
		Sys::out->write("Please specify either 'phys' or 'virt'.\n");
		return;
	}
	if (isDSP()) {
		Sys::out->write("Not supported for the DSP.\n");
		return;
	}

	std::ifstream file(filename, std::ios::binary);
	if (!file) {
		Sys::out->write("Failed to open %s.\n", filename);
		return;
	}
	std::vector<uint8_t> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
	if (data.empty() || address + data.size() - 1 < address) {
		Sys::out->write("The file is empty or does not fit.\n");
		return;
	}

	std::vector<std::pair<uint32_t, uint32_t>> ranges;
	if (!translateRange(mode == "virt", address, data.size(), &ranges)) return;

	uint32_t offset = 0;
	for (auto &range : ranges) {
		physmem->write(range.first, data.data() + offset, range.second);
		offset += range.second;
	}
	Sys::out->write("Loaded 0x%X bytes from %s to %s address 0x%08X.\n", data.size(), filename, mode, address);
}

void Debugger::reset(ArgParser *args) {
	if (!args->finish()) return;
	emulator->reset();
}

void Debugger::restart(ArgParser *args) {
	if (!args->finish()) return;
	emulator->reset();
	debugging = false;
}

#if STATS
void Debugger::stats(ArgParser *args) {
	if (!args->finish()) return;
	
	arm->printStats();
	for (int i = 0; i < 3; i++) {
		ppc[i]->printStats();
	}
	dsp->printStats();
}
#endif

#if METRICS
void Debugger::metrics(ArgParser *args) {
	std::string name;
	std::string mode;
	if (!args->string(&name)) return;
	if (!args->string(&mode)) return;
	if (!args->finish()) return;
	
	PPCMetrics::PrintMode pmode;
	if (mode == "category") pmode = PPCMetrics::CATEGORY;
	else if (mode == "frequency") pmode = PPCMetrics::FREQUENCY;
	else {
		Sys::out->write("Please provide a valid sort order.\n");
		return;
	}
	
	if (name == "ppc0") ppccpu[0]->metrics.print(pmode);
	else if (name == "ppc1") ppccpu[1]->metrics.print(pmode);
	else if (name == "ppc2") ppccpu[2]->metrics.print(pmode);
	else {
		Sys::out->write("Please provide a valid processor name.\n");
	}
}

void Debugger::syscalls(ArgParser *args) {
	std::string name;
	if (!args->string(&name)) return;
	if (!args->finish()) return;
	
	if (name == "ppc0") printSyscalls(0);
	else if (name == "ppc1") printSyscalls(1);
	else if (name == "ppc2") printSyscalls(2);
	else {
		Sys::out->write("Please provide a valid processor name.\n");
	}
}

bool compareFreq(std::pair<uint32_t, uint64_t> a, std::pair<uint32_t, uint64_t> b) {
	return a.second > b.second || (a.second == b.second && a.first < b.first);
}

void Debugger::printSyscalls(int core) {
	const std::map<uint32_t, uint64_t> &syscalls = ppccpu[core]->core.syscallIds;
	std::vector<std::pair<uint32_t, uint64_t>> list(syscalls.begin(), syscalls.end());
	std::sort(list.begin(), list.end(), compareFreq);
	
	uint64_t total = 0;
	for (std::pair<uint32_t, uint64_t> pair : list) {
		total += pair.second;
	}
	
	Sys::out->write("Syscalls executed: %i\n", total);
	Sys::out->write("\n");
	
	Sys::out->write("Sorted by frequency:\n");
	for (std::pair<uint32_t, uint64_t> instr : list) {
		Sys::out->write(
			"    0x%04X: %6i (%2i%%)\n", instr.first,
			instr.second, percentage(instr.second, total)
		);
	}
}
#endif

#if BREAKPOINTS
void Debugger::breakp(ArgParser *args) {
	std::string command;
	if (!args->string(&command)) return;
	
	DebugInterface *interface = getInterface();
	Processor *cpu = interface->getProcessor();
	if (command == "list") {
		if (!args->finish()) return;
		
		std::vector<uint32_t> breakpoints = cpu->breakpoints;
		std::sort(breakpoints.begin(), breakpoints.end());
		
		if (breakpoints.size() == 0) {
			Sys::out->write("No breakpoints are installed.\n");
		}
		else {
			if (breakpoints.size() == 1) {
				Sys::out->write("1 breakpoint:\n");
			}
			else {
				Sys::out->write("%i breakpoints:\n", breakpoints.size());
			}
			for (uint32_t bp : breakpoints) {
				std::string format = StringUtils::format("    0x%s\n", interface->format());
				Sys::out->write(format, bp);
			}
		}
	}
	else if (command == "clear") {
		if (!args->finish()) return;
		
		if (isPPC()) {
			for (int i = 0; i < 3; i++) {
				ppc[i]->getProcessor()->breakpoints.clear();
			}
		}
		else {
			cpu->breakpoints.clear();
		}
	}
	else if (command == "add" || command == "del") {
		uint32_t address;
		if (!args->integer(&address)) return;
		if (!args->finish()) return;
		
		bool exists = cpu->isBreakpoint(address);
		if (command == "add") {
			if (exists) {
				Sys::out->write("Breakpoint at 0x%X already exists.\n", address);
			}
			else {
				Sys::out->write("Added breakpoint at 0x%X.\n", address);
				if (isPPC()) {
					for (int i = 0; i < 3; i++) {
						ppc[i]->getProcessor()->addBreakpoint(address);
					}
				}
				else {
					cpu->addBreakpoint(address);
				}
			}
		}
		else {
			if (!exists) {
				Sys::out->write("Breakpoint at 0x%X does not exists.\n", address);
			}
			else {
				Sys::out->write("Removed breakpoint at 0x%X.\n", address);
				if (isPPC()) {
					for (int i = 0; i < 3; i++) {
						ppc[i]->getProcessor()->removeBreakpoint(address);
					}
				}
				else {
					cpu->removeBreakpoint(address);
				}
			}
		}
	}
	else {
		Sys::out->write("Unknown breakpoint command: %s\n", command);
	}
}
#endif

#if WATCHPOINTS
void Debugger::watch(ArgParser *args) {
	std::string command;
	if (!args->string(&command)) return;
	
	DebugInterface *interface = getInterface();
	Processor *cpu = interface->getProcessor();
	if (command == "list") {
		if (!args->finish()) return;
		
		size_t total = 0;
		for (int i = 0; i < 4; i++) {
			total += cpu->watchpoints[i / 2][i % 2].size();
		}
		
		if (total == 0) {
			Sys::out->write("No watchpoints are installed.\n");
		}
		else {
			if (total == 1) {
				Sys::out->write("1 watchpoint:\n");
			}
			else {
				Sys::out->write("%i watchpoints:\n", total);
			}
			
			for (int virt = 0; virt < 2; virt++) {
				for (int write = 0; write < 2; write++) {
					for (uint32_t wp : cpu->watchpoints[write][virt]) {
						std::string format = StringUtils::format("    0x%s (%%s, %%s)\n", interface->format());
						Sys::out->write(
							format, wp,
							virt ? "virtual" : "physical",
							write ? "write" : "read"
						);
					}
				}
			}
		}
	}
	else if (command == "clear") {
		if (!args->finish()) return;
		
		for (int i = 0; i < 4; i++) {
			cpu->watchpoints[i / 2][i % 2].clear();
		}
		physmem->clearDeviceWatches();
	}
	else if (command == "add" || command == "del") {
		std::string mode, type;
		uint32_t address;
		
		if (!args->string(&mode)) return;
		if (!args->string(&type)) return;
		if (!args->integer(&address)) return;
		if (!args->finish()) return;
		
		if (mode != "phys" && mode != "virt") {
			Sys::out->write("Please specify either 'phys' or 'virt'.\n");
			return;
		}
		
		if (type != "read" && type != "write") {
			Sys::out->write("Please specify either 'read' or 'write'.\n");
			return;
		}
		
		bool write = type == "write";
		bool virt = mode == "virt";
		
		if (virt && isDSP()) {
			Sys::out->write("DSP does not have virtual memory.\n");
			return;
		}
		
		mode = virt ? "virtual" : "physical";
		
		bool exists = cpu->isWatchpoint(write, virt, address, 1);
		if (command == "add") {
			if (exists) {
				Sys::out->write("Watchpoint (%s) at %s address 0x%X already exists.\n", type, mode, address);
			}
			else {
				Sys::out->write("Added watchpoint (%s) at %s address 0x%X.\n", type, mode, address);
				cpu->addWatchpoint(write, virt, address);
				if (write && !virt && !isDSP()) {
					// Also catch writes by devices (GPU, DMA, IPC, ...)
					physmem->addDeviceWatch(address);
					Sys::out->write("Device writes to physical address 0x%X are watched too.\n", address);
				}
			}
		}
		else {
			// Device watches are global, so they are removed even if the
			// selected processor has no matching CPU watchpoint (e.g. after
			// a stop switched the selected processor).
			bool device = write && !virt && !isDSP() && physmem->removeDeviceWatch(address);
			if (exists) {
				Sys::out->write("Removed watchpoint (%s) at %s address 0x%X.\n", type, mode, address);
				cpu->removeWatchpoint(write, virt, address);
			}
			if (device) {
				Sys::out->write("Removed device write watch at physical address 0x%X.\n", address);
			}
			if (!exists && !device) {
				Sys::out->write("Watchpoint (%s) at %s address 0x%X does not exists.\n", type, mode, address);
			}
		}
	}
	else {
		Sys::out->write("Unknown watchpoint command: %s\n", command);
	}
}
#endif

void Debugger::state(ArgParser *args) {
	if (!args->eof()) {
		std::string param;
		if (!args->string(&param)) return;
		if (!args->finish()) return;
		
		if (param != "full") {
			Sys::out->write("Invalid argument.\n");
			return;
		}
		
		getInterface()->printStateDetailed();
	}
	else {
		getInterface()->printState();
	}
}

void Debugger::print(ArgParser *args) {
	uint32_t value;
	if (!args->integer(&value)) return;
	if (!args->finish()) return;
	
	Sys::out->write("0x%X (%i)\n", value, value);
}

void Debugger::trace(ArgParser *args) {
	if (!args->finish()) return;
	getInterface()->printStackTrace();
}

#if BREAKPOINTS
void Debugger::armtrap(ArgParser *args) {
	ARMProcessor *cpu = &emulator->arm;
	std::string first;
	if (!args->string(&first)) return;
	if (first == "off") {
		if (!args->finish()) return;
		cpu->trapEnabled = false;
		Sys::out->write("ARM trap disabled.\n");
		return;
	}

	ArgParser parser(arm->getContext(), {"armtrap", first});
	uint32_t start, end;
	if (!parser.integer(&start)) return;
	if (!args->integer(&end)) return;
	if (!args->finish()) return;

	cpu->trapStart = start;
	cpu->trapEnd = end;
	cpu->trapEnabled = true;
	Sys::out->write("ARM trap set: [0x%08X, 0x%08X)\n", start, end);
}
#endif

#if HISTORY
void Debugger::armhistory(ArgParser *args) {
	uint32_t count = 64;
	if (!args->eof() && !args->integer(&count)) return;
	if (!args->finish()) return;

	ARMProcessor *cpu = &emulator->arm;
	if (count > ARMProcessor::HISTORY_SIZE) count = ARMProcessor::HISTORY_SIZE;

	for (uint32_t i = 0; i < count; i++) {
		uint32_t index = (cpu->historyPos + ARMProcessor::HISTORY_SIZE - count + i) % ARMProcessor::HISTORY_SIZE;
		uint32_t pc = cpu->historyPC[index];
		uint32_t cpsr = cpu->historyCPSR[index];
		Sys::out->write(
			"%4i: %08X %s cpsr=%08X\n", (int)(count - i), pc & ~1u, (pc & 1) ? "T" : "A", cpsr
		);
	}
}
#endif

void Debugger::read(ArgParser *args) {
	std::string mode;
	uint32_t address, length;
	if (!args->string(&mode)) return;
	if (!args->integer(&address)) return;
	if (!args->integer(&length)) return;
	if (!args->finish()) return;
	
	if (mode != "phys" && mode != "virt" && mode != "code" && mode != "data") {
		Sys::out->write("Please specify either 'phys', 'virt', 'code' or 'data'.\n");
		return;
	}
	
	Buffer data;
	if (mode == "code" || mode == "data") {
		data = dsp->read(address, length, mode == "code");
	}
	else {
		DebugInterface *interface = getInterface();
		if (mode == "virt") {
			if (!interface->translate(&address)) {
				Sys::out->write("Address translation failed.\n");
				return;
			}
		}
		
		if (address + length < address) {
			length = ~address + 1;
		}
		
		data = physmem->read(address, length);
	}
	
	Sys::out->write("%s\n", data.hexstring());
	
	if (mode == "phys" || mode == "virt") {
		std::string text = data.tostring();
		for (int i = 0; i < text.size(); i++) {
			if (!StringUtils::is_printable(text[i])) {
				text[i] = ' ';
			}
		}
		Sys::out->write("\n%s\n", text);
	}
}

void Debugger::translate(ArgParser *args) {
	uint32_t addr;
	if (!args->integer(&addr)) return;
	if (!args->finish()) return;
	
	if (getInterface()->translate(&addr)) {
		std::string format = StringUtils::format("0x%s\n", getInterface()->format());
		Sys::out->write(format, addr);
	}
	else {
		Sys::out->write("Address translation failed.\n");
	}
}

void Debugger::memmap(ArgParser *args) {
	if (!args->finish()) return;
	getInterface()->printMemoryMap();
}

// The module list is the same for all PPC cores: use the selected PPC core,
// otherwise the first PPC core with the MMU on (PPC1 if none).
Ref<PPCDebugger> Debugger::modulePPC() {
	if (isPPC()) return ppc[core - 1];
	for (int i = 0; i < 3; i++) {
		if (ppc[i]->getProcessor()->isEnabled() && (emulator->ppc[i].core.msr & 0x10)) return ppc[i];
	}
	return ppc[1];
}

void Debugger::modules(ArgParser *args) {
	if (!args->finish()) return;
	modulePPC()->printModules();
}

void Debugger::module(ArgParser *args) {
	std::string name;
	if (!args->string(&name)) return;
	if (!args->finish()) return;
	modulePPC()->printModuleDetails(name);
}

void Debugger::threads(ArgParser *args) {
	if (!args->finish()) return;
	getInterface()->printThreads();
}

void Debugger::thread(ArgParser *args) {
	uint32_t tid;
	if (!args->integer(&tid)) return;
	if (!args->finish()) return;
	getInterface()->printThreadDetails(tid);
}

void Debugger::queues(ArgParser *args) {
	if (!args->finish()) return;
	arm->printMessageQueues();
}

void Debugger::queue(ArgParser *args) {
	uint32_t id;
	if (!args->integer(&id)) return;
	if (!args->finish()) return;
	arm->printMessageQueueDetails(id);
}

void Debugger::devices(ArgParser *args) {
	if (!args->finish()) return;
	arm->printDevices();
}

void Debugger::ipc(ArgParser *args) {
	if (!args->finish()) return;
	
	for (int i = 0; i < 3; i++) {
		if (i != 0) {
			Sys::out->write("\n");
		}
		ppc[i]->printIPC();
	}
}

void Debugger::screenshot(ArgParser *args) {
	std::string screen, path;
	if (!args->string(&screen)) return;
	if (!args->string(&path)) return;
	if (!args->finish()) return;

	if (screen != "tv" && screen != "drc") {
		Sys::out->write("Screen must be tv or drc.\n");
		return;
	}

	std::string message;
	scanout.screenshot(screen == "tv" ? 0 : 1, path, &message);
	Sys::out->write("%s\n", message);
}

void Debugger::drawlog(ArgParser *args) {
	uint32_t count;
	if (!args->integer(&count)) return;
	if (!args->finish()) return;

	emulator->hardware.gpu.log_draws(count);
	Sys::out->write("Logging the next %i draws.\n", count);
}

struct PadButton {
	const char *name;
	uint32_t mask;
};

// Bits of VPADStatus.hold
static const PadButton pad_buttons[] = {
	{"a", 0x8000}, {"b", 0x4000}, {"x", 0x2000}, {"y", 0x1000},
	{"left", 0x800}, {"right", 0x400}, {"up", 0x200}, {"down", 0x100},
	{"zl", 0x80}, {"zr", 0x40}, {"l", 0x20}, {"r", 0x10},
	{"plus", 0x8}, {"minus", 0x4}, {"home", 0x2},
	{"rstick", 0x10000}, {"lstick", 0x20000}, {"tv", 0x40000}
};

static bool parse_pad_buttons(ArgParser *args, uint32_t *buttons) {
	*buttons = 0;
	if (!args->check()) return false;
	while (!args->eof()) {
		std::string name;
		args->string(&name);
		uint32_t mask = 0;
		for (const PadButton &button : pad_buttons) {
			if (name == button.name || name == "all") mask |= button.mask;
		}
		if (!mask) {
			Sys::out->write("Unknown button: %s\n", name);
			return false;
		}
		*buttons |= mask;
	}
	return true;
}

static bool parse_float(ArgParser *args, float *value) {
	std::string text;
	if (!args->string(&text)) return false;

	char *end;
	*value = strtof(text.c_str(), &end);
	if (text.empty() || *end) {
		Sys::out->write("Invalid number: %s\n", text);
		return false;
	}
	return true;
}

void Debugger::pad(ArgParser *args) {
	DRHDevice *drh = &emulator->hardware.drh;
	DRCInput input = drh->input();

	if (args->eof()) {
		std::string held;
		for (const PadButton &button : pad_buttons) {
			if (input.buttons & button.mask) {
				held += " " + std::string(button.name);
			}
		}
		Sys::out->write("buttons:%s\n", held.empty() ? std::string(" none") : held);
		Sys::out->write("left stick: %f %f\n", input.sticks[0], input.sticks[1]);
		Sys::out->write("right stick: %f %f\n", input.sticks[2], input.sticks[3]);
		if (input.touch) Sys::out->write("touch: %f %f\n", input.touch_x, input.touch_y);
		else Sys::out->write("touch: none\n");
		return;
	}

	std::string action;
	args->string(&action);
	if (action == "press" || action == "hold" || action == "release") {
		uint32_t buttons;
		if (!parse_pad_buttons(args, &buttons)) return;

		if (action == "press") drh->press(buttons);
		else if (action == "hold") input.buttons |= buttons;
		else input.buttons &= ~buttons;
	}
	else if (action == "stick") {
		std::string stick;
		float x, y;
		if (!args->string(&stick)) return;
		if (!parse_float(args, &x)) return;
		if (!parse_float(args, &y)) return;
		if (!args->finish()) return;

		if (stick != "l" && stick != "r") {
			Sys::out->write("Stick must be l or r.\n");
			return;
		}
		int index = stick == "l" ? 0 : 2;
		input.sticks[index] = x;
		input.sticks[index + 1] = y;
	}
	else if (action == "touch") {
		if (args->eof()) input.touch = false;
		else {
			float x, y;
			if (!parse_float(args, &x)) return;
			if (!parse_float(args, &y)) return;
			if (!args->finish()) return;
			input.touch = true;
			input.touch_x = x;
			input.touch_y = y;
		}
	}
	else {
		Sys::out->write("Unknown pad command: %s\n", action);
		return;
	}
	drh->set_input(input);
}

void Debugger::button(ArgParser *args) {
	std::string name;
	if (!args->string(&name)) return;
	if (!args->finish()) return;

	SMCController *smc = &emulator->hardware.latte.smc;
	if (name == "power") smc->press_button(SMCController::EVENT_POWER);
	else if (name == "eject") smc->press_button(SMCController::EVENT_EJECT);
	else {
		Sys::out->write("Unknown button: %s (power or eject)\n", name);
		return;
	}
	Sys::out->write("Pressed %s.\n", name);
}

void Debugger::hardware(ArgParser *args) {
	if (!args->finish()) return;
	Sys::out->write("PI_CPU0_INTMR = 0x%08X\n", physmem->read<uint32_t>(0xC000078));
	Sys::out->write("PI_CPU0_INTSR = 0x%08X\n", physmem->read<uint32_t>(0xC00007C)); 
	Sys::out->write("PI_CPU1_INTMR = 0x%08X\n", physmem->read<uint32_t>(0xC000080));
	Sys::out->write("PI_CPU1_INTSR = 0x%08X\n", physmem->read<uint32_t>(0xC000084));
	Sys::out->write("PI_CPU2_INTMR = 0x%08X\n", physmem->read<uint32_t>(0xC000088));
	Sys::out->write("PI_CPU2_INTSR = 0x%08X\n", physmem->read<uint32_t>(0xC00008C));
	Sys::out->write("\n");
	Sys::out->write("WG_CPU0_BASE = 0x%08X\n", physmem->read<uint32_t>(0xC000040));
	Sys::out->write("WG_CPU0_TOP = 0x%08X\n", physmem->read<uint32_t>(0xC000044));
	Sys::out->write("WG_CPU0_PTR = 0x%08X\n", physmem->read<uint32_t>(0xC000048));
	Sys::out->write("WG_CPU0_THRESHOLD = 0x%08X\n", physmem->read<uint32_t>(0xC00004C));
	Sys::out->write("WG_CPU1_BASE = 0x%08X\n", physmem->read<uint32_t>(0xC000050));
	Sys::out->write("WG_CPU1_TOP = 0x%08X\n", physmem->read<uint32_t>(0xC000054));
	Sys::out->write("WG_CPU1_PTR = 0x%08X\n", physmem->read<uint32_t>(0xC000058));
	Sys::out->write("WG_CPU1_THRESHOLD = 0x%08X\n", physmem->read<uint32_t>(0xC00005C));
	Sys::out->write("WG_CPU2_BASE = 0x%08X\n", physmem->read<uint32_t>(0xC000060));
	Sys::out->write("WG_CPU2_TOP = 0x%08X\n", physmem->read<uint32_t>(0xC000064));
	Sys::out->write("WG_CPU2_PTR = 0x%08X\n", physmem->read<uint32_t>(0xC000068));
	Sys::out->write("WG_CPU2_THRESHOLD = 0x%08X\n", physmem->read<uint32_t>(0xC00006C));
	Sys::out->write("\n");
	Sys::out->write("LT_ARM_INTMR_ALL = 0x%08X\n", physmem->read<uint32_t>(0xD000478));
	Sys::out->write("LT_ARM_INTSR_ALL = 0x%08X\n", physmem->read<uint32_t>(0xD000470));
	Sys::out->write("LT_ARM_INTMR_LT = 0x%08X\n", physmem->read<uint32_t>(0xD00047C));
	Sys::out->write("LT_ARM_INTSR_LT = 0x%08X\n", physmem->read<uint32_t>(0xD000474));
	Sys::out->write("LT_PPC0_INTMR_ALL = 0x%08X\n", physmem->read<uint32_t>(0xD000448));
	Sys::out->write("LT_PPC0_INTSR_ALL = 0x%08X\n", physmem->read<uint32_t>(0xD000440));
	Sys::out->write("LT_PPC0_INTMR_LT = 0x%08X\n", physmem->read<uint32_t>(0xD00044C));
	Sys::out->write("LT_PPC0_INTSR_LT = 0x%08X\n", physmem->read<uint32_t>(0xD000444));
	Sys::out->write("LT_PPC1_INTMR_ALL = 0x%08X\n", physmem->read<uint32_t>(0xD000458));
	Sys::out->write("LT_PPC1_INTSR_ALL = 0x%08X\n", physmem->read<uint32_t>(0xD000450));
	Sys::out->write("LT_PPC1_INTMR_LT = 0x%08X\n", physmem->read<uint32_t>(0xD00045C));
	Sys::out->write("LT_PPC1_INTSR_LT = 0x%08X\n", physmem->read<uint32_t>(0xD000454));
	Sys::out->write("LT_PPC2_INTMR_ALL = 0x%08X\n", physmem->read<uint32_t>(0xD000468));
	Sys::out->write("LT_PPC2_INTSR_ALL = 0x%08X\n", physmem->read<uint32_t>(0xD000460));
	Sys::out->write("LT_PPC2_INTMR_LT = 0x%08X\n", physmem->read<uint32_t>(0xD00046C));
	Sys::out->write("LT_PPC2_INTSR_LT = 0x%08X\n", physmem->read<uint32_t>(0xD000464));
	Sys::out->write("\n");
	Sys::out->write("IH_RB_BASE = 0x%08X\n", physmem->read<uint32_t>(0xC203E04));
	Sys::out->write("IH_RB_RPTR = 0x%08X\n", physmem->read<uint32_t>(0xC203E08));
	Sys::out->write("IH_RB_WPTR_ADDR_LO = 0x%08X\n", physmem->read<uint32_t>(0xC203E14));
	Sys::out->write("CP_RB_BASE = 0x%08X\n", physmem->read<uint32_t>(0xC20C100));
	Sys::out->write("CP_RB_RPTR_ADDR = 0x%08X\n", physmem->read<uint32_t>(0xC20C10C));
	Sys::out->write("CP_RB_WPTR = 0x%08X\n", physmem->read<uint32_t>(0xC20C114));
	Sys::out->write("DRMDMA_RB_CNTL = 0x%08X\n", physmem->read<uint32_t>(0xC20D000));
	Sys::out->write("DRMDMA_RB_BASE = 0x%08X\n", physmem->read<uint32_t>(0xC20D004));
	Sys::out->write("DRMDMA_RB_RPTR = 0x%08X\n", physmem->read<uint32_t>(0xC20D008));
	Sys::out->write("DRMDMA_RB_WPTR = 0x%08X\n", physmem->read<uint32_t>(0xC20D00C));
	Sys::out->write("SCRATCH_REG0 = 0x%08X\n", physmem->read<uint32_t>(0xC208500));
	Sys::out->write("SCRATCH_REG1 = 0x%08X\n", physmem->read<uint32_t>(0xC208504));
	Sys::out->write("SCRATCH_REG2 = 0x%08X\n", physmem->read<uint32_t>(0xC208508));
	Sys::out->write("SCRATCH_REG3 = 0x%08X\n", physmem->read<uint32_t>(0xC20850C));
	Sys::out->write("SCRATCH_REG4 = 0x%08X\n", physmem->read<uint32_t>(0xC208510));
	Sys::out->write("SCRATCH_REG5 = 0x%08X\n", physmem->read<uint32_t>(0xC208514));
	Sys::out->write("SCRATCH_REG6 = 0x%08X\n", physmem->read<uint32_t>(0xC208518));
	Sys::out->write("SCRATCH_REG7 = 0x%08X\n", physmem->read<uint32_t>(0xC20851C));
	Sys::out->write("SCRATCH_UMSK = 0x%08X\n", physmem->read<uint32_t>(0xC208540));
	Sys::out->write("SCRATCH_ADDR = 0x%08X\n", physmem->read<uint32_t>(0xC208544));
	Sys::out->write("D1CRTC_INTERRUPT_CONTROL = 0x%08X\n", physmem->read<uint32_t>(0xC2060DC));
	Sys::out->write("D1GRPH_ENABLE = 0x%08X\n", physmem->read<uint32_t>(0xC206100));
	Sys::out->write("D1GRPH_CONTROL = 0x%08X\n", physmem->read<uint32_t>(0xC206104));
	Sys::out->write("D1GRPH_PRIMARY_SURFACE_ADDRESS = 0x%08X\n", physmem->read<uint32_t>(0xC206110));
	Sys::out->write("D1GRPH_SECONDARY_SURFACE_ADDRESS = 0x%08X\n", physmem->read<uint32_t>(0xC206118));
	Sys::out->write("D1OVL_ENABLE = 0x%08X\n", physmem->read<uint32_t>(0xC206180));
	Sys::out->write("D1OVL_CONTROL = 0x%08X\n", physmem->read<uint32_t>(0xC206184));
	Sys::out->write("D1OVL_SURFACE_ADDRESS = 0x%08X\n", physmem->read<uint32_t>(0xC206190));
	Sys::out->write("D2CRTC_INTERRUPT_CONTROL = 0x%08X\n", physmem->read<uint32_t>(0xC2068DC));
	Sys::out->write("D2GRPH_ENABLE = 0x%08X\n", physmem->read<uint32_t>(0xC206900));
	Sys::out->write("D2GRPH_CONTROL = 0x%08X\n", physmem->read<uint32_t>(0xC206904));
	Sys::out->write("D2GRPH_PRIMARY_SURFACE_ADDRESS = 0x%08X\n", physmem->read<uint32_t>(0xC206910));
	Sys::out->write("D2GRPH_SECONDARY_SURFACE_ADDRESS = 0x%08X\n", physmem->read<uint32_t>(0xC206918));
	Sys::out->write("D2OVL_ENABLE = 0x%08X\n", physmem->read<uint32_t>(0xC206980));
	Sys::out->write("D2OVL_CONTROL = 0x%08X\n", physmem->read<uint32_t>(0xC206984));
	Sys::out->write("D2OVL_SURFACE_ADDRESS = 0x%08X\n", physmem->read<uint32_t>(0xC206990));
}

void Debugger::volumes(ArgParser *args) {
	if (!args->finish()) return;
	arm->printVolumes();
}

void Debugger::fileclients(ArgParser *args) {
	if (!args->finish()) return;
	arm->printFileClients();
}

void Debugger::slccache(ArgParser *args) {
	if (!args->finish()) return;
	arm->printSlcCacheState();
}
