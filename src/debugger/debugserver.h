#pragma once

#include "common/outputtextstream.h"
#include "common/refcountedobj.h"

#include <condition_variable>
#include <atomic>
#include <thread>
#include <mutex>
#include <deque>
#include <string>
#include <vector>


// Command line options of the debugger. consume() removes them from argv,
// so the remaining options can be parsed by main().
//   --script <file>     run the debugger commands in <file> first
//   --debug-port <port> accept debugger commands over TCP (127.0.0.1 only)
class DebugOptions {
public:
	static int consume(int argc, const char *argv[]);

	static std::string script;
	static int port;
};


// Writes to two streams, used to capture the output of a command.
class TeeOutput : public OutputTextStream {
public:
	TeeOutput(Ref<OutputTextStream> out, std::string *capture);
	void write(std::string str);

private:
	Ref<OutputTextStream> out;
	std::string *capture;
};


// Line based TCP command server, bound to 127.0.0.1, one client at a time.
//
// Protocol: the client sends one command per line. Every command gets the
// output of the command, followed by the line
//     @@@ done <n>
// where <n> counts the commands of the connection (1, 2, ...). Commands are
// only executed while the emulator is paused. While it runs, only "pause"
// is accepted (it breaks into the debugger, like Ctrl+C); other commands get
// "error: emulator is running, send 'pause' first" right away (or, if earlier
// commands are still open, are executed at the next stop). Every command
// is answered right away; "run" and "continue-until" only start the
// emulator. When the emulator stops (pause, breakpoint, watchpoint,
// "run <n>s" timer), the server sends the line
//     @@@ stopped: Stopped (<reason>): <core> pc=0x<pc>
// to the client. A new client first gets "@@@ hello paused|running".
class DebugServer {
public:
	DebugServer(int port);
	~DebugServer();

	bool start();

	// Blocks until a command line is available. Returns false if the
	// server was stopped.
	bool pop(std::string *line);

	// Completes the oldest open command with the given output.
	void reply(const std::string &output);

	// Called by the debugger when the emulator is paused or resumed.
	void setPaused(bool paused);
	
	// Sends an asynchronous line (e.g. a stop notification) to the client.
	void event(const std::string &line);

	bool hasClient();

private:
	void acceptLoop();
	void handleClient(int fd);
	void sendRaw(const std::string &data);

	int port;
	int listenfd;
	std::atomic<int> clientfd;
	std::atomic<bool> stopping;
	std::atomic<bool> paused;

	std::thread thread;

	std::mutex mutex;
	std::condition_variable cond;
	std::deque<std::string> queue;
	uint32_t sequence; // commands received from the current client
	uint32_t replied;  // commands answered for the current client
};
