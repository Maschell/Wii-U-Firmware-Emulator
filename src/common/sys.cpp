
#include "common/sys.h"
#include "common/outputtextstream.h"
#include "common/inputtextstream.h"

#include <condition_variable>
#include <mutex>
#include <thread>
#include <cstdio>

class StdOut : public OutputTextStream {
public:
	void write(std::string str) {
		fputs(str.c_str(), stdout);
	}
};


// The logger output. A write to stderr redirected into a file costs about
// 0.1 ms on an idle host, up to tens of ms under load, while the device or
// CPU that logs waits; a burst of warnings on the ARM thread then stops the
// clock, the DSP and IOSU. The lines are written by a writer thread instead:
// the caller only appends to a buffer. stderr stays unbuffered, so a killed
// run loses at most the lines the writer has not taken yet.
class StdErr : public OutputTextStream {
public:
	StdErr() {
		stop = false;
		writing = false;
	}

	~StdErr() {
		{
			std::lock_guard<std::mutex> guard(mutex);
			stop = true;
		}
		changed.notify_all();
		if (thread.joinable()) {
			thread.join();
		}
	}

	void write(std::string str) {
		{
			std::lock_guard<std::mutex> guard(mutex);
			// Started on the first line, not during static initialization
			if (!thread.joinable()) {
				thread = std::thread(&StdErr::writerLoop, this);
			}
			pending += str;
		}
		changed.notify_all();
	}

	// Waits until every line written so far is in stderr
	void flush() {
		std::unique_lock<std::mutex> lock(mutex);
		changed.wait(lock, [this] { return pending.empty() && !writing; });
	}

private:
	void writerLoop() {
		std::unique_lock<std::mutex> lock(mutex);
		while (true) {
			changed.wait(lock, [this] { return stop || !pending.empty(); });
			if (pending.empty()) break;

			std::string lines;
			lines.swap(pending);
			writing = true;
			lock.unlock();

			fwrite(lines.data(), 1, lines.size(), stderr);

			lock.lock();
			writing = false;
			changed.notify_all();
		}
	}

	std::mutex mutex;
	std::condition_variable changed;
	std::thread thread;
	std::string pending;
	bool writing;
	bool stop;
};


class StdIn : public InputTextStream {
public:
	char read() {
		return getchar();
	}
};

Ref<OutputTextStream> Sys::out = new StdOut();
Ref<OutputTextStream> Sys::err = new StdErr();
Ref<InputTextStream> Sys::in = new StdIn();
