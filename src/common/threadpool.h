#pragma once

#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include <cstdint>


// Threads that wait for a task which all of them run at the same time
class ThreadPool {
public:
	ThreadPool(int threads); // including the calling thread
	~ThreadPool();
	int size() const { return (int)threads.size() + 1; }
	void run(const std::function<void(int)> &task); // task(0) on the calling thread
	// The same for a task that takes its work from a shared counter: does not
	// wait for threads that have not started when the work is done
	void run_shared(const std::function<void(int)> &task);

	// Number of threads for the renderers. The emulator itself keeps four
	// threads busy (ARM and three PowerPC cores).
	static int renderer_threads(int limit);

private:
	void start(const std::function<void(int)> &task, bool shared);
	void loop(int index);

	std::vector<std::thread> threads;
	std::mutex mutex;
	std::condition_variable start_cond;
	std::condition_variable done_cond;
	const std::function<void(int)> *task;
	uint64_t generation;
	int pending; // threads that work on the task
	bool shared;
	bool stop;
};
