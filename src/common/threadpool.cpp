#include "common/threadpool.h"

#include <algorithm>


ThreadPool::ThreadPool(int count) {
	task = nullptr;
	generation = 0;
	pending = 0;
	shared = false;
	stop = false;
	for (int i = 1; i < count; i++) {
		threads.emplace_back(&ThreadPool::loop, this, i);
	}
}

ThreadPool::~ThreadPool() {
	{
		std::lock_guard<std::mutex> lock(mutex);
		stop = true;
	}
	start_cond.notify_all();
	for (std::thread &thread : threads) thread.join();
}

void ThreadPool::run(const std::function<void(int)> &task) {
	start(task, false);
}

void ThreadPool::run_shared(const std::function<void(int)> &task) {
	start(task, true);
}

void ThreadPool::start(const std::function<void(int)> &task, bool shared) {
	{
		std::lock_guard<std::mutex> lock(mutex);
		this->task = &task;
		this->shared = shared;
		pending = shared ? 0 : (int)threads.size();
		generation++;
	}
	start_cond.notify_all();
	task(0);
	std::unique_lock<std::mutex> lock(mutex);
	if (shared) this->task = nullptr; // no work left for threads that wake now
	done_cond.wait(lock, [this] { return pending == 0; });
	this->task = nullptr;
}

void ThreadPool::loop(int index) {
	uint64_t seen = 0;
	while (true) {
		const std::function<void(int)> *current;
		{
			std::unique_lock<std::mutex> lock(mutex);
			start_cond.wait(lock, [&] { return stop || generation != seen; });
			if (stop) return;
			seen = generation;
			current = task;
			if (!current) continue; // too late for a shared task
			if (shared) pending++;
		}
		(*current)(index);
		{
			std::lock_guard<std::mutex> lock(mutex);
			pending--;
		}
		done_cond.notify_one();
	}
}

int ThreadPool::renderer_threads(int limit) {
	int cores = (int)std::thread::hardware_concurrency();
	return std::max(1, std::min(cores - 4, limit));
}
