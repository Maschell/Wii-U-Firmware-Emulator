#include "debugger/debugserver.h"

#include "common/sys.h"
#include "common/stringutils.h"
#include "common/socket.h"

#include <cstring>
#include <cstdlib>


// Set by SIGINT in emulator.cpp; makes the run loop break into the debugger.
extern bool keyboard_interrupt;


TeeOutput::TeeOutput(Ref<OutputTextStream> out, std::string *capture) {
	this->out = out;
	this->capture = capture;
}

void TeeOutput::write(std::string str) {
	out->write(str);
	*capture += str;
}


DebugServer::DebugServer(int port) {
	this->port = port;
	listenfd = -1;
	clientfd = -1;
	stopping = false;
	paused = false;
	sequence = 0;
	replied = 0;
}

DebugServer::~DebugServer() {
	stopping = true;
	if (listenfd >= 0) {
		Socket::shutdown(listenfd);
		Socket::close(listenfd);
	}
	int fd = clientfd.exchange(-1);
	if (fd >= 0) {
		Socket::shutdown(fd);
	}
	cond.notify_all();
	if (thread.joinable()) {
		thread.join();
	}
}

bool DebugServer::start() {
	listenfd = Socket::listen(port);
	if (listenfd < 0) return false;

	thread = std::thread(&DebugServer::acceptLoop, this);
	return true;
}

void DebugServer::acceptLoop() {
	while (!stopping) {
		int fd = Socket::accept(listenfd);
		if (fd < 0) {
			if (stopping) break;
			continue;
		}
		handleClient(fd);
	}
}

void DebugServer::handleClient(int fd) {
	{
		std::lock_guard<std::mutex> guard(mutex);
		queue.clear();
		sequence = 0;
		replied = 0;
		clientfd = fd;
	}
	sendRaw(StringUtils::format("@@@ hello %s\n", paused ? "paused" : "running"));

	std::string buffer;
	char data[1024];
	while (!stopping) {
		int size = Socket::recv(fd, data, sizeof(data));
		if (size <= 0) break;

		buffer.append(data, size);

		size_t pos;
		while ((pos = buffer.find('\n')) != std::string::npos) {
			std::string line = buffer.substr(0, pos);
			buffer.erase(0, pos + 1);
			if (!line.empty() && line.back() == '\r') line.pop_back();
			if (line.empty()) continue;

			std::unique_lock<std::mutex> lock(mutex);
			sequence++;
			if (!paused) {
				if (line == "pause") {
					queue.push_back(line);
					keyboard_interrupt = true;
					cond.notify_all();
				}
				else if (queue.empty() && replied + 1 == sequence) {
					// Nothing is pending: answer right away.
					replied++;
					lock.unlock();
					sendRaw(StringUtils::format(
						"error: emulator is running, send 'pause' first\n@@@ done %i\n", sequence
					));
				}
				else {
					// Answered in order after the pending commands.
					queue.push_back(line);
				}
			}
			else {
				queue.push_back(line);
				cond.notify_all();
			}
		}
	}

	std::lock_guard<std::mutex> guard(mutex);
	clientfd = -1;
	Socket::close(fd);
	queue.clear();
}

bool DebugServer::pop(std::string *line) {
	std::unique_lock<std::mutex> lock(mutex);
	cond.wait(lock, [this] { return !queue.empty() || stopping; });
	if (stopping) return false;
	*line = queue.front();
	queue.pop_front();
	return true;
}

void DebugServer::reply(const std::string &output) {
	uint32_t number;
	{
		std::lock_guard<std::mutex> guard(mutex);
		if (clientfd < 0) return;
		number = ++replied;
	}
	std::string text = output;
	if (!text.empty() && text.back() != '\n') text += '\n';
	sendRaw(text + StringUtils::format("@@@ done %i\n", number));
}

void DebugServer::setPaused(bool paused) {
	std::lock_guard<std::mutex> guard(mutex);
	this->paused = paused;
	if (paused) cond.notify_all();
}

bool DebugServer::hasClient() {
	return clientfd >= 0;
}

void DebugServer::sendRaw(const std::string &data) {
	int fd = clientfd;
	if (fd < 0) return;
	size_t offset = 0;
	while (offset < data.size()) {
		int sent = Socket::send(fd, data.data() + offset, data.size() - offset);
		if (sent <= 0) return;
		offset += sent;
	}
}

void DebugServer::event(const std::string &line) {
	std::string text = line;
	if (text.empty() || text.back() != '\n') text += '\n';
	sendRaw(text);
}
