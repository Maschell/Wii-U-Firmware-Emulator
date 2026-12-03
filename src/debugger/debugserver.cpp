#include "debugger/debugserver.h"

#include "common/sys.h"
#include "common/stringutils.h"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
// Winsock socket handles fit into an int in practice; the server keeps
// them as int like on Linux.
#define SHUT_RDWR SD_BOTH
#define MSG_NOSIGNAL 0
static int close_socket(int fd) { return closesocket((SOCKET)fd); }
static int open_socket() {
	static bool initialized = false;
	if (!initialized) {
		WSADATA data;
		if (WSAStartup(MAKEWORD(2, 2), &data) != 0) return -1;
		initialized = true;
	}
	SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	return s == INVALID_SOCKET ? -1 : (int)s;
}
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
static int close_socket(int fd) { return close(fd); }
static int open_socket() { return socket(AF_INET, SOCK_STREAM, 0); }
#endif

#include <cstring>
#include <cstdlib>


// Set by SIGINT in emulator.cpp; makes the run loop break into the debugger.
extern bool keyboard_interrupt;


std::string DebugOptions::script;
int DebugOptions::port = 0;

int DebugOptions::consume(int argc, const char *argv[]) {
	int out = 1;
	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--script") == 0 && i + 1 < argc) {
			script = argv[++i];
		}
		else if (strcmp(argv[i], "--debug-port") == 0 && i + 1 < argc) {
			port = atoi(argv[++i]);
		}
		else {
			argv[out++] = argv[i];
		}
	}
	argv[out] = nullptr;
	return out;
}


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
		shutdown(listenfd, SHUT_RDWR);
		close_socket(listenfd);
	}
	int fd = clientfd.exchange(-1);
	if (fd >= 0) {
		shutdown(fd, SHUT_RDWR);
	}
	cond.notify_all();
	if (thread.joinable()) {
		thread.join();
	}
}

bool DebugServer::start() {
	listenfd = open_socket();
	if (listenfd < 0) return false;

	int one = 1;
	setsockopt(listenfd, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));

	sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // 127.0.0.1 only

	if (bind(listenfd, (sockaddr *)&addr, sizeof(addr)) < 0 || listen(listenfd, 1) < 0) {
		close_socket(listenfd);
		listenfd = -1;
		return false;
	}

	thread = std::thread(&DebugServer::acceptLoop, this);
	return true;
}

void DebugServer::acceptLoop() {
	while (!stopping) {
		int fd = (int)accept(listenfd, nullptr, nullptr);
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
		ssize_t size = recv(fd, data, sizeof(data), 0);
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
	close_socket(fd);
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
		ssize_t sent = send(fd, data.data() + offset, data.size() - offset, MSG_NOSIGNAL);
		if (sent <= 0) return;
		offset += sent;
	}
}

void DebugServer::event(const std::string &line) {
	std::string text = line;
	if (text.empty() || text.back() != '\n') text += '\n';
	sendRaw(text);
}
