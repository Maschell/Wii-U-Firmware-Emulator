#include "common/socket.h"

#include <cstring>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#endif


#ifdef _WIN32

// Winsock socket handles fit into an int in practice
static int open_socket() {
	static bool initialized = false;
	if (!initialized) {
		WSADATA data;
		if (WSAStartup(MAKEWORD(2, 2), &data) != 0) return -1;
		initialized = true;
	}
	SOCKET s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	return s == INVALID_SOCKET ? -1 : (int)s;
}

static const int SEND_FLAGS = 0;
static const int SHUTDOWN_BOTH = SD_BOTH;

void Socket::close(int fd) {
	closesocket((SOCKET)fd);
}

#else

static int open_socket() {
	return ::socket(AF_INET, SOCK_STREAM, 0);
}

static const int SEND_FLAGS = MSG_NOSIGNAL;
static const int SHUTDOWN_BOTH = SHUT_RDWR;

void Socket::close(int fd) {
	::close(fd);
}

#endif


int Socket::listen(int port) {
	int fd = open_socket();
	if (fd < 0) return -1;

	int one = 1;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));

	sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

	if (bind(fd, (sockaddr *)&addr, sizeof(addr)) < 0 || ::listen(fd, 1) < 0) {
		close(fd);
		return -1;
	}
	return fd;
}

int Socket::accept(int fd) {
	return (int)::accept(fd, nullptr, nullptr);
}

int Socket::recv(int fd, void *data, size_t size) {
	return ::recv(fd, (char *)data, size, 0);
}

int Socket::send(int fd, const void *data, size_t size) {
	return ::send(fd, (const char *)data, size, SEND_FLAGS);
}

void Socket::shutdown(int fd) {
	::shutdown(fd, SHUTDOWN_BOTH);
}
