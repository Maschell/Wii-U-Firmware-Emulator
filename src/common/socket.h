#pragma once

#include <cstddef>


// Minimal TCP sockets for local tools (the debug server). The differences
// between POSIX sockets and Winsock are handled in socket.cpp. A socket is an
// int; -1 means failure.
namespace Socket {
	// Listens on 127.0.0.1:<port> (one pending connection)
	int listen(int port);
	int accept(int fd);

	// Return the number of bytes, 0 when the peer closed, -1 on error
	int recv(int fd, void *data, size_t size);
	int send(int fd, const void *data, size_t size);

	// Wakes up a thread that is blocked in accept/recv on the socket
	void shutdown(int fd);
	void close(int fd);
}
