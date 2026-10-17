#include "control.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <thread>

#ifdef _WIN32
#	define WIN32_LEAN_AND_MEAN
#	include <winsock2.h>
#	include <ws2tcpip.h>
using Socket = SOCKET;
static void closeSocket(Socket s)
{
	closesocket(s);
}
#else
#	include <arpa/inet.h>
#	include <netinet/in.h>
#	include <sys/select.h>
#	include <sys/socket.h>
#	include <unistd.h>
using Socket = int;
constexpr Socket INVALID_SOCKET = -1;
static void closeSocket(Socket s)
{
	close(s);
}
#endif

static Socket s_listen = INVALID_SOCKET;
static std::atomic<Socket> s_client{INVALID_SOCKET};
static std::thread s_thread;
static std::atomic<bool> s_stop{false};
static std::mutex s_mutex;
static std::deque<std::string> s_queue; // lines from the client, oldest first

// Accepts a client, reads its lines into the queue until it goes, then waits for the next. select() with a timeout,
// so controlShutdown can stop it.
static void serve()
{
	std::string pending;
	while (!s_stop) {
		fd_set read;
		FD_ZERO(&read);
		const Socket client = s_client;
		const Socket watch = client != INVALID_SOCKET ? client : s_listen;
		FD_SET(watch, &read);
		timeval timeout{0, 100000};
		if (select(int(watch) + 1, &read, nullptr, nullptr, &timeout) <= 0)
			continue;
		if (client == INVALID_SOCKET) {
			const Socket accepted = accept(s_listen, nullptr, nullptr);
			if (accepted != INVALID_SOCKET) {
				pending.clear();
				s_client = accepted;
			}
			continue;
		}
		char buffer[4096];
		const int got = int(recv(client, buffer, sizeof buffer, 0));
		if (got <= 0) {
			s_client = INVALID_SOCKET;
			closeSocket(client);
			std::lock_guard lock(s_mutex);
			s_queue.clear();
			continue;
		}
		pending.append(buffer, size_t(got));
		for (size_t end; (end = pending.find('\n')) != std::string::npos;) {
			std::string line = pending.substr(0, end);
			pending.erase(0, end + 1);
			if (!line.empty() && line.back() == '\r')
				line.pop_back();
			std::lock_guard lock(s_mutex);
			s_queue.push_back(std::move(line));
		}
	}
}

bool controlInit()
{
	const char* port = std::getenv("OFFROAD_CONTROL");
	if (!port || std::atoi(port) <= 0)
		return false;
#ifdef _WIN32
	WSADATA wsa;
	if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
		return false;
#endif
	s_listen = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (s_listen == INVALID_SOCKET)
		return false;
	int yes = 1;
	setsockopt(s_listen, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&yes), sizeof yes);
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_port = htons(uint16_t(std::atoi(port)));
	address.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // this machine only
	if (bind(s_listen, reinterpret_cast<sockaddr*>(&address), sizeof address) != 0 || listen(s_listen, 1) != 0) {
		std::fprintf(stderr, "control: can't listen on 127.0.0.1:%s\n", port);
		closeSocket(s_listen);
		s_listen = INVALID_SOCKET;
		return false;
	}
	std::fprintf(stderr, "control: listening on 127.0.0.1:%s\n", port);
	s_stop = false;
	s_thread = std::thread(serve);
	return true;
}

void controlShutdown()
{
	if (s_listen == INVALID_SOCKET)
		return;
	s_stop = true;
	s_thread.join();
	if (s_client != INVALID_SOCKET)
		closeSocket(s_client);
	s_client = INVALID_SOCKET;
	closeSocket(s_listen);
	s_listen = INVALID_SOCKET;
#ifdef _WIN32
	WSACleanup();
#endif
}

bool controlNext(std::string& line)
{
	std::lock_guard lock(s_mutex);
	if (s_queue.empty())
		return false;
	line = std::move(s_queue.front());
	s_queue.pop_front();
	return true;
}

void controlReply(const std::string& text)
{
	const Socket client = s_client;
	if (client == INVALID_SOCKET)
		return;
	const std::string line = text + "\n";
	for (size_t sent = 0; sent < line.size();) {
		const int n = int(send(client, line.data() + sent, int(line.size() - sent), 0));
		if (n <= 0)
			return;
		sent += size_t(n);
	}
}
