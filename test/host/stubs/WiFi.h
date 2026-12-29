/*
  Network connections of the device for running the firmware logic on a PC: real connections of the PC, only reachable from this PC
*/
#pragma once
#include <Arduino.h>
#include <memory>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#define SIMULATED_SEND_BUFFER 11680    // like the network library of the device (TCP_SND_BUF)

#include "lwip/tcpbase.h"

class WiFiClient {
  struct Socket {
    int fd;
    ~Socket() { close(fd); }
  };
  std::shared_ptr<Socket> socket;
  short state(short events) {
    pollfd p = {socket->fd, events, 0};
    poll(&p, 1, 0);
    return p.revents;
  }
public:
  WiFiClient() {}
  WiFiClient(int fd) : socket(new Socket{fd}) {}
  int available() {
    int n = 0;
    if (socket) ioctl(socket->fd, FIONREAD, &n);
    return n;
  }
  bool connected() {
    if (!socket) return false;
    short s = state(POLLIN | POLLRDHUP);
    return !(s & (POLLERR | POLLHUP | POLLRDHUP | POLLNVAL)) || available();
  }
  uint8_t status() {
    if (!socket) return CLOSED;
    short s = state(POLLIN | POLLRDHUP);
    return (s & (POLLERR | POLLHUP | POLLNVAL)) ? CLOSED : ((s & POLLRDHUP) ? CLOSE_WAIT : ESTABLISHED);
  }
  int read() { uint8_t c; return read(&c, 1) == 1 ? c : -1; }
  int read(uint8_t *data, size_t size) {
    simulatedTime++;          // time passes meanwhile
    return socket ? recv(socket->fd, data, size, MSG_DONTWAIT) : -1;
  }
  int availableForWrite() { return socket && (state(POLLOUT) & POLLOUT) ? SIMULATED_SEND_BUFFER : 0; }
  size_t write(const uint8_t *data, size_t size) {
    ssize_t n = socket ? send(socket->fd, data, size, MSG_NOSIGNAL) : 0;
    return n > 0 ? n : 0;
  }
  void setNoDelay(bool on) { int v = on; if (socket) setsockopt(socket->fd, IPPROTO_TCP, TCP_NODELAY, &v, sizeof(v)); }
  void stop(unsigned = 0) { socket.reset(); }
};

class WiFiServer {
  uint16_t port;
  int fd = -1;
public:
  WiFiServer(uint16_t p) : port(p) {}
  void begin() {
    if (port < 1024) return;                     // of the simulated access point: not allowed for normal programs on a PC
    fd = ::socket(AF_INET, SOCK_STREAM, 0);
    int on = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(fd, (sockaddr *)&a, sizeof(a)) || listen(fd, 5)) { perror("simulated web server"); exit(1); }
  }
  bool hasClient() { pollfd p = {fd, POLLIN, 0}; return fd >= 0 && poll(&p, 1, 0) == 1; }
  WiFiClient accept() {
    int c = ::accept(fd, NULL, NULL);
    return c < 0 ? WiFiClient() : WiFiClient(c);
  }
  void end() { if (fd >= 0) close(fd); fd = -1; }
};
