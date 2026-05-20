#include "model_bridge_pkg/tcp_sender.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace model_bridge_pkg
{

namespace
{

#ifdef _WIN32
constexpr TcpSender::SocketHandle kInvalidSocket =
  static_cast<TcpSender::SocketHandle>(INVALID_SOCKET);

bool ensureSocketRuntime()
{
  static const bool initialized = []() {
      WSADATA data;
      return WSAStartup(MAKEWORD(2, 2), &data) == 0;
    }();
  return initialized;
}

void closeSocket(TcpSender::SocketHandle socket)
{
  closesocket(static_cast<SOCKET>(socket));
}
#else
constexpr TcpSender::SocketHandle kInvalidSocket = -1;

bool ensureSocketRuntime()
{
  return true;
}

void closeSocket(TcpSender::SocketHandle socket)
{
  ::close(socket);
}
#endif

void configureConnectedSocket(TcpSender::SocketHandle socket)
{
#ifdef _WIN32
  const char yes = 1;
  setsockopt(static_cast<SOCKET>(socket), IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
  setsockopt(static_cast<SOCKET>(socket), SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));
#else
  const int yes = 1;
  setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
  setsockopt(socket, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));
#endif
  // TCP_NODELAY 降低点云包发送延迟，KEEPALIVE 让断开的远端更容易被系统发现。
}

}  // namespace

TcpSender::TcpSender()
: host_("127.0.0.1"),
  port_(9000),
  socket_(kInvalidSocket)
{
}

TcpSender::~TcpSender()
{
  close();
}

void TcpSender::configure(const std::string & host, u16 port)
{
  if (host_ != host || port_ != port) {
    close();
  }
  host_ = host;
  port_ = port;
}

bool TcpSender::connected() const
{
  return socket_ != kInvalidSocket;
}

bool TcpSender::connect()
{
  if (connected()) {
    return true;
  }

  if (!ensureSocketRuntime()) {
    return false;
  }

  addrinfo hints {};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;

  addrinfo * result = nullptr;
  const auto port_text = std::to_string(port_);
  if (getaddrinfo(host_.c_str(), port_text.c_str(), &hints, &result) != 0) {
    return false;
  }

  // 逐个尝试 DNS 返回的 IPv4/IPv6 地址，直到有一个连接成功。
  for (addrinfo * current = result; current != nullptr; current = current->ai_next) {
    const auto candidate =
      ::socket(current->ai_family, current->ai_socktype, current->ai_protocol);
#ifdef _WIN32
    if (candidate == INVALID_SOCKET) {
      continue;
    }
#else
    if (candidate < 0) {
      continue;
    }
#endif

    if (::connect(candidate, current->ai_addr, current->ai_addrlen) == 0) {
      socket_ = static_cast<SocketHandle>(candidate);
      configureConnectedSocket(socket_);
      break;
    }

#ifdef _WIN32
    closesocket(candidate);
#else
    ::close(candidate);
#endif
  }

  freeaddrinfo(result);
  return connected();
}

bool TcpSender::send(const std::vector<u8> & data)
{
  if (data.empty()) {
    return true;
  }

  if (!connected() && !connect()) {
    return false;
  }

  std::size_t sent_total = 0;
  while (sent_total < data.size()) {
    // send 可能只写出部分字节，必须循环直到完整数据包发完。
    const auto remaining = data.size() - sent_total;
#ifdef _WIN32
    const auto chunk_size =
      static_cast<int>(std::min<std::size_t>(
        remaining,
        static_cast<std::size_t>(std::numeric_limits<int>::max())));
    const int sent = ::send(
      static_cast<SOCKET>(socket_),
      reinterpret_cast<const char *>(data.data() + sent_total),
      chunk_size,
      0);
#else
    const auto sent = ::send(
      socket_,
      data.data() + sent_total,
      remaining,
#ifdef MSG_NOSIGNAL
      MSG_NOSIGNAL
#else
      0
#endif
    );
#endif

    if (sent <= 0) {
      close();
      return false;
    }

    sent_total += static_cast<std::size_t>(sent);
  }

  return true;
}

bool TcpSender::receiveSome(std::vector<u8> & data, std::size_t max_bytes, int timeout_ms)
{
  data.clear();
  if (!connected() || max_bytes == 0U) {
    return false;
  }

  fd_set read_set;
  FD_ZERO(&read_set);
#ifdef _WIN32
  FD_SET(static_cast<SOCKET>(socket_), &read_set);
#else
  FD_SET(socket_, &read_set);
#endif

  timeval timeout {};
  timeout.tv_sec = std::max(0, timeout_ms) / 1000;
  timeout.tv_usec = (std::max(0, timeout_ms) % 1000) * 1000;

  // receiveSome 主要给 WebSocket 握手读取响应，select 避免握手阶段长期阻塞。
#ifdef _WIN32
  const int ready = select(0, &read_set, nullptr, nullptr, &timeout);
#else
  const int ready = select(socket_ + 1, &read_set, nullptr, nullptr, &timeout);
#endif
  if (ready <= 0) {
    return false;
  }

  data.resize(max_bytes);
#ifdef _WIN32
  const auto read_size =
    static_cast<int>(std::min<std::size_t>(
      max_bytes,
      static_cast<std::size_t>(std::numeric_limits<int>::max())));
  const int received =
    ::recv(static_cast<SOCKET>(socket_), reinterpret_cast<char *>(data.data()), read_size, 0);
#else
  const auto received = ::recv(socket_, data.data(), max_bytes, 0);
#endif
  if (received <= 0) {
    close();
    data.clear();
    return false;
  }

  data.resize(static_cast<std::size_t>(received));
  return true;
}

void TcpSender::close()
{
  if (!connected()) {
    return;
  }

  closeSocket(socket_);
  socket_ = kInvalidSocket;
}

}  // namespace model_bridge_pkg
