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
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace model_bridge_pkg
{

namespace
{

#ifdef _WIN32
constexpr TcpSender::SocketHandle kInvalidSocket = static_cast<TcpSender::SocketHandle>(INVALID_SOCKET);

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

void TcpSender::configure(const std::string & host, uint16_t port)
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

bool TcpSender::send(const std::vector<uint8_t> & data)
{
  if (data.empty()) {
    return true;
  }

  if (!connected() && !connect()) {
    return false;
  }

  std::size_t sent_total = 0;
  while (sent_total < data.size()) {
    const auto remaining = data.size() - sent_total;
#ifdef _WIN32
    const auto chunk_size =
      static_cast<int>(std::min<std::size_t>(remaining, static_cast<std::size_t>(std::numeric_limits<int>::max())));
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

void TcpSender::close()
{
  if (!connected()) {
    return;
  }

  closeSocket(socket_);
  socket_ = kInvalidSocket;
}

}  // namespace model_bridge_pkg
