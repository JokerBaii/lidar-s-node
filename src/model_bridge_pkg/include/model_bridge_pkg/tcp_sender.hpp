#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace model_bridge_pkg
{

class TcpSender
{
public:
#ifdef _WIN32
  using SocketHandle = uintptr_t;
#else
  using SocketHandle = int;
#endif

  TcpSender();
  ~TcpSender();

  void configure(const std::string & host, uint16_t port);
  bool connected() const;
  bool connect();
  bool send(const std::vector<uint8_t> & data);
  void close();

private:
  std::string host_;
  uint16_t port_;

  SocketHandle socket_;
};

}  // namespace model_bridge_pkg
