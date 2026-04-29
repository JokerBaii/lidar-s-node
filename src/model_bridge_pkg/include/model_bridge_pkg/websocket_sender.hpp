#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "model_bridge_pkg/tcp_sender.hpp"

namespace model_bridge_pkg
{

class WebSocketSender
{
public:
  WebSocketSender();

  void configure(const std::string & host, uint16_t port, const std::string & path);
  bool connected() const;
  bool sendBinary(const std::vector<uint8_t> & payload);
  void close();

private:
  bool sendHandshake();
  std::vector<uint8_t> buildBinaryFrame(const std::vector<uint8_t> & payload) const;

  TcpSender tcp_sender_;
  std::string host_;
  uint16_t port_;
  std::string path_;
  bool handshake_sent_;
};

}  // namespace model_bridge_pkg
