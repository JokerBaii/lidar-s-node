#include "model_bridge_pkg/websocket_sender.hpp"

#include <array>
#include <sstream>

namespace model_bridge_pkg
{

WebSocketSender::WebSocketSender()
: host_("127.0.0.1"),
  port_(9001),
  path_("/cloud"),
  handshake_sent_(false)
{
  tcp_sender_.configure(host_, port_);
}

void WebSocketSender::configure(const std::string & host, uint16_t port, const std::string & path)
{
  if (host_ != host || port_ != port || path_ != path) {
    close();
  }

  host_ = host;
  port_ = port;
  path_ = path.empty() ? "/" : path;
  tcp_sender_.configure(host_, port_);
}

bool WebSocketSender::connected() const
{
  return tcp_sender_.connected() && handshake_sent_;
}

bool WebSocketSender::sendHandshake()
{
  if (handshake_sent_) {
    return true;
  }

  std::ostringstream request;
  request << "GET " << path_ << " HTTP/1.1\r\n";
  request << "Host: " << host_ << ':' << port_ << "\r\n";
  request << "Upgrade: websocket\r\n";
  request << "Connection: Upgrade\r\n";
  request << "Sec-WebSocket-Key: bXVsdGlfc2Vuc29yX21hcHBpbmc=\r\n";
  request << "Sec-WebSocket-Version: 13\r\n\r\n";

  const auto text = request.str();
  std::vector<uint8_t> bytes(text.begin(), text.end());
  handshake_sent_ = tcp_sender_.send(bytes);
  return handshake_sent_;
}

std::vector<uint8_t> WebSocketSender::buildBinaryFrame(
  const std::vector<uint8_t> & payload) const
{
  constexpr uint8_t kFinBinaryOpcode = 0x82;
  constexpr uint8_t kMaskBit = 0x80;
  constexpr std::array<uint8_t, 4> kMask {{0x4d, 0x53, 0x4d, 0x50}};

  std::vector<uint8_t> frame;
  frame.reserve(payload.size() + 14);
  frame.push_back(kFinBinaryOpcode);

  if (payload.size() <= 125U) {
    frame.push_back(static_cast<uint8_t>(kMaskBit | payload.size()));
  } else if (payload.size() <= 65535U) {
    frame.push_back(kMaskBit | 126U);
    frame.push_back(static_cast<uint8_t>((payload.size() >> 8) & 0xff));
    frame.push_back(static_cast<uint8_t>(payload.size() & 0xff));
  } else {
    frame.push_back(kMaskBit | 127U);
    const auto size64 = static_cast<uint64_t>(payload.size());
    for (int shift = 56; shift >= 0; shift -= 8) {
      frame.push_back(static_cast<uint8_t>((size64 >> shift) & 0xff));
    }
  }

  frame.insert(frame.end(), kMask.begin(), kMask.end());
  for (std::size_t i = 0; i < payload.size(); ++i) {
    frame.push_back(payload[i] ^ kMask[i % kMask.size()]);
  }

  return frame;
}

bool WebSocketSender::sendBinary(const std::vector<uint8_t> & payload)
{
  if (!sendHandshake()) {
    close();
    return false;
  }

  const auto frame = buildBinaryFrame(payload);
  if (!tcp_sender_.send(frame)) {
    close();
    return false;
  }

  return true;
}

void WebSocketSender::close()
{
  tcp_sender_.close();
  handshake_sent_ = false;
}

}  // namespace model_bridge_pkg
