#include "model_bridge_pkg/websocket_sender.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <sstream>
#include <string>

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

namespace
{

std::string lowerCopy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

bool validHandshakeResponse(const std::vector<u8> & response_bytes)
{
  const std::string response(response_bytes.begin(), response_bytes.end());
  const auto lower = lowerCopy(response);
  // 这里只做最小握手校验，确认服务端切换到了 WebSocket 协议即可继续发送二进制帧。
  return lower.find(" 101 ") != std::string::npos &&
    lower.find("upgrade: websocket") != std::string::npos &&
    lower.find("connection:") != std::string::npos;
}

bool hasHttpHeaderTerminator(const std::vector<u8> & response_bytes)
{
  constexpr std::array<u8, 4> kTerminator {{'\r', '\n', '\r', '\n'}};
  return std::search(
    response_bytes.begin(),
    response_bytes.end(),
    kTerminator.begin(),
    kTerminator.end()) != response_bytes.end();
}

}  // namespace

void WebSocketSender::configure(const std::string & host, u16 port, const std::string & path)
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
  std::vector<u8> bytes(text.begin(), text.end());
  if (!tcp_sender_.send(bytes)) {
    handshake_sent_ = false;
    return false;
  }

  std::vector<u8> response;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
  while (response.size() < 8192U && std::chrono::steady_clock::now() < deadline) {
    // 握手响应是 HTTP 头，读到 CRLFCRLF 即可停止，后续 payload 走 WebSocket frame。
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now()).count();
    std::vector<u8> chunk;
    if (!tcp_sender_.receiveSome(chunk, 1024, static_cast<int>(std::max<i64>(1, remaining)))) {
      break;
    }
    response.insert(response.end(), chunk.begin(), chunk.end());
    if (hasHttpHeaderTerminator(response)) {
      break;
    }
  }

  handshake_sent_ = hasHttpHeaderTerminator(response) && validHandshakeResponse(response);
  if (!handshake_sent_) {
    tcp_sender_.close();
  }
  return handshake_sent_;
}

std::vector<u8> WebSocketSender::buildBinaryFrame(
  const std::vector<u8> & payload) const
{
  constexpr u8 kFinBinaryOpcode = 0x82;
  constexpr u8 kMaskBit = 0x80;
  constexpr std::array<u8, 4> kMask {{0x4d, 0x53, 0x4d, 0x50}};

  std::vector<u8> frame;
  frame.reserve(payload.size() + 14);
  frame.push_back(kFinBinaryOpcode);

  // 客户端发送到服务端的 WebSocket 帧必须带 mask，长度按 RFC6455 的 7/16/64 bit 分支编码。
  if (payload.size() <= 125U) {
    frame.push_back(static_cast<u8>(kMaskBit | payload.size()));
  } else if (payload.size() <= 65535U) {
    frame.push_back(kMaskBit | 126U);
    frame.push_back(static_cast<u8>((payload.size() >> 8) & 0xff));
    frame.push_back(static_cast<u8>(payload.size() & 0xff));
  } else {
    frame.push_back(kMaskBit | 127U);
    const auto size64 = static_cast<u64>(payload.size());
    for (int shift = 56; shift >= 0; shift -= 8) {
      frame.push_back(static_cast<u8>((size64 >> shift) & 0xff));
    }
  }

  frame.insert(frame.end(), kMask.begin(), kMask.end());
  for (std::size_t i = 0; i < payload.size(); ++i) {
    frame.push_back(payload[i] ^ kMask[i % kMask.size()]);
  }

  return frame;
}

bool WebSocketSender::sendBinary(const std::vector<u8> & payload)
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
