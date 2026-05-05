#include "model_bridge_pkg/websocket_sender.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <random>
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
  std::transform(
    value.begin(), value.end(), value.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return value;
}

std::vector<u8> randomBytes(std::size_t count)
{
  std::vector<u8> bytes(count);
  std::random_device random_device;
  for (auto & byte : bytes) {
    byte = static_cast<u8>(random_device());
  }
  return bytes;
}

std::string base64Encode(const std::vector<u8> & bytes)
{
  static constexpr char kAlphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

  std::string output;
  output.reserve(((bytes.size() + 2U) / 3U) * 4U);
  for (std::size_t i = 0; i < bytes.size(); i += 3U) {
    const auto b0 = bytes[i];
    const auto b1 = i + 1U < bytes.size() ? bytes[i + 1U] : 0U;
    const auto b2 = i + 2U < bytes.size() ? bytes[i + 2U] : 0U;
    const auto value =
      (static_cast<std::uint32_t>(b0) << 16U) |
      (static_cast<std::uint32_t>(b1) << 8U) |
      static_cast<std::uint32_t>(b2);

    output.push_back(kAlphabet[(value >> 18U) & 0x3fU]);
    output.push_back(kAlphabet[(value >> 12U) & 0x3fU]);
    output.push_back(i + 1U < bytes.size() ? kAlphabet[(value >> 6U) & 0x3fU] : '=');
    output.push_back(i + 2U < bytes.size() ? kAlphabet[value & 0x3fU] : '=');
  }
  return output;
}

bool validHandshakeResponse(const std::vector<u8> & response_bytes)
{
  const std::string response(response_bytes.begin(), response_bytes.end());
  const auto lower = lowerCopy(response);
  // 最小握手校验；Sec-WebSocket-Key 每次随机，严格 accept 校验留给完整协议实现。
  return lower.find(" 101 ") != std::string::npos &&
         lower.find("upgrade: websocket") != std::string::npos &&
         lower.find("connection:") != std::string::npos;
}

bool hasHttpHeaderEnd(const std::vector<u8> & response_bytes)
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

  const auto websocket_key = base64Encode(randomBytes(16U));
  std::ostringstream request;
  request << "GET " << path_ << " HTTP/1.1\r\n";
  request << "Host: " << host_ << ':' << port_ << "\r\n";
  request << "Upgrade: websocket\r\n";
  request << "Connection: Upgrade\r\n";
  request << "Sec-WebSocket-Key: " << websocket_key << "\r\n";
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
    if (hasHttpHeaderEnd(response)) {
      break;
    }
  }

  handshake_sent_ = hasHttpHeaderEnd(response) && validHandshakeResponse(response);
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
  const auto mask_bytes = randomBytes(4U);
  const std::array<u8, 4> mask {{
    mask_bytes[0],
    mask_bytes[1],
    mask_bytes[2],
    mask_bytes[3]
  }};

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

  frame.insert(frame.end(), mask.begin(), mask.end());
  for (std::size_t i = 0; i < payload.size(); ++i) {
    frame.push_back(payload[i] ^ mask[i % mask.size()]);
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
