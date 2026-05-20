#pragma once

#include <string>
#include <vector>

#include "model_bridge_pkg/tcp_sender.hpp"
#include "model_bridge_pkg/types.hpp"

namespace model_bridge_pkg
{

class WebSocketSender
{
public:
  WebSocketSender();

  /**
   * @brief 配置目标 WebSocket 地址。
   *
   * path 为空时自动回退到根路径 /。
   */
  void configure(const std::string & host, u16 port, const std::string & path);

  /**
   * @brief 判断 WebSocket 是否已经完成 TCP 连接和 HTTP Upgrade 握手。
   */
  bool connected() const;

  /**
   * @brief 发送一个二进制 WebSocket 帧。
   *
   * 客户端帧按 RFC 6455 要求进行 mask，发送前会自动执行握手。
   */
  bool sendBinary(const std::vector<u8> & payload);

  /**
   * @brief 关闭底层 TCP 连接并重置握手状态。
   */
  void close();

private:
  /**
   * @brief 发送并校验 HTTP Upgrade 握手。
   */
  bool sendHandshake();

  /**
   * @brief 按 WebSocket 二进制帧格式封装 payload。
   */
  std::vector<u8> buildBinaryFrame(const std::vector<u8> & payload) const;

  TcpSender tcp_sender_;  ///< 底层 TCP 发送器。
  std::string host_;  ///< 目标 WebSocket 主机地址。
  u16 port_;  ///< 目标 WebSocket 端口。
  std::string path_;  ///< WebSocket 请求路径。
  bool handshake_sent_;  ///< 是否已完成 HTTP Upgrade 握手。
};

}  // namespace model_bridge_pkg
