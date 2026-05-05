#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "model_bridge_pkg/types.hpp"

namespace model_bridge_pkg
{

class TcpSender
{
public:
#ifdef _WIN32
  using SocketHandle = std::uintptr_t;
#else
  using SocketHandle = int;
#endif

  TcpSender();
  ~TcpSender();

  /**
   * @brief 配置目标 TCP 地址。
   *
   * 地址变化时会关闭旧连接，下一次 send 会自动重连。
   */
  void configure(const std::string & host, u16 port);

  /**
   * @brief 判断当前 socket 是否处于已连接状态。
   */
  bool connected() const;

  /**
   * @brief 建立 TCP 连接并设置低延迟和 keepalive 选项。
   */
  bool connect();

  /**
   * @brief 发送完整二进制缓冲区。
   *
   * 函数会循环 send，直到全部数据写入 socket；中途失败会关闭连接，下一帧重连。
   */
  bool send(const std::vector<u8> & data);

  /**
   * @brief 在超时时间内读取一次 TCP 数据。
   *
   * 主要用于 WebSocket 握手响应校验。
   */
  bool receiveSome(std::vector<u8> & data, std::size_t max_bytes, int timeout_ms);

  /**
   * @brief 主动关闭当前连接。
   */
  void close();

private:
  std::string host_;  ///< 目标主机地址。
  u16 port_;  ///< 目标 TCP 端口。

  SocketHandle socket_;  ///< 当前 TCP socket 句柄，未连接时为无效句柄。
};

}  // namespace model_bridge_pkg
