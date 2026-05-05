#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "model_bridge_pkg/tcp_sender.hpp"
#include "model_bridge_pkg/types.hpp"
#include "model_bridge_pkg/websocket_sender.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace model_bridge_pkg
{

class ModelBridgeNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造建模端通信桥节点。
   *
   * 节点接收 ModelCloud 或备用 PointCloud2，序列化后按配置通过 TCP、WebSocket
   * 或日志模式输出给建模/可视化端。
   */
  explicit ModelBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  ~ModelBridgeNode() override;

private:
  /**
   * @brief 处理标准 ModelCloud 输入。
   */
  void modelCloudCallback(robot_interfaces::msg::ModelCloud::ConstSharedPtr msg);

  /**
   * @brief 处理备用 PointCloud2 输入并包装为 ModelCloud。
   */
  void rawCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  /**
   * @brief 根据 max_send_rate_hz 判断当前帧是否允许发送。
   */
  bool shouldSend();

  /**
   * @brief 把序列化后的建模数据包放入后台发送队列。
   *
   * 队列满时丢弃最旧包，保留最新点云，避免网络慢时回调线程被阻塞。
   */
  void enqueuePacket(std::vector<u8> packet);

  /**
   * @brief 后台发送线程主循环。
   */
  void sendWorkerLoop();

  /**
   * @brief 执行实际协议发送。
   */
  bool sendPacketNow(const std::vector<u8> & packet);

  rclcpp::Subscription<robot_interfaces::msg::ModelCloud>::SharedPtr model_cloud_sub_;  ///< ModelCloud 订阅器。
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr raw_cloud_sub_;  ///< 备用 PointCloud2 订阅器。

  TcpSender tcp_sender_;  ///< TCP 协议发送器。
  WebSocketSender websocket_sender_;  ///< WebSocket 协议发送器。

  std::string protocol_;  ///< 当前发送协议名称。
  std::string raw_cloud_type_;  ///< 备用点云包装为 ModelCloud 时使用的类型标识。
  double max_send_rate_hz_;  ///< 最大发送频率，单位 Hz，0 表示不限速。
  std::size_t max_packet_bytes_;  ///< 单个序列化数据包允许的最大字节数，0 表示不限制。
  std::size_t send_queue_max_packets_;  ///< 后台发送队列最大包数。
  double stats_log_period_sec_;  ///< 统计日志输出周期，单位秒。
  rclcpp::Time last_send_time_;  ///< 最近一次允许进入发送流程的时间。
  std::atomic<u64> sent_packets_;  ///< 已成功发送的数据包数。
  std::atomic<u64> failed_packets_;  ///< 发送失败或被大小限制丢弃的数据包数。
  std::atomic<u64> rate_limited_packets_;  ///< 因发送限速丢弃的数据包数。
  std::atomic<u64> queued_packets_;  ///< 已进入后台发送队列的数据包数。
  std::atomic<u64> queue_dropped_packets_;  ///< 队列满时丢弃的旧数据包数。
  std::atomic<u32> raw_cloud_id_;  ///< 备用 PointCloud2 包装消息的自增编号。
  std::mutex send_queue_mutex_;  ///< 保护后台发送队列的互斥锁。
  std::condition_variable send_queue_cv_;  ///< 通知后台线程有待发送数据的条件变量。
  std::deque<std::vector<u8>> send_queue_;  ///< 后台发送队列。
  bool send_worker_stop_;  ///< 请求后台发送线程退出的标志。
  std::thread send_thread_;  ///< 后台发送线程。
};

}  // namespace model_bridge_pkg
