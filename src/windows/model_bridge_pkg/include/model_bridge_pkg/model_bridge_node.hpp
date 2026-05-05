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

  rclcpp::Subscription<robot_interfaces::msg::ModelCloud>::SharedPtr model_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr raw_cloud_sub_;

  TcpSender tcp_sender_;
  WebSocketSender websocket_sender_;

  std::string protocol_;
  std::string raw_cloud_type_;
  double max_send_rate_hz_;
  std::size_t max_packet_bytes_;
  std::size_t send_queue_max_packets_;
  double stats_log_period_sec_;
  rclcpp::Time last_send_time_;
  std::atomic<u64> sent_packets_;
  std::atomic<u64> failed_packets_;
  std::atomic<u64> rate_limited_packets_;
  std::atomic<u64> queued_packets_;
  std::atomic<u64> queue_dropped_packets_;
  std::atomic<u32> raw_cloud_id_;
  std::mutex send_queue_mutex_;
  std::condition_variable send_queue_cv_;
  std::deque<std::vector<u8>> send_queue_;
  bool send_worker_stop_;
  std::thread send_thread_;
};

}  // namespace model_bridge_pkg
