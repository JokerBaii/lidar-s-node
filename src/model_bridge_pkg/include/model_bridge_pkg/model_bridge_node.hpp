#pragma once

#include <cstdint>
#include <string>

#include "model_bridge_pkg/tcp_sender.hpp"
#include "model_bridge_pkg/websocket_sender.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace model_bridge_pkg
{

class ModelBridgeNode : public rclcpp::Node
{
public:
  explicit ModelBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void modelCloudCallback(robot_interfaces::msg::ModelCloud::ConstSharedPtr msg);
  void rawCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  bool shouldSend();
  void sendPacket(const std::vector<uint8_t> & packet);

  rclcpp::Subscription<robot_interfaces::msg::ModelCloud>::SharedPtr model_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr raw_cloud_sub_;

  TcpSender tcp_sender_;
  WebSocketSender websocket_sender_;

  std::string protocol_;
  std::string raw_cloud_type_;
  double max_send_rate_hz_;
  rclcpp::Time last_send_time_;
  uint32_t raw_cloud_id_;
};

}  // namespace model_bridge_pkg
