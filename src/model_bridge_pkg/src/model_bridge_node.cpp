#include "model_bridge_pkg/model_bridge_node.hpp"

#include <algorithm>
#include <cctype>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "model_bridge_pkg/cloud_serializer.hpp"

namespace model_bridge_pkg
{

namespace
{

std::string lowerCopy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

}  // namespace

ModelBridgeNode::ModelBridgeNode(const rclcpp::NodeOptions & options)
: Node("model_bridge_node", options),
  max_send_rate_hz_(declare_parameter<double>("max_send_rate_hz", 10.0)),
  last_send_time_(0, 0, get_clock()->get_clock_type()),
  raw_cloud_id_(0)
{
  const auto input_model_cloud_topic =
    declare_parameter<std::string>("input_model_cloud_topic", "/model/cloud");
  const auto fallback_cloud_topic =
    declare_parameter<std::string>("fallback_cloud_topic", "/fusion/cloud");
  const auto subscribe_fallback_cloud =
    declare_parameter<bool>("subscribe_fallback_cloud", false);

  protocol_ = lowerCopy(declare_parameter<std::string>("protocol", "tcp"));
  raw_cloud_type_ = declare_parameter<std::string>("raw_cloud_type", "raw_pointcloud2");

  const auto target_host = declare_parameter<std::string>("target_host", "127.0.0.1");
  const auto tcp_port = static_cast<uint16_t>(declare_parameter<int>("tcp_port", 9000));
  const auto websocket_port =
    static_cast<uint16_t>(declare_parameter<int>("websocket_port", 9001));
  const auto websocket_path = declare_parameter<std::string>("websocket_path", "/cloud");

  tcp_sender_.configure(target_host, tcp_port);
  websocket_sender_.configure(target_host, websocket_port, websocket_path);

  const auto qos = rclcpp::SensorDataQoS();
  model_cloud_sub_ = create_subscription<robot_interfaces::msg::ModelCloud>(
    input_model_cloud_topic,
    qos,
    std::bind(&ModelBridgeNode::modelCloudCallback, this, std::placeholders::_1));

  if (subscribe_fallback_cloud) {
    raw_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      fallback_cloud_topic,
      qos,
      std::bind(&ModelBridgeNode::rawCloudCallback, this, std::placeholders::_1));
  }

  RCLCPP_INFO(
    get_logger(),
    "Model bridge started: input='%s', protocol='%s', host='%s'",
    input_model_cloud_topic.c_str(),
    protocol_.c_str(),
    target_host.c_str());
}

bool ModelBridgeNode::shouldSend()
{
  if (max_send_rate_hz_ <= 0.0) {
    return true;
  }

  const auto now = get_clock()->now();
  if (last_send_time_.nanoseconds() == 0 ||
      (now - last_send_time_).seconds() >= (1.0 / max_send_rate_hz_))
  {
    last_send_time_ = now;
    return true;
  }

  return false;
}

void ModelBridgeNode::modelCloudCallback(
  robot_interfaces::msg::ModelCloud::ConstSharedPtr msg)
{
  if (!shouldSend()) {
    return;
  }

  sendPacket(CloudSerializer::serialize(*msg));
}

void ModelBridgeNode::rawCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!shouldSend()) {
    return;
  }

  auto model_cloud = CloudSerializer::fromPointCloud(*msg, raw_cloud_type_, raw_cloud_id_++);
  sendPacket(CloudSerializer::serialize(model_cloud));
}

void ModelBridgeNode::sendPacket(const std::vector<uint8_t> & packet)
{
  bool ok = false;

  if (protocol_ == "tcp") {
    ok = tcp_sender_.send(packet);
  } else if (protocol_ == "websocket" || protocol_ == "ws") {
    ok = websocket_sender_.sendBinary(packet);
  } else if (protocol_ == "log" || protocol_ == "none") {
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Serialized model cloud packet: %zu bytes",
      packet.size());
    return;
  } else {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "Unsupported bridge protocol '%s'. Use tcp, websocket, or log.",
      protocol_.c_str());
    return;
  }

  if (!ok) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      3000,
      "Failed to send model cloud packet through protocol '%s'.",
      protocol_.c_str());
  }
}

}  // namespace model_bridge_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<model_bridge_pkg::ModelBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
