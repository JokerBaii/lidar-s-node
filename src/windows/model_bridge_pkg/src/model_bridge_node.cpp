#include "model_bridge_pkg/model_bridge_node.hpp"

#include <algorithm>
#include <cinttypes>
#include <cctype>
#include <cstddef>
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
  std::transform(
    value.begin(), value.end(), value.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return value;
}

}  // namespace

ModelBridgeNode::ModelBridgeNode(const rclcpp::NodeOptions & options)
: Node("model_bridge_node", options),
  max_send_rate_hz_(declare_parameter<double>("max_send_rate_hz", 10.0)),
  max_packet_bytes_(static_cast<std::size_t>(
      std::max<i64>(0, declare_parameter<int>("max_packet_bytes", 20000000)))),
  send_queue_max_packets_(static_cast<std::size_t>(
      std::max<i64>(1, declare_parameter<int>("send_queue_max_packets", 2)))),
  stats_log_period_sec_(declare_parameter<double>("statistics_log_period_sec", 5.0)),
  last_send_time_(0, 0, get_clock()->get_clock_type()),
  sent_packets_(0),
  failed_packets_(0),
  rate_limited_packets_(0),
  queued_packets_(0),
  queue_dropped_packets_(0),
  raw_cloud_id_(0),
  send_worker_stop_(false)
{
  const auto input_model_cloud_topic =
    declare_parameter<std::string>("input_model_cloud_topic", "/model/cloud");
  const auto fallback_cloud_topic =
    declare_parameter<std::string>("fallback_cloud_topic", "/fusion/cloud");
  const auto subscribe_fallback_cloud =
    declare_parameter<bool>("subscribe_fallback_cloud", false);

  protocol_ = lowerCopy(declare_parameter<std::string>("protocol", "tcp"));
  raw_cloud_type_ = declare_parameter<std::string>("raw_cloud_type", "raw_pointcloud2");
  if (max_send_rate_hz_ < 0.0) {
    RCLCPP_WARN(get_logger(), "max_send_rate_hz < 0，已关闭发送限速。");
    max_send_rate_hz_ = 0.0;
  }
  stats_log_period_sec_ = std::max(0.0, stats_log_period_sec_);

  const auto target_host = declare_parameter<std::string>("target_host", "127.0.0.1");
  const auto tcp_port = static_cast<u16>(declare_parameter<int>("tcp_port", 9000));
  const auto websocket_port =
    static_cast<u16>(declare_parameter<int>("websocket_port", 9001));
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

  send_thread_ = std::thread(&ModelBridgeNode::sendWorkerLoop, this);

  RCLCPP_INFO(
    get_logger(),
    "Model bridge started: input='%s', protocol='%s', host='%s'",
    input_model_cloud_topic.c_str(),
    protocol_.c_str(),
    target_host.c_str());
  RCLCPP_INFO(
    get_logger(),
    "max_send_rate_hz=%.3f, max_packet_bytes=%zu, send_queue_max_packets=%zu",
    max_send_rate_hz_,
    max_packet_bytes_,
    send_queue_max_packets_);
}

ModelBridgeNode::~ModelBridgeNode()
{
  {
    std::lock_guard<std::mutex> lock(send_queue_mutex_);
    send_worker_stop_ = true;
    send_queue_.clear();
  }
  send_queue_cv_.notify_one();

  if (send_thread_.joinable()) {
    send_thread_.join();
  }
}

bool ModelBridgeNode::shouldSend()
{
  if (max_send_rate_hz_ <= 0.0) {
    return true;
  }

  const auto now = get_clock()->now();
  // 限速按成功进入发送流程的时间计算，避免高频点云把网络线程持续占满。
  if (last_send_time_.nanoseconds() == 0 ||
    (now - last_send_time_).seconds() >= (1.0 / max_send_rate_hz_))
  {
    last_send_time_ = now;
    return true;
  }

  ++rate_limited_packets_;
  return false;
}

void ModelBridgeNode::modelCloudCallback(
  robot_interfaces::msg::ModelCloud::ConstSharedPtr msg)
{
  if (!shouldSend()) {
    return;
  }

  enqueuePacket(CloudSerializer::serialize(*msg));
}

void ModelBridgeNode::rawCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!shouldSend()) {
    return;
  }

  // fallback 模式把普通 PointCloud2 包装成 ModelCloud，方便下游只实现一种协议。
  const auto cloud_id = raw_cloud_id_.fetch_add(1);
  auto model_cloud = CloudSerializer::fromPointCloud(*msg, raw_cloud_type_, cloud_id);
  enqueuePacket(CloudSerializer::serialize(model_cloud));
}

void ModelBridgeNode::enqueuePacket(std::vector<u8> packet)
{
  if (max_packet_bytes_ > 0U && packet.size() > max_packet_bytes_) {
    ++failed_packets_;
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      3000,
      "建模数据包过大，已丢弃: %zu > %zu bytes",
      packet.size(),
      max_packet_bytes_);
    return;
  }

  {
    std::lock_guard<std::mutex> lock(send_queue_mutex_);
    if (send_worker_stop_) {
      return;
    }

    if (send_queue_.size() >= send_queue_max_packets_) {
      send_queue_.pop_front();
      ++queue_dropped_packets_;
    }

    send_queue_.push_back(std::move(packet));
    ++queued_packets_;
  }

  send_queue_cv_.notify_one();
}

void ModelBridgeNode::sendWorkerLoop()
{
  while (rclcpp::ok()) {
    std::vector<u8> packet;
    {
      std::unique_lock<std::mutex> lock(send_queue_mutex_);
      send_queue_cv_.wait(
        lock, [this]() {
          return send_worker_stop_ || !send_queue_.empty();
        });

      if (send_worker_stop_ && send_queue_.empty()) {
        return;
      }

      packet = std::move(send_queue_.front());
      send_queue_.pop_front();
    }

    sendPacketNow(packet);
  }
}

bool ModelBridgeNode::sendPacketNow(const std::vector<u8> & packet)
{
  bool ok = false;

  if (protocol_ == "tcp") {
    ok = tcp_sender_.send(packet);
  } else if (protocol_ == "websocket" || protocol_ == "ws") {
    ok = websocket_sender_.sendBinary(packet);
  } else if (protocol_ == "log" || protocol_ == "none") {
    // log/none 用于联调序列化和限速逻辑，不实际建立网络连接。
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Serialized model cloud packet: %zu bytes",
      packet.size());
    ++sent_packets_;
    return true;
  } else {
    ++failed_packets_;
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "Unsupported bridge protocol '%s'. Use tcp, websocket, or log.",
      protocol_.c_str());
    return false;
  }

  if (!ok) {
    ++failed_packets_;
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      3000,
      "Failed to send model cloud packet through protocol '%s'.",
      protocol_.c_str());
    return false;
  }

  ++sent_packets_;
  if (stats_log_period_sec_ > 0.0) {
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(
        1,
        static_cast<int>(stats_log_period_sec_ * 1000.0)),
      "模型桥发送统计: sent=%" PRIu64 " failed=%" PRIu64
      " rate_limited=%" PRIu64 " queued=%" PRIu64 " queue_dropped=%" PRIu64
      " last_packet=%zu bytes protocol='%s'",
      static_cast<std::uint64_t>(sent_packets_.load()),
      static_cast<std::uint64_t>(failed_packets_.load()),
      static_cast<std::uint64_t>(rate_limited_packets_.load()),
      static_cast<std::uint64_t>(queued_packets_.load()),
      static_cast<std::uint64_t>(queue_dropped_packets_.load()),
      packet.size(),
      protocol_.c_str());
  }

  return true;
}

}  // namespace model_bridge_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<model_bridge_pkg::ModelBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
