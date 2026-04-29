#include "cloud_processing_pkg/fast_lio_bridge_node.hpp"

#include <memory>
#include <utility>

#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace cloud_processing_pkg {

FastLioBridgeNode::FastLioBridgeNode(const rclcpp::NodeOptions &options)
    : Node("fast_lio_bridge_node", options), cloud_id_(0) {
  const auto input_cloud_topic =
      declare_parameter<std::string>("input_cloud_topic", "/cloud_registered");
  const auto output_cloud_topic =
      declare_parameter<std::string>("output_cloud_topic", "/fusion/cloud");
  const auto output_model_cloud_topic = declare_parameter<std::string>(
      "output_model_cloud_topic", "/model/cloud");
  output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
  cloud_type_ =
      declare_parameter<std::string>("cloud_type", "fast_lio_registered");
  publish_model_cloud_ = declare_parameter<bool>("publish_model_cloud", true);
  if (!output_frame_id_.empty()) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  }

  auto qos = rclcpp::SensorDataQoS();
  cloud_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(output_cloud_topic, qos);

  if (publish_model_cloud_) {
    model_cloud_pub_ = create_publisher<robot_interfaces::msg::ModelCloud>(
        output_model_cloud_topic, qos);
  }

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_cloud_topic, qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        cloudCallback(std::move(msg));
      });

  RCLCPP_INFO(get_logger(), "Bridging FAST-LIO2 cloud '%s' -> '%s'%s",
              input_cloud_topic.c_str(), output_cloud_topic.c_str(),
              publish_model_cloud_ ? " and ModelCloud" : "");

  if (!output_frame_id_.empty()) {
    RCLCPP_INFO(get_logger(),
                "Transforming bridge output clouds into frame '%s'",
                output_frame_id_.c_str());
  }
}

const sensor_msgs::msg::PointCloud2 *FastLioBridgeNode::outputCloud(
    const sensor_msgs::msg::PointCloud2 &input,
    sensor_msgs::msg::PointCloud2 &transformed_cloud) {
  if (output_frame_id_.empty() || input.header.frame_id == output_frame_id_) {
    return &input;
  }

  try {
    return &tf_buffer_->transform(input, transformed_cloud, output_frame_id_,
                                  tf2::durationFromSec(0.0));
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Dropping cloud: cannot transform from '%s' to '%s' "
                         "at stamp %u.%09u: %s",
                         input.header.frame_id.c_str(),
                         output_frame_id_.c_str(), input.header.stamp.sec,
                         input.header.stamp.nanosec, ex.what());
    return nullptr;
  }
}

void FastLioBridgeNode::cloudCallback(
    sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  sensor_msgs::msg::PointCloud2 transformed_cloud;
  const auto *cloud = outputCloud(*msg, transformed_cloud);
  if (cloud == nullptr) {
    return;
  }

  cloud_pub_->publish(*cloud);

  if (!publish_model_cloud_) {
    return;
  }

  robot_interfaces::msg::ModelCloud model_cloud;
  model_cloud.header = cloud->header;
  if (cloud == &transformed_cloud) {
    model_cloud.cloud = std::move(transformed_cloud);
  } else {
    model_cloud.cloud = *cloud;
  }
  model_cloud.cloud_type = cloud_type_;
  model_cloud.cloud_id = cloud_id_++;
  model_cloud_pub_->publish(std::move(model_cloud));
}

} // namespace cloud_processing_pkg

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cloud_processing_pkg::FastLioBridgeNode>());
  rclcpp::shutdown();
  return 0;
}