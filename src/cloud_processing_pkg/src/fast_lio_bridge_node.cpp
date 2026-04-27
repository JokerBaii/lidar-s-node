#include "cloud_processing_pkg/fast_lio_bridge_node.hpp"

#include <functional>
#include <memory>
#include <utility>

namespace cloud_processing_pkg
{

FastLioBridgeNode::FastLioBridgeNode(const rclcpp::NodeOptions & options)
: Node("fast_lio_bridge_node", options), cloud_id_(0)
{
  const auto input_cloud_topic =
    declare_parameter<std::string>("input_cloud_topic", "/cloud_registered");
  const auto output_cloud_topic =
    declare_parameter<std::string>("output_cloud_topic", "/fusion/cloud");
  const auto output_model_cloud_topic =
    declare_parameter<std::string>("output_model_cloud_topic", "/model/cloud");
  output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
  cloud_type_ = declare_parameter<std::string>("cloud_type", "fast_lio_registered");
  publish_model_cloud_ = declare_parameter<bool>("publish_model_cloud", true);

  auto qos = rclcpp::SensorDataQoS();
  cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_cloud_topic, qos);

  if (publish_model_cloud_) {
    model_cloud_pub_ =
      create_publisher<robot_interfaces::msg::ModelCloud>(output_model_cloud_topic, qos);
  }

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic,
    qos,
    std::bind(&FastLioBridgeNode::cloudCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(),
    "Bridging FAST-LIO2 cloud '%s' -> '%s'%s",
    input_cloud_topic.c_str(),
    output_cloud_topic.c_str(),
    publish_model_cloud_ ? " and ModelCloud" : "");
}

void FastLioBridgeNode::cloudCallback(sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  auto cloud = *msg;
  if (!output_frame_id_.empty()) {
    cloud.header.frame_id = output_frame_id_;
  }

  cloud_pub_->publish(cloud);

  if (!publish_model_cloud_) {
    return;
  }

  robot_interfaces::msg::ModelCloud model_cloud;
  model_cloud.header = cloud.header;
  model_cloud.cloud = std::move(cloud);
  model_cloud.cloud_type = cloud_type_;
  model_cloud.cloud_id = cloud_id_++;
  model_cloud_pub_->publish(std::move(model_cloud));
}

}  // namespace cloud_processing_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cloud_processing_pkg::FastLioBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
