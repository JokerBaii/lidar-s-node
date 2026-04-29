#ifndef CLOUD_PROCESSING_PKG__FAST_LIO_BRIDGE_NODE_HPP_
#define CLOUD_PROCESSING_PKG__FAST_LIO_BRIDGE_NODE_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace cloud_processing_pkg {

class FastLioBridgeNode : public rclcpp::Node {
public:
  explicit FastLioBridgeNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  const sensor_msgs::msg::PointCloud2 *
  outputCloud(const sensor_msgs::msg::PointCloud2 &input,
              sensor_msgs::msg::PointCloud2 &transformed_cloud);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<robot_interfaces::msg::ModelCloud>::SharedPtr
      model_cloud_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  std::string output_frame_id_;
  std::string cloud_type_;
  bool publish_model_cloud_;
  uint32_t cloud_id_;
};

} // namespace cloud_processing_pkg

#endif // CLOUD_PROCESSING_PKG__FAST_LIO_BRIDGE_NODE_HPP_
