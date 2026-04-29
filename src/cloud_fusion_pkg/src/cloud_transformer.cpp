#include "cloud_fusion_pkg/cloud_transformer.hpp"

#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace cloud_fusion_pkg
{

CloudTransformer::CloudTransformer(rclcpp::Node & node)
: node_(node)
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_.get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
}

bool CloudTransformer::transform(
  const sensor_msgs::msg::PointCloud2 & input,
  const std::string & target_frame,
  sensor_msgs::msg::PointCloud2 & output)
{
  if (target_frame.empty() || input.header.frame_id == target_frame) {
    output = input;
    return true;
  }

  try {
    output = tf_buffer_->transform(input, target_frame, tf2::durationFromSec(0.05));
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      node_.get_logger(),
      *node_.get_clock(),
      2000,
      "Cannot transform cloud from '%s' to '%s': %s",
      input.header.frame_id.c_str(),
      target_frame.c_str(),
      ex.what());
    return false;
  }
}

}  // namespace cloud_fusion_pkg
