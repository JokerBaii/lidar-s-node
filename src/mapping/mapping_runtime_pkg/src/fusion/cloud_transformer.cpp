#include "mapping_runtime_pkg/fusion/cloud_transformer.hpp"

#include <algorithm>

#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace mapping_runtime::fusion
{

CloudTransformer::CloudTransformer(rclcpp::Node & node, double tf_lookup_timeout_sec)
: node_(node),
  tf_lookup_timeout_sec_(std::max(0.0, tf_lookup_timeout_sec))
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
    // 空目标帧表示沿用输入坐标系；同帧时直接返回，避免无意义 TF 查询。
    output = input;
    return true;
  }

  try {
    output = tf_buffer_->transform(
      input,
      target_frame,
      tf2::durationFromSec(tf_lookup_timeout_sec_));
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

bool CloudTransformer::lookupFrameOrigin(
  const std::string & target_frame,
  const std::string & origin_frame,
  const builtin_interfaces::msg::Time & stamp,
  double & x,
  double & y,
  double & z)
{
  if (target_frame.empty() || origin_frame.empty()) {
    // 任一 frame 未配置时，调用方会退化为不按传感器原点做距离限制。
    return false;
  }

  if (target_frame == origin_frame) {
    x = 0.0;
    y = 0.0;
    z = 0.0;
    return true;
  }

  try {
    // 只需要 origin_frame 在目标帧里的平移量，用它作为距离过滤的球心。
    const auto transform =
      tf_buffer_->lookupTransform(
      target_frame,
      origin_frame,
      rclcpp::Time(stamp),
      tf2::durationFromSec(tf_lookup_timeout_sec_));
    x = transform.transform.translation.x;
    y = transform.transform.translation.y;
    z = transform.transform.translation.z;
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

}  // namespace mapping_runtime::fusion
