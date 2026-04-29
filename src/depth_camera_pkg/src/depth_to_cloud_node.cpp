#include "depth_camera_pkg/depth_to_cloud_node.hpp"

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>

#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace depth_camera_pkg
{

DepthToCloudNode::DepthToCloudNode(const rclcpp::NodeOptions & options)
: Node("depth_camera", options),
  has_camera_info_(false)
{
  camera_name_ = declare_parameter<std::string>("camera_name", "astra_pro_plus");

  depth_topic_ = declare_parameter<std::string>(
    "depth_topic", "/camera/depth/image_raw");

  depth_info_topic_ = declare_parameter<std::string>(
    "depth_info_topic", "/camera/depth/camera_info");

  output_cloud_topic_ = declare_parameter<std::string>(
    "output_cloud_topic", "/depth_camera/points");

  output_frame_id_ = declare_parameter<std::string>(
    "output_frame_id", "");

  min_depth_m_ = declare_parameter<double>("min_depth_m", 0.6);
  max_depth_m_ = declare_parameter<double>("max_depth_m", 5.0);
  depth_scale_ = declare_parameter<double>("depth_scale", 0.001);

  publish_cloud_ = declare_parameter<bool>("publish_cloud", true);

  auto qos = rclcpp::SensorDataQoS();

  depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
    depth_topic_,
    qos,
    std::bind(&DepthToCloudNode::depthImageCallback, this, std::placeholders::_1));

  camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    depth_info_topic_,
    qos,
    std::bind(&DepthToCloudNode::cameraInfoCallback, this, std::placeholders::_1));

  cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
    output_cloud_topic_,
    qos);

  RCLCPP_INFO(get_logger(), "Depth camera node started.");
  RCLCPP_INFO(get_logger(), "camera_name: %s", camera_name_.c_str());
  RCLCPP_INFO(get_logger(), "depth_topic: %s", depth_topic_.c_str());
  RCLCPP_INFO(get_logger(), "depth_info_topic: %s", depth_info_topic_.c_str());
  RCLCPP_INFO(get_logger(), "output_cloud_topic: %s", output_cloud_topic_.c_str());
}

void DepthToCloudNode::cameraInfoCallback(
  const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(camera_info_mutex_);
  latest_camera_info_ = *msg;
  has_camera_info_ = true;
}

bool DepthToCloudNode::getDepthValue(
  const sensor_msgs::msg::Image & image,
  int u,
  int v,
  float & depth_m) const
{
  if (u < 0 || v < 0) {
    return false;
  }

  if (u >= static_cast<int>(image.width) || v >= static_cast<int>(image.height)) {
    return false;
  }

  if (image.data.empty()) {
    return false;
  }

  const uint8_t * row_ptr = image.data.data() + v * image.step;

  if (image.encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
      image.encoding == "16UC1")
  {
    const auto byte_offset =
      static_cast<std::size_t>(v) * image.step + static_cast<std::size_t>(u) * sizeof(uint16_t);
    if (byte_offset + sizeof(uint16_t) > image.data.size()) {
      return false;
    }

    const uint16_t * pixel_ptr =
      reinterpret_cast<const uint16_t *>(row_ptr + u * sizeof(uint16_t));

    const uint16_t raw_depth = *pixel_ptr;

    if (raw_depth == 0) {
      return false;
    }

    depth_m = static_cast<float>(raw_depth * depth_scale_);
    return true;
  }

  if (image.encoding == sensor_msgs::image_encodings::TYPE_32FC1 ||
      image.encoding == "32FC1")
  {
    const auto byte_offset =
      static_cast<std::size_t>(v) * image.step + static_cast<std::size_t>(u) * sizeof(float);
    if (byte_offset + sizeof(float) > image.data.size()) {
      return false;
    }

    const float * pixel_ptr =
      reinterpret_cast<const float *>(row_ptr + u * sizeof(float));

    depth_m = *pixel_ptr;
    return std::isfinite(depth_m);
  }

  return false;
}

void DepthToCloudNode::depthImageCallback(
  const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (!publish_cloud_) {
    return;
  }

  sensor_msgs::msg::CameraInfo camera_info;

  {
    std::lock_guard<std::mutex> lock(camera_info_mutex_);

    if (!has_camera_info_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Waiting for camera_info: %s",
        depth_info_topic_.c_str());
      return;
    }

    camera_info = latest_camera_info_;
  }

  const double fx = camera_info.k[0];
  const double fy = camera_info.k[4];
  const double cx = camera_info.k[2];
  const double cy = camera_info.k[5];

  if (fx <= 0.0 || fy <= 0.0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Invalid camera intrinsics: fx or fy <= 0.");
    return;
  }

  if (msg->encoding != "16UC1" && msg->encoding != "32FC1") {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Unsupported depth image encoding: %s. Expected 16UC1 or 32FC1.",
      msg->encoding.c_str());
    return;
  }

  std::size_t valid_point_count = 0;

  for (int v = 0; v < static_cast<int>(msg->height); ++v) {
    for (int u = 0; u < static_cast<int>(msg->width); ++u) {
      float z = 0.0f;

      if (!getDepthValue(*msg, u, v, z)) {
        continue;
      }

      if (!std::isfinite(z)) {
        continue;
      }

      if (z < min_depth_m_ || z > max_depth_m_) {
        continue;
      }

      ++valid_point_count;
    }
  }

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = msg->header.stamp;

  if (output_frame_id_.empty()) {
    cloud.header.frame_id = msg->header.frame_id;
  } else {
    cloud.header.frame_id = output_frame_id_;
  }

  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(valid_point_count);

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(valid_point_count);

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

  for (int v = 0; v < static_cast<int>(msg->height); ++v) {
    for (int u = 0; u < static_cast<int>(msg->width); ++u) {
      float z = 0.0f;

      if (!getDepthValue(*msg, u, v, z)) {
        continue;
      }

      if (!std::isfinite(z)) {
        continue;
      }

      if (z < min_depth_m_ || z > max_depth_m_) {
        continue;
      }

      const float x = static_cast<float>((static_cast<double>(u) - cx) * z / fx);
      const float y = static_cast<float>((static_cast<double>(v) - cy) * z / fy);

      *iter_x = x;
      *iter_y = y;
      *iter_z = z;

      ++iter_x;
      ++iter_y;
      ++iter_z;
    }
  }

  cloud_pub_->publish(cloud);
}

}  // namespace depth_camera_pkg
