#include "depth_camera_pkg/depth_to_cloud_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <string>
#include <utility>

#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace depth_camera_pkg
{

namespace
{

u16 readUint16(const u8 * data, bool big_endian)
{
  // ROS 图像消息可能来自不同端序的平台或驱动，这里显式按消息端序读取，
  // 避免直接 reinterpret_cast 在跨平台时读出错误深度。
  if (big_endian) {
    return static_cast<u16>((static_cast<u16>(data[0]) << 8U) | data[1]);
  }

  return static_cast<u16>((static_cast<u16>(data[1]) << 8U) | data[0]);
}

float readFloat32(const u8 * data, bool big_endian)
{
  // 先组装 IEEE754 的原始 32 bit，再用 memcpy 还原 float，避免违反严格别名规则。
  u32 raw = 0U;
  if (big_endian) {
    raw = (static_cast<u32>(data[0]) << 24U) |
      (static_cast<u32>(data[1]) << 16U) |
      (static_cast<u32>(data[2]) << 8U) |
      static_cast<u32>(data[3]);
  } else {
    raw = (static_cast<u32>(data[3]) << 24U) |
      (static_cast<u32>(data[2]) << 16U) |
      (static_cast<u32>(data[1]) << 8U) |
      static_cast<u32>(data[0]);
  }

  float value = 0.0F;
  std::memcpy(&value, &raw, sizeof(value));
  return value;
}

bool supportedDepthEncoding(const std::string & encoding)
{
  return encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
         encoding == "16UC1" ||
         encoding == sensor_msgs::image_encodings::TYPE_32FC1 ||
         encoding == "32FC1";
}

std::pair<std::size_t, std::size_t> countSampleGrid(u32 width, u32 height, int step)
{
  const auto safe_step = static_cast<u32>(std::max(1, step));
  const auto cols = (width + safe_step - 1U) / safe_step;
  const auto rows = (height + safe_step - 1U) / safe_step;
  return {static_cast<std::size_t>(cols), static_cast<std::size_t>(rows)};
}

}  // namespace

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
  pixel_step_ = declare_parameter<int>("pixel_step", 1);
  const auto max_points_cfg = declare_parameter<int>("max_points_per_cloud", 250000);
  max_cloud_points_ = static_cast<std::size_t>(std::max<i64>(0, max_points_cfg));
  max_camera_info_age_sec_ = declare_parameter<double>("max_camera_info_age_sec", 5.0);
  stats_log_period_sec_ = declare_parameter<double>("statistics_log_period_sec", 5.0);

  publish_cloud_ = declare_parameter<bool>("publish_cloud", true);

  if (min_depth_m_ < 0.0) {
    RCLCPP_WARN(get_logger(), "min_depth_m < 0，已钳制为 0。");
    min_depth_m_ = 0.0;
  }
  if (max_depth_m_ <= min_depth_m_) {
    RCLCPP_WARN(get_logger(), "max_depth_m <= min_depth_m，已自动扩大最大深度。");
    max_depth_m_ = min_depth_m_ + 0.1;
  }
  if (depth_scale_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "depth_scale <= 0，已回退为 0.001。");
    depth_scale_ = 0.001;
  }
  pixel_step_ = std::max(1, pixel_step_);
  max_camera_info_age_sec_ = std::max(0.0, max_camera_info_age_sec_);
  stats_log_period_sec_ = std::max(0.0, stats_log_period_sec_);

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
  RCLCPP_INFO(
    get_logger(),
    "depth range: %.3f..%.3f m, pixel_step: %d, max_points_per_cloud: %zu",
    min_depth_m_,
    max_depth_m_,
    pixel_step_,
    max_cloud_points_);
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

  const auto row_offset = static_cast<std::size_t>(v) * image.step;
  if (row_offset >= image.data.size()) {
    return false;
  }

  const u8 * row_ptr = image.data.data() + row_offset;
  const bool big_endian = image.is_bigendian != 0U;

  if (image.encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
    image.encoding == "16UC1")
  {
    const auto byte_offset =
      static_cast<std::size_t>(v) * image.step + static_cast<std::size_t>(u) * sizeof(u16);
    if (byte_offset + sizeof(u16) > image.data.size()) {
      return false;
    }

    const u16 raw_depth = readUint16(row_ptr + u * sizeof(u16), big_endian);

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

    depth_m = readFloat32(row_ptr + u * sizeof(float), big_endian);
    return std::isfinite(depth_m);
  }

  return false;
}

int DepthToCloudNode::effectivePixelStep(u32 width, u32 height) const
{
  int step = std::max(1, pixel_step_);
  if (max_cloud_points_ == 0U || width == 0U || height == 0U) {
    return step;
  }

  // 在用户配置的采样步长基础上继续放大步长，保证单帧点数不会超过发送/融合预算。
  while (true) {
    const auto [cols, rows] = countSampleGrid(width, height, step);
    if (cols * rows <= max_cloud_points_) {
      return step;
    }
    ++step;
  }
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

  if (max_camera_info_age_sec_ > 0.0) {
    const rclcpp::Time depth_stamp(msg->header.stamp);
    const rclcpp::Time info_stamp(camera_info.header.stamp);
    if (depth_stamp.nanoseconds() > 0 && info_stamp.nanoseconds() > 0) {
      // CameraInfo 太旧时内参可能已经不匹配当前深度帧，宁可丢帧也不生成错位点云。
      const auto age = std::fabs((depth_stamp - info_stamp).seconds());
      if (age > max_camera_info_age_sec_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "CameraInfo 与深度图时间差 %.3f s，丢弃当前帧。", age);
        return;
      }
    }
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

  if (!supportedDepthEncoding(msg->encoding)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Unsupported depth image encoding: %s. Expected 16UC1 or 32FC1.",
      msg->encoding.c_str());
    return;
  }

  const int step = effectivePixelStep(msg->width, msg->height);
  std::size_t valid_points = 0;
  std::size_t invalid_count = 0;
  std::size_t range_drops = 0;

  // 第一遍只统计有效点数，用准确尺寸初始化 PointCloud2，避免写入时反复扩容。
  for (int v = 0; v < static_cast<int>(msg->height); v += step) {
    for (int u = 0; u < static_cast<int>(msg->width); u += step) {
      float z = 0.0f;

      if (!getDepthValue(*msg, u, v, z)) {
        ++invalid_count;
        continue;
      }

      if (!std::isfinite(z)) {
        ++invalid_count;
        continue;
      }

      if (z < min_depth_m_ || z > max_depth_m_) {
        ++range_drops;
        continue;
      }

      ++valid_points;
    }
  }

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = msg->header.stamp;

  if (output_frame_id_.empty() || output_frame_id_ == msg->header.frame_id) {
    cloud.header.frame_id = msg->header.frame_id;
  } else if (msg->header.frame_id.empty()) {
    cloud.header.frame_id = output_frame_id_;
  } else {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "output_frame_id='%s' differs from input frame '%s'; keeping input frame because this node does not transform coordinates.",
      output_frame_id_.c_str(),
      msg->header.frame_id.c_str());
    cloud.header.frame_id = msg->header.frame_id;
  }

  cloud.height = 1;
  cloud.width = static_cast<u32>(valid_points);

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(valid_points);
  cloud.is_dense = false;

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

  // 第二遍按针孔模型把像素坐标反投影到相机坐标系：z 为深度，x/y 由内参缩放。
  for (int v = 0; v < static_cast<int>(msg->height); v += step) {
    for (int u = 0; u < static_cast<int>(msg->width); u += step) {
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

  if (stats_log_period_sec_ > 0.0) {
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(stats_log_period_sec_ * 1000.0)),
      "深度点云统计: valid=%zu invalid=%zu range_rejected=%zu stride=%d frame='%s'",
      valid_points,
      invalid_count,
      range_drops,
      step,
      cloud.header.frame_id.c_str());
  }

  cloud_pub_->publish(cloud);
}

}  // namespace depth_camera_pkg
