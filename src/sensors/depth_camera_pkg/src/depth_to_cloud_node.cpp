#include "depth_camera_pkg/depth_to_cloud_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "depth_camera_pkg/depth_image_utils.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.hpp"

namespace depth_camera_pkg
{

namespace
{

/**
 * @brief 使用 TransformStamped 把三维点从源坐标系变换到目标坐标系。
 */
void transformPoint(
  const geometry_msgs::msg::TransformStamped & transform,
  double input_x,
  double input_y,
  double input_z,
  double & output_x,
  double & output_y,
  double & output_z)
{
  const auto & q = transform.transform.rotation;

  const double uv_x = q.y * input_z - q.z * input_y;
  const double uv_y = q.z * input_x - q.x * input_z;
  const double uv_z = q.x * input_y - q.y * input_x;

  const double uuv_x = q.y * uv_z - q.z * uv_y;
  const double uuv_y = q.z * uv_x - q.x * uv_z;
  const double uuv_z = q.x * uv_y - q.y * uv_x;

  output_x = input_x + 2.0 * (q.w * uv_x + uuv_x) + transform.transform.translation.x;
  output_y = input_y + 2.0 * (q.w * uv_y + uuv_y) + transform.transform.translation.y;
  output_z = input_z + 2.0 * (q.w * uv_z + uuv_z) + transform.transform.translation.z;
}

}  // namespace

DepthToCloudNode::DepthToCloudNode(const rclcpp::NodeOptions & options)
: Node("depth_camera", options),
  has_camera_info_(false),
  has_color_image_(false),
  has_color_info_(false)
{
  camera_name_ = declare_parameter<std::string>("camera_name", "astra_pro_plus");

  depth_topic_ = declare_parameter<std::string>(
    "depth_topic", "/camera/depth/image_raw");

  depth_info_topic_ = declare_parameter<std::string>(
    "depth_info_topic", "/camera/depth/camera_info");

  color_topic_ = declare_parameter<std::string>(
    "color_topic", "/camera/color/image_raw");

  color_info_topic_ = declare_parameter<std::string>(
    "color_info_topic", "/camera/color/camera_info");

  depth_frame_id_ = declare_parameter<std::string>("depth_frame", "camera_depth_frame");
  color_frame_id_ = declare_parameter<std::string>("color_frame", "camera_color_frame");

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
  max_color_image_age_sec_ = declare_parameter<double>("max_color_image_age_sec", 0.2);
  tf_lookup_timeout_sec_ = declare_parameter<double>("tf_lookup_timeout_sec", 0.05);
  stats_log_period_sec_ = declare_parameter<double>("statistics_log_period_sec", 5.0);
  color_pixel_shift_u_px_ = declare_parameter<double>("color_pixel_shift_u_px", 0.0);
  color_pixel_shift_v_px_ = declare_parameter<double>("color_pixel_shift_v_px", 0.0);

  publish_cloud_ = declare_parameter<bool>("publish_cloud", true);
  use_color_ = declare_parameter<bool>("use_color", false);
  color_registered_to_depth_ = declare_parameter<bool>("color_registered_to_depth", false);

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
  max_color_image_age_sec_ = std::max(0.0, max_color_image_age_sec_);
  tf_lookup_timeout_sec_ = std::max(0.0, tf_lookup_timeout_sec_);
  stats_log_period_sec_ = std::max(0.0, stats_log_period_sec_);
  if (!std::isfinite(color_pixel_shift_u_px_) || !std::isfinite(color_pixel_shift_v_px_)) {
    RCLCPP_WARN(get_logger(), "color_pixel_shift_* must be finite, resetting both to 0.");
    color_pixel_shift_u_px_ = 0.0;
    color_pixel_shift_v_px_ = 0.0;
  }

  auto qos = rclcpp::SensorDataQoS();

  depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
    depth_topic_,
    qos,
    std::bind(&DepthToCloudNode::depthImageCallback, this, std::placeholders::_1));

  camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    depth_info_topic_,
    qos,
    std::bind(&DepthToCloudNode::cameraInfoCallback, this, std::placeholders::_1));

  if (use_color_) {
    if (!color_registered_to_depth_) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    }

    color_sub_ = create_subscription<sensor_msgs::msg::Image>(
      color_topic_,
      qos,
      std::bind(&DepthToCloudNode::colorImageCallback, this, std::placeholders::_1));

    color_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      color_info_topic_,
      qos,
      std::bind(&DepthToCloudNode::colorInfoCallback, this, std::placeholders::_1));
  }

  cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
    output_cloud_topic_,
    qos);

  RCLCPP_INFO(get_logger(), "Depth camera node started.");
  RCLCPP_INFO(get_logger(), "camera_name: %s", camera_name_.c_str());
  RCLCPP_INFO(get_logger(), "depth_topic: %s", depth_topic_.c_str());
  RCLCPP_INFO(get_logger(), "depth_info_topic: %s", depth_info_topic_.c_str());
  RCLCPP_INFO(get_logger(), "color_topic: %s", use_color_ ? color_topic_.c_str() : "(disabled)");
  RCLCPP_INFO(get_logger(), "output_cloud_topic: %s", output_cloud_topic_.c_str());
  RCLCPP_INFO(
    get_logger(),
    "depth range: %.3f..%.3f m, pixel_step: %d, max_points_per_cloud: %zu, use_color=%s, "
    "color_shift=(%.2f, %.2f) px",
    min_depth_m_,
    max_depth_m_,
    pixel_step_,
    max_cloud_points_,
    use_color_ ? "true" : "false",
    color_pixel_shift_u_px_,
    color_pixel_shift_v_px_);
  if (use_color_ && !color_registered_to_depth_) {
    RCLCPP_INFO(
      get_logger(),
      "Color mapping will use TF projection from depth frame '%s' to color frame '%s' "
      "(timeout %.3f s).",
      depth_frame_id_.c_str(),
      color_frame_id_.c_str(),
      tf_lookup_timeout_sec_);
  }
}

void DepthToCloudNode::cameraInfoCallback(
  const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(camera_info_mutex_);
  latest_camera_info_ = *msg;
  has_camera_info_ = true;
}

void DepthToCloudNode::colorImageCallback(
  const sensor_msgs::msg::Image::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(color_mutex_);
  latest_color_image_ = *msg;
  has_color_image_ = true;
}

void DepthToCloudNode::colorInfoCallback(
  const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(color_mutex_);
  latest_color_info_ = *msg;
  has_color_info_ = true;
}

bool DepthToCloudNode::getDepthValue(
  const sensor_msgs::msg::Image & image,
  int u,
  int v,
  float & depth_m) const
{
  return readDepthMeters(image, u, v, depth_scale_, depth_m);
}

bool DepthToCloudNode::mapDepthPixelToColorPixel(
  const sensor_msgs::msg::Image & depth_image,
  const sensor_msgs::msg::Image & color_image,
  const sensor_msgs::msg::CameraInfo & color_info,
  const geometry_msgs::msg::TransformStamped * depth_to_color_transform,
  int depth_u,
  int depth_v,
  double depth_x,
  double depth_y,
  double depth_z,
  int & color_u,
  int & color_v) const
{
  if (depth_image.width == 0U || depth_image.height == 0U ||
    color_image.width == 0U || color_image.height == 0U)
  {
    return false;
  }

  double color_x = 0.0;
  double color_y = 0.0;

  if (color_registered_to_depth_ || depth_to_color_transform == nullptr) {
    // 对齐后的 RGB-D 流通常只需要同像素或按分辨率缩放。
    color_x =
      (static_cast<double>(depth_u) + 0.5) *
      static_cast<double>(color_image.width) /
      static_cast<double>(depth_image.width) - 0.5;
    color_y =
      (static_cast<double>(depth_v) + 0.5) *
      static_cast<double>(color_image.height) /
      static_cast<double>(depth_image.height) - 0.5;
  } else {
    // 未对齐 RGB-D 时，必须先把深度相机三维点变到彩色相机坐标系，再按彩色内参投影。
    double color_3d_x = 0.0;
    double color_3d_y = 0.0;
    double color_3d_z = 0.0;
    transformPoint(
      *depth_to_color_transform,
      depth_x,
      depth_y,
      depth_z,
      color_3d_x,
      color_3d_y,
      color_3d_z);

    if (!std::isfinite(color_3d_x) ||
      !std::isfinite(color_3d_y) ||
      !std::isfinite(color_3d_z) ||
      color_3d_z <= 0.0)
    {
      return false;
    }

    const double color_fx = color_info.k[0];
    const double color_fy = color_info.k[4];
    const double color_cx = color_info.k[2];
    const double color_cy = color_info.k[5];
    if (color_fx <= 0.0 || color_fy <= 0.0) {
      return false;
    }

    color_x = color_fx * color_3d_x / color_3d_z + color_cx;
    color_y = color_fy * color_3d_y / color_3d_z + color_cy;
  }

  return shiftedPixelInBounds(
    color_image.width,
    color_image.height,
    color_x,
    color_y,
    color_pixel_shift_u_px_,
    color_pixel_shift_v_px_,
    color_u,
    color_v);
}

bool DepthToCloudNode::getColorValue(
  const sensor_msgs::msg::Image & image,
  int u,
  int v,
  u8 & r,
  u8 & g,
  u8 & b) const
{
  Rgb8 rgb;
  if (!readColorRgb(image, u, v, rgb)) {
    return false;
  }
  r = rgb.r;
  g = rgb.g;
  b = rgb.b;
  return true;
}

int DepthToCloudNode::effectivePixelStep(u32 width, u32 height) const
{
  return computeEffectivePixelStep(width, height, pixel_step_, max_cloud_points_);
}

void DepthToCloudNode::depthImageCallback(
  const sensor_msgs::msg::Image::SharedPtr msg)
{
  const auto callback_start = std::chrono::steady_clock::now();
  if (!publish_cloud_) {
    return;
  }

  sensor_msgs::msg::CameraInfo camera_info;
  sensor_msgs::msg::Image color_image;
  sensor_msgs::msg::CameraInfo color_info;
  bool use_color_for_frame = false;
  bool has_color_info_for_frame = false;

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

  if (use_color_) {
    std::lock_guard<std::mutex> lock(color_mutex_);
    if (has_color_image_) {
      color_image = latest_color_image_;
      use_color_for_frame = true;
    }
    if (has_color_info_) {
      color_info = latest_color_info_;
      has_color_info_for_frame = true;
    }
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

  if (!isSupportedDepthEncoding(msg->encoding)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Unsupported depth image encoding: %s. Expected 16UC1 or 32FC1.",
      msg->encoding.c_str());
    return;
  }

  if (use_color_for_frame) {
    if (!isSupportedColorEncoding(color_image.encoding)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Unsupported color image encoding: %s. Publishing XYZ only.",
        color_image.encoding.c_str());
      use_color_for_frame = false;
    } else if (max_color_image_age_sec_ > 0.0) {
      const rclcpp::Time depth_stamp(msg->header.stamp);
      const rclcpp::Time color_stamp(color_image.header.stamp);
      if (depth_stamp.nanoseconds() > 0 && color_stamp.nanoseconds() > 0) {
        const auto age = std::fabs((depth_stamp - color_stamp).seconds());
        if (age > max_color_image_age_sec_) {
          RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "彩色图与深度图时间差 %.3f s，当前帧发布 XYZ 点云。", age);
          use_color_for_frame = false;
        }
      }
    }

    if (use_color_for_frame && !color_registered_to_depth_ && !has_color_info_for_frame) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Waiting for color camera_info: %s. Publishing XYZ only.",
        color_info_topic_.c_str());
      use_color_for_frame = false;
    }
  } else if (use_color_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Waiting for color image: %s",
      color_topic_.c_str());
  }

  const int step = effectivePixelStep(msg->width, msg->height);
  geometry_msgs::msg::TransformStamped depth_to_color_transform;
  geometry_msgs::msg::TransformStamped * depth_to_color_transform_ptr = nullptr;

  if (use_color_for_frame && !color_registered_to_depth_) {
    // 每帧查询一次 depth->color 外参，后续每个有效深度点复用该变换做投影。
    const auto depth_frame = msg->header.frame_id.empty() ? depth_frame_id_ : msg->header.frame_id;
    std::string color_frame = color_info.header.frame_id;
    if (color_frame.empty()) {
      color_frame =
        color_image.header.frame_id.empty() ? color_frame_id_ : color_image.header.frame_id;
    }

    try {
      depth_to_color_transform = tf_buffer_->lookupTransform(
        color_frame,
        depth_frame,
        rclcpp::Time(msg->header.stamp),
        tf2::durationFromSec(tf_lookup_timeout_sec_));
      depth_to_color_transform_ptr = &depth_to_color_transform;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Cannot project depth points into color image: missing TF '%s' -> '%s': %s. "
        "Publishing XYZ only.",
        depth_frame.c_str(),
        color_frame.c_str(),
        ex.what());
      use_color_for_frame = false;
    }
  }

  std::size_t valid_points = 0;
  std::size_t invalid_count = 0;
  std::size_t range_drops = 0;
  std::size_t color_drops = 0;

  const auto sample_color_for_depth_point =
    [this, msg, &color_image, &color_info, depth_to_color_transform_ptr](
    int u,
    int v,
    float x,
    float y,
    float z,
    u8 & r,
    u8 & g,
    u8 & b) {
      int color_u = 0;
      int color_v = 0;
      return mapDepthPixelToColorPixel(
        *msg,
        color_image,
        color_info,
        depth_to_color_transform_ptr,
        u,
        v,
        x,
        y,
        z,
        color_u,
        color_v) &&
             getColorValue(color_image, color_u, color_v, r, g, b);
    };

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

      if (use_color_for_frame) {
        const float x = static_cast<float>((static_cast<double>(u) - cx) * z / fx);
        const float y = static_cast<float>((static_cast<double>(v) - cy) * z / fy);
        u8 r = 0U;
        u8 g = 0U;
        u8 b = 0U;
        if (!sample_color_for_depth_point(u, v, x, y, z, r, g, b)) {
          ++color_drops;
          continue;
        }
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
      "output_frame_id='%s' differs from input frame '%s'; keeping input frame because "
      "this node does not transform coordinates.",
      output_frame_id_.c_str(),
      msg->header.frame_id.c_str());
    cloud.header.frame_id = msg->header.frame_id;
  }

  cloud.height = 1;
  cloud.width = static_cast<u32>(valid_points);

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  if (use_color_for_frame) {
    // PointCloud2 的 "rgb" 便捷字段会同时创建可迭代的 r/g/b 子字段。
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
  } else {
    modifier.setPointCloud2FieldsByString(1, "xyz");
  }
  modifier.resize(valid_points);
  cloud.is_dense = false;

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  std::unique_ptr<sensor_msgs::PointCloud2Iterator<u8>> iter_r;
  std::unique_ptr<sensor_msgs::PointCloud2Iterator<u8>> iter_g;
  std::unique_ptr<sensor_msgs::PointCloud2Iterator<u8>> iter_b;
  if (use_color_for_frame) {
    iter_r = std::make_unique<sensor_msgs::PointCloud2Iterator<u8>>(cloud, "r");
    iter_g = std::make_unique<sensor_msgs::PointCloud2Iterator<u8>>(cloud, "g");
    iter_b = std::make_unique<sensor_msgs::PointCloud2Iterator<u8>>(cloud, "b");
  }

  // 第二遍按针孔模型把像素坐标反投影到相机坐标系：z 为深度，x/y 由内参缩放。
  std::size_t colored_points = 0U;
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

      u8 r = 0U;
      u8 g = 0U;
      u8 b = 0U;
      if (use_color_for_frame && iter_r && iter_g && iter_b) {
        if (!sample_color_for_depth_point(u, v, x, y, z, r, g, b)) {
          continue;
        }
        ++colored_points;
      }

      *iter_x = x;
      *iter_y = y;
      *iter_z = z;

      if (use_color_for_frame && iter_r && iter_g && iter_b) {
        **iter_r = r;
        **iter_g = g;
        **iter_b = b;
        ++(*iter_r);
        ++(*iter_g);
        ++(*iter_b);
      }

      ++iter_x;
      ++iter_y;
      ++iter_z;
    }
  }

  const auto process_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - callback_start).count();
  if (stats_log_period_sec_ > 0.0) {
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(
        1,
        static_cast<int>(stats_log_period_sec_ * 1000.0)),
      "深度点云统计: valid=%zu colored=%zu invalid=%zu range_rejected=%zu "
      "color_rejected=%zu stride=%d process_ms=%.2f frame='%s'",
      valid_points,
      colored_points,
      invalid_count,
      range_drops,
      color_drops,
      step,
      process_ms,
      cloud.header.frame_id.c_str());
  }

  cloud_pub_->publish(cloud);
}

}  // namespace depth_camera_pkg
