#include "mapping_runtime_pkg/lidar/fast_livo_bridge_node.hpp"

#include <algorithm>
#include <cinttypes>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "pcl/PCLPointCloud2.h"
#include "pcl/filters/extract_indices.h"
#include "pcl/filters/statistical_outlier_removal.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl_conversions/pcl_conversions.h"
#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace mapping_runtime::lidar
{

namespace
{

constexpr double kPi = 3.141592653589793238462643383279502884;

const sensor_msgs::msg::PointField * findField(
  const sensor_msgs::msg::PointCloud2 & input,
  const std::string & name)
{
  const auto iter = std::find_if(
    input.fields.begin(),
    input.fields.end(),
    [&name](const auto & field) {
      return field.name == name;
    });
  return iter == input.fields.end() ? nullptr : &(*iter);
}

u16 readU16(const u8 * data, bool big_endian)
{
  if (big_endian) {
    return static_cast<u16>((static_cast<u16>(data[0]) << 8U) | data[1]);
  }
  return static_cast<u16>((static_cast<u16>(data[1]) << 8U) | data[0]);
}

u32 readU32(const u8 * data, bool big_endian)
{
  if (big_endian) {
    return (static_cast<u32>(data[0]) << 24U) |
           (static_cast<u32>(data[1]) << 16U) |
           (static_cast<u32>(data[2]) << 8U) |
           static_cast<u32>(data[3]);
  }
  return (static_cast<u32>(data[3]) << 24U) |
         (static_cast<u32>(data[2]) << 16U) |
         (static_cast<u32>(data[1]) << 8U) |
         static_cast<u32>(data[0]);
}

u64 readU64(const u8 * data, bool big_endian)
{
  u64 value = 0U;
  if (big_endian) {
    for (int i = 0; i < 8; ++i) {
      value = (value << 8U) | data[i];
    }
  } else {
    for (int i = 7; i >= 0; --i) {
      value = (value << 8U) | data[i];
    }
  }
  return value;
}

std::size_t pointFieldDatatypeSize(const sensor_msgs::msg::PointField & field)
{
  switch (field.datatype) {
    case sensor_msgs::msg::PointField::INT8:
    case sensor_msgs::msg::PointField::UINT8:
      return 1U;
    case sensor_msgs::msg::PointField::INT16:
    case sensor_msgs::msg::PointField::UINT16:
      return 2U;
    case sensor_msgs::msg::PointField::INT32:
    case sensor_msgs::msg::PointField::UINT32:
    case sensor_msgs::msg::PointField::FLOAT32:
      return 4U;
    case sensor_msgs::msg::PointField::FLOAT64:
      return 8U;
    default:
      return 0U;
  }
}

bool pointFieldInBounds(
  const sensor_msgs::msg::PointCloud2 & input,
  const sensor_msgs::msg::PointField & field,
  std::size_t point_offset)
{
  const auto field_size = pointFieldDatatypeSize(field);
  return field_size > 0U &&
         point_offset + field.offset <= input.data.size() &&
         field_size <= input.data.size() - point_offset - field.offset;
}

double readNumericField(
  const u8 * data,
  const sensor_msgs::msg::PointField & field,
  bool big_endian)
{
  switch (field.datatype) {
    case sensor_msgs::msg::PointField::INT8:
      return static_cast<double>(*reinterpret_cast<const std::int8_t *>(data));
    case sensor_msgs::msg::PointField::UINT8:
      return static_cast<double>(*data);
    case sensor_msgs::msg::PointField::INT16:
      return static_cast<double>(static_cast<std::int16_t>(readU16(data, big_endian)));
    case sensor_msgs::msg::PointField::UINT16:
      return static_cast<double>(readU16(data, big_endian));
    case sensor_msgs::msg::PointField::INT32:
      return static_cast<double>(static_cast<std::int32_t>(readU32(data, big_endian)));
    case sensor_msgs::msg::PointField::UINT32:
      return static_cast<double>(readU32(data, big_endian));
    case sensor_msgs::msg::PointField::FLOAT32: {
        const auto raw = readU32(data, big_endian);
        float value = 0.0F;
        std::memcpy(&value, &raw, sizeof(value));
        return static_cast<double>(value);
      }
    case sensor_msgs::msg::PointField::FLOAT64: {
        const auto raw = readU64(data, big_endian);
        double value = 0.0;
        std::memcpy(&value, &raw, sizeof(value));
        return value;
      }
    default:
      return std::numeric_limits<double>::quiet_NaN();
  }
}

std::size_t pointCount(const sensor_msgs::msg::PointCloud2 & input)
{
  return static_cast<std::size_t>(input.width) * static_cast<std::size_t>(input.height);
}

std::size_t pointCount(const pcl::PCLPointCloud2 & input)
{
  return static_cast<std::size_t>(input.width) * static_cast<std::size_t>(input.height);
}

sensor_msgs::msg::PointCloud2 emptyLike(const sensor_msgs::msg::PointCloud2 & input)
{
  sensor_msgs::msg::PointCloud2 output = input;
  output.data.clear();
  output.width = 0U;
  output.height = 1U;
  output.row_step = 0U;
  output.is_dense = false;
  return output;
}

bool collectSelectedPointIndices(
  const sensor_msgs::msg::PointCloud2 & input,
  bool apply_range_limits,
  double min_range_m,
  double max_range_m,
  double origin_x,
  double origin_y,
  double origin_z,
  bool horizontal_fov_filter_enabled,
  double horizontal_fov_center_deg,
  double horizontal_fov_deg,
  pcl::Indices & selected_indices)
{
  const auto * x_field = findField(input, "x");
  const auto * y_field = findField(input, "y");
  const auto * z_field = findField(input, "z");
  if (x_field == nullptr || y_field == nullptr || z_field == nullptr || input.point_step == 0U) {
    return false;
  }

  const auto min_range_sq = apply_range_limits ?
    std::max(0.0, min_range_m) * std::max(0.0, min_range_m) :
    0.0;
  const auto max_range_sq =
    apply_range_limits && max_range_m > 0.0 ?
    max_range_m * max_range_m :
    std::numeric_limits<double>::infinity();
  const auto center_rad = std::remainder(horizontal_fov_center_deg * kPi / 180.0, 2.0 * kPi);
  const auto half_fov_rad = (horizontal_fov_deg * 0.5) * kPi / 180.0;
  const auto use_fov_filter =
    horizontal_fov_filter_enabled && horizontal_fov_deg > 0.0 && horizontal_fov_deg < 360.0;

  selected_indices.clear();
  selected_indices.reserve(pointCount(input));

  for (u32 row = 0U; row < input.height; ++row) {
    const auto row_offset = static_cast<std::size_t>(row) * input.row_step;
    for (u32 col = 0U; col < input.width; ++col) {
      const auto point_offset = row_offset + static_cast<std::size_t>(col) * input.point_step;
      const auto point_index = static_cast<int>(
        static_cast<std::size_t>(row) * static_cast<std::size_t>(input.width) +
        static_cast<std::size_t>(col));
      if (point_offset + input.point_step > input.data.size() ||
        !pointFieldInBounds(input, *x_field, point_offset) ||
        !pointFieldInBounds(input, *y_field, point_offset) ||
        !pointFieldInBounds(input, *z_field, point_offset))
      {
        continue;
      }

      const auto * point_data = input.data.data() + point_offset;
      const auto x = readNumericField(point_data + x_field->offset, *x_field, input.is_bigendian);
      const auto y = readNumericField(point_data + y_field->offset, *y_field, input.is_bigendian);
      const auto z = readNumericField(point_data + z_field->offset, *z_field, input.is_bigendian);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }

      if (apply_range_limits) {
        const auto dx = x - origin_x;
        const auto dy = y - origin_y;
        const auto dz = z - origin_z;
        const auto range_sq = dx * dx + dy * dy + dz * dz;
        if (range_sq < min_range_sq || range_sq > max_range_sq) {
          continue;
        }
      }

      if (use_fov_filter) {
        const auto yaw = std::atan2(y, x);
        const auto diff = std::remainder(yaw - center_rad, 2.0 * kPi);
        if (std::abs(diff) > half_fov_rad) {
          continue;
        }
      }

      selected_indices.push_back(point_index);
    }
  }

  return true;
}

pcl::PCLPointCloud2 filterByIndices(
  const pcl::PCLPointCloud2::ConstPtr & input,
  const pcl::IndicesPtr & selected_indices)
{
  pcl::PCLPointCloud2 output;
  pcl::ExtractIndices<pcl::PCLPointCloud2> extractor;
  extractor.setInputCloud(input);
  extractor.setIndices(selected_indices);
  extractor.filter(output);
  return output;
}

}  // namespace

FastLivoBridgeNode::FastLivoBridgeNode(const rclcpp::NodeOptions & options)
: Node("fast_livo_bridge_node", options), received_cloud_count_(0),
  published_cloud_count_(0), dropped_cloud_count_(0), cloud_id_(0)
{
  const auto input_cloud_topic =
    declare_parameter<std::string>("input_cloud_topic", "/cloud_registered");
  const auto output_cloud_topic =
    declare_parameter<std::string>("output_cloud_topic", "/fusion/cloud");
  const auto output_model_cloud_topic = declare_parameter<std::string>(
    "output_model_cloud_topic", "/model/cloud");
  output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
  range_origin_frame_id_ =
    declare_parameter<std::string>("range_origin_frame_id", "lidar_link");
  cloud_type_ =
    declare_parameter<std::string>("cloud_type", "fast_livo_registered");
  publish_model_cloud_ = declare_parameter<bool>("publish_model_cloud", false);
  enable_filtering_ = declare_parameter<bool>("enable_filtering", true);
  min_range_m_ = declare_parameter<double>("min_range_m", 0.1);
  max_range_m_ = declare_parameter<double>("max_range_m", 120.0);
  horizontal_fov_filter_enabled_ =
    declare_parameter<bool>("enable_horizontal_fov_filter", false);
  horizontal_fov_center_deg_ = declare_parameter<double>("horizontal_fov_center_deg", 0.0);
  horizontal_fov_deg_ = declare_parameter<double>("horizontal_fov_deg", 360.0);
  tf_lookup_timeout_sec_ = declare_parameter<double>("tf_lookup_timeout_sec", 0.05);
  voxel_leaf_size_m_ = declare_parameter<double>("voxel_leaf_size_m", 0.08);
  outlier_filter_enabled_ =
    declare_parameter<bool>("enable_statistical_outlier_removal", true);
  outlier_mean_k_ = declare_parameter<int>("sor_mean_k", 16);
  outlier_stddev_mul_thresh_ =
    declare_parameter<double>("sor_stddev_mul_thresh", 1.0);
  stats_log_period_sec_ =
    declare_parameter<double>("statistics_log_period_sec", 5.0);

  min_range_m_ = std::max(0.0, min_range_m_);
  if (max_range_m_ > 0.0 && max_range_m_ <= min_range_m_) {
    RCLCPP_WARN(get_logger(), "max_range_m <= min_range_m，已关闭最大距离过滤。");
    max_range_m_ = 0.0;
  }
  if (horizontal_fov_deg_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "horizontal_fov_deg <= 0，已关闭水平视场过滤。");
    horizontal_fov_filter_enabled_ = false;
  }
  horizontal_fov_deg_ = std::clamp(horizontal_fov_deg_, 0.0, 360.0);
  tf_lookup_timeout_sec_ = std::max(0.0, tf_lookup_timeout_sec_);
  voxel_leaf_size_m_ = std::max(0.0, voxel_leaf_size_m_);
  outlier_mean_k_ = std::max(3, outlier_mean_k_);
  outlier_stddev_mul_thresh_ = std::max(0.1, outlier_stddev_mul_thresh_);
  stats_log_period_sec_ = std::max(0.0, stats_log_period_sec_);

  if (!output_frame_id_.empty() || !range_origin_frame_id_.empty()) {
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

  RCLCPP_INFO(
    get_logger(), "Bridging FAST-LIVO2 cloud '%s' -> '%s'%s",
    input_cloud_topic.c_str(), output_cloud_topic.c_str(),
    publish_model_cloud_ ? " and ModelCloud" : "");

  if (!output_frame_id_.empty()) {
    RCLCPP_INFO(
      get_logger(),
      "Transforming bridge output clouds into frame '%s'",
      output_frame_id_.c_str());
  }
  RCLCPP_INFO(
    get_logger(),
    "filtering=%s, field_preserving=true, range=[%.3f, %.3f]@'%s', "
    "horizontal_fov=%s(center=%.1f,width=%.1f), tf_timeout=%.3f, "
    "voxel=%.3f, sor=%s(k=%d,std=%.2f)",
    enable_filtering_ ? "true" : "false", min_range_m_, max_range_m_,
    range_origin_frame_id_.empty() ? "<cloud_origin>" : range_origin_frame_id_.c_str(),
    horizontal_fov_filter_enabled_ ? "true" : "false",
    horizontal_fov_center_deg_,
    horizontal_fov_deg_,
    tf_lookup_timeout_sec_,
    voxel_leaf_size_m_,
    outlier_filter_enabled_ ? "true" : "false", outlier_mean_k_,
    outlier_stddev_mul_thresh_);
}

const sensor_msgs::msg::PointCloud2 * FastLivoBridgeNode::outputCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  sensor_msgs::msg::PointCloud2 & transformed_cloud)
{
  if (output_frame_id_.empty() || input.header.frame_id == output_frame_id_) {
    // 未配置输出坐标系或已经同帧时，返回输入对象指针，避免复制大点云。
    return &input;
  }

  try {
    return &tf_buffer_->transform(
      input, transformed_cloud, output_frame_id_,
      tf2::durationFromSec(tf_lookup_timeout_sec_));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Dropping cloud: cannot transform from '%s' to '%s' "
      "at stamp %u.%09u: %s",
      input.header.frame_id.c_str(),
      output_frame_id_.c_str(), input.header.stamp.sec,
      input.header.stamp.nanosec, ex.what());
    return nullptr;
  }
}

bool FastLivoBridgeNode::resolveRangeOrigin(
  const sensor_msgs::msg::PointCloud2 & input, double & origin_x,
  double & origin_y, double & origin_z)
{
  origin_x = 0.0;
  origin_y = 0.0;
  origin_z = 0.0;

  if (range_origin_frame_id_.empty()) {
    return true;
  }

  if (input.header.frame_id == range_origin_frame_id_) {
    return true;
  }

  if (!tf_buffer_) {
    return false;
  }

  try {
    // 过滤半径要围绕雷达安装原点计算，而不是围绕地图/里程计坐标原点计算。
    const auto transform = tf_buffer_->lookupTransform(
      input.header.frame_id, range_origin_frame_id_, rclcpp::Time(input.header.stamp),
      tf2::durationFromSec(tf_lookup_timeout_sec_));
    origin_x = transform.transform.translation.x;
    origin_y = transform.transform.translation.y;
    origin_z = transform.transform.translation.z;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "无法解析距离过滤原点 '%s' 到点云坐标系 '%s' 的 TF，当前帧跳过距离阈值: %s",
      range_origin_frame_id_.c_str(), input.header.frame_id.c_str(),
      ex.what());
    return false;
  }
}

bool FastLivoBridgeNode::preprocessCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  sensor_msgs::msg::PointCloud2 & output)
{
  if (!enable_filtering_) {
    output = input;
    return true;
  }

  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_z = 0.0;
  const bool apply_range_limits =
    resolveRangeOrigin(input, origin_x, origin_y, origin_z);

  pcl::Indices selected_indices;
  if (!collectSelectedPointIndices(
      input,
      apply_range_limits,
      min_range_m_,
      max_range_m_,
      origin_x,
      origin_y,
      origin_z,
      horizontal_fov_filter_enabled_,
      horizontal_fov_center_deg_,
      horizontal_fov_deg_,
      selected_indices))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "无法解析 FAST-LIVO2 点云的 x/y/z 字段，已丢弃当前帧。");
    return false;
  }

  if (selected_indices.empty()) {
    output = emptyLike(input);
    return true;
  }

  auto pcl_input = std::make_shared<pcl::PCLPointCloud2>();
  pcl_conversions::toPCL(input, *pcl_input);

  pcl::PCLPointCloud2 working;
  if (selected_indices.size() == pointCount(input)) {
    working = *pcl_input;
  } else {
    auto selected_ptr = std::make_shared<pcl::Indices>(std::move(selected_indices));
    working = filterByIndices(pcl_input, selected_ptr);
  }

  if (voxel_leaf_size_m_ > 0.0 && pointCount(working) > 1U) {
    pcl::VoxelGrid<pcl::PCLPointCloud2> voxel_filter;
    voxel_filter.setInputCloud(std::make_shared<pcl::PCLPointCloud2>(working));
    const auto leaf = static_cast<float>(voxel_leaf_size_m_);
    voxel_filter.setLeafSize(leaf, leaf, leaf);
    pcl::PCLPointCloud2 downsampled;
    voxel_filter.filter(downsampled);
    working = std::move(downsampled);
  }

  if (outlier_filter_enabled_ &&
    pointCount(working) > static_cast<std::size_t>(outlier_mean_k_))
  {
    pcl::StatisticalOutlierRemoval<pcl::PCLPointCloud2> outlier_filter;
    outlier_filter.setInputCloud(std::make_shared<pcl::PCLPointCloud2>(working));
    outlier_filter.setMeanK(outlier_mean_k_);
    outlier_filter.setStddevMulThresh(outlier_stddev_mul_thresh_);
    pcl::PCLPointCloud2 denoised;
    outlier_filter.filter(denoised);
    working = std::move(denoised);
  }

  pcl_conversions::moveFromPCL(working, output);
  output.header = input.header;
  return true;
}

void FastLivoBridgeNode::cloudCallback(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  const auto callback_start = std::chrono::steady_clock::now();
  ++received_cloud_count_;

  sensor_msgs::msg::PointCloud2 processed_source_cloud;
  if (!preprocessCloud(*msg, processed_source_cloud)) {
    ++dropped_cloud_count_;
    return;
  }

  sensor_msgs::msg::PointCloud2 transformed_cloud;
  const auto * cloud = outputCloud(processed_source_cloud, transformed_cloud);
  if (cloud == nullptr) {
    ++dropped_cloud_count_;
    return;
  }

  const auto process_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - callback_start).count();
  if (stats_log_period_sec_ > 0.0) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(),
      std::max(1, static_cast<int>(stats_log_period_sec_ * 1000.0)),
      "FAST-LIVO2 桥接统计: in=%u out=%u process_ms=%.2f received=%" PRIu64
      " published=%" PRIu64 " dropped=%" PRIu64,
      msg->width * msg->height, cloud->width * cloud->height,
      process_ms,
      static_cast<std::uint64_t>(received_cloud_count_),
      static_cast<std::uint64_t>(published_cloud_count_),
      static_cast<std::uint64_t>(dropped_cloud_count_));
  }

  cloud_pub_->publish(*cloud);
  ++published_cloud_count_;

  if (!publish_model_cloud_) {
    return;
  }

  robot_interfaces::msg::ModelCloud model_cloud;
  model_cloud.header = cloud->header;
  if (cloud == &transformed_cloud) {
    // outputCloud 返回 transformed_cloud 时可以移动，避免再复制一次大 payload。
    model_cloud.cloud = std::move(transformed_cloud);
  } else {
    model_cloud.cloud = std::move(processed_source_cloud);
  }
  model_cloud.cloud_type = cloud_type_;
  model_cloud.cloud_id = cloud_id_++;
  model_cloud_pub_->publish(std::move(model_cloud));
}

}  // namespace mapping_runtime::lidar

#ifndef MAPPING_RUNTIME_LIDAR_DISABLE_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mapping_runtime::lidar::FastLivoBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
