#include "cloud_processing_pkg/fast_lio_bridge_node.hpp"

#include <algorithm>
#include <cinttypes>
#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <utility>

#include "pcl/filters/statistical_outlier_removal.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace cloud_processing_pkg
{

namespace
{

constexpr double kPi = 3.141592653589793238462643383279502884;

bool toXYZCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  pcl::PointCloud<pcl::PointXYZ> & output)
{
  try {
    pcl::fromROSMsg(input, output);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

pcl::PointCloud<pcl::PointXYZ>::Ptr rangeFilteredCloud(
  const pcl::PointCloud<pcl::PointXYZ> & input, double min_range_m,
  double max_range_m, bool apply_range_limits, double origin_x,
  double origin_y, double origin_z)
{
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  output->reserve(input.size());

  // 使用平方距离过滤，既保留距离阈值语义，也避免给每个点计算 sqrt。
  const auto min_range_sq =
    apply_range_limits ?
    static_cast<float>(std::max(0.0, min_range_m) *
    std::max(0.0, min_range_m)) :
    0.0F;
  const auto max_range_sq =
    apply_range_limits && max_range_m > 0.0 ?
    static_cast<float>(max_range_m * max_range_m) :
    std::numeric_limits<float>::infinity();
  const auto origin_x_f = static_cast<float>(origin_x);
  const auto origin_y_f = static_cast<float>(origin_y);
  const auto origin_z_f = static_cast<float>(origin_z);

  for (const auto & point : input.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
      !std::isfinite(point.z))
    {
      continue;
    }

    const auto dx = point.x - origin_x_f;
    const auto dy = point.y - origin_y_f;
    const auto dz = point.z - origin_z_f;
    const auto range_sq = dx * dx + dy * dy + dz * dz;
    if (range_sq < min_range_sq || range_sq > max_range_sq) {
      continue;
    }

    output->push_back(point);
  }

  output->width = static_cast<u32>(output->size());
  output->height = 1;
  output->is_dense = false;
  return output;
}

template<typename PointT>
typename pcl::PointCloud<PointT>::Ptr filterHorizontalFov(
  const typename pcl::PointCloud<PointT>::ConstPtr & input_cloud,
  double center_deg,
  double fov_deg)
{
  auto output_cloud = std::make_shared<pcl::PointCloud<PointT>>();

  const double center_rad = std::remainder(center_deg * kPi / 180.0, 2.0 * kPi);
  const double half_fov_rad = (fov_deg * 0.5) * kPi / 180.0;

  output_cloud->header = input_cloud->header;
  output_cloud->reserve(input_cloud->size());

  for (const auto & point : input_cloud->points) {
    if (!std::isfinite(point.x) ||
      !std::isfinite(point.y) ||
      !std::isfinite(point.z))
    {
      continue;
    }

    const double yaw = std::atan2(point.y, point.x);
    // 归一化到 [-pi, pi]，保证中心角跨 180 度时也能正确过滤。
    const double diff = std::remainder(yaw - center_rad, 2.0 * kPi);

    if (std::abs(diff) <= half_fov_rad) {
      output_cloud->points.push_back(point);
    }
  }

  output_cloud->width = static_cast<u32>(output_cloud->points.size());
  output_cloud->height = 1U;
  output_cloud->is_dense = false;
  return output_cloud;
}

}  // namespace

FastLioBridgeNode::FastLioBridgeNode(const rclcpp::NodeOptions & options)
: Node("fast_lio_bridge_node", options), received_cloud_count_(0),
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
    declare_parameter<std::string>("cloud_type", "fast_lio_registered");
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
    get_logger(), "Bridging FAST-LIO2 cloud '%s' -> '%s'%s",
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
    "filtering=%s, range=[%.3f, %.3f]@'%s', horizontal_fov=%s(center=%.1f,"
    "width=%.1f), tf_timeout=%.3f, voxel=%.3f, sor=%s(k=%d,std=%.2f)",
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

const sensor_msgs::msg::PointCloud2 * FastLioBridgeNode::outputCloud(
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

bool FastLioBridgeNode::resolveRangeOrigin(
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

bool FastLioBridgeNode::preprocessCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  sensor_msgs::msg::PointCloud2 & output)
{
  if (!enable_filtering_) {
    output = input;
    return true;
  }

  pcl::PointCloud<pcl::PointXYZ> input_xyz;
  if (!toXYZCloud(input, input_xyz)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "无法把 FAST-LIO2 点云转换为 XYZ，已丢弃当前帧。");
    return false;
  }

  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_z = 0.0;
  const bool apply_range_limits =
    resolveRangeOrigin(input, origin_x, origin_y, origin_z);

  auto filtered = rangeFilteredCloud(
    input_xyz, min_range_m_, max_range_m_,
    apply_range_limits, origin_x, origin_y,
    origin_z);

  if (horizontal_fov_filter_enabled_ && horizontal_fov_deg_ < 360.0) {
    filtered = filterHorizontalFov<pcl::PointXYZ>(
      filtered,
      horizontal_fov_center_deg_,
      horizontal_fov_deg_);
  }

  if (filtered->empty()) {
    // 保留原始 header 和字段结构，只把数据清空，便于订阅端识别这是一帧有效的空结果。
    output = input;
    output.data.clear();
    output.width = 0U;
    output.height = 1U;
    output.row_step = 0U;
    return true;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr working = filtered;
  if (voxel_leaf_size_m_ > 0.0 && working->size() > 1U) {
    // 体素滤波先降低点数，再进入统计滤波，减少邻域搜索开销。
    auto downsampled = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
    voxel_filter.setInputCloud(working);
    const auto leaf = static_cast<float>(voxel_leaf_size_m_);
    voxel_filter.setLeafSize(leaf, leaf, leaf);
    voxel_filter.filter(*downsampled);
    downsampled->is_dense = false;
    working = downsampled;
  }

  if (outlier_filter_enabled_ &&
    working->size() > static_cast<std::size_t>(outlier_mean_k_))
  {
    auto denoised = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> outlier_filter;
    outlier_filter.setInputCloud(working);
    outlier_filter.setMeanK(outlier_mean_k_);
    outlier_filter.setStddevMulThresh(outlier_stddev_mul_thresh_);
    outlier_filter.filter(*denoised);
    denoised->is_dense = false;
    working = denoised;
  }

  pcl::toROSMsg(*working, output);
  output.header = input.header;
  return true;
}

void FastLioBridgeNode::cloudCallback(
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
      "FAST-LIO 桥接统计: in=%u out=%u process_ms=%.2f received=%" PRIu64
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

}  // namespace cloud_processing_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cloud_processing_pkg::FastLioBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
