#include "cloud_fusion_pkg/cloud_fusion_node.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>

#include "pcl/filters/statistical_outlier_removal.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"

namespace cloud_fusion_pkg
{

namespace
{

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
  const pcl::PointCloud<pcl::PointXYZ> & input,
  double min_range_m,
  double max_range_m,
  bool apply_range_limits,
  double origin_x,
  double origin_y,
  double origin_z)
{
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  output->reserve(input.size());

  // 用平方距离比较可以少做一次 sqrt；origin 支持不在点云坐标原点的传感器安装位。
  const auto safe_min = std::max(0.0, min_range_m);
  const auto min_range_sq = apply_range_limits ?
    static_cast<float>(safe_min * safe_min) :
    0.0F;
  const auto max_range_sq = apply_range_limits && max_range_m > 0.0 ?
    static_cast<float>(max_range_m * max_range_m) :
    std::numeric_limits<float>::infinity();
  const auto origin_x_f = static_cast<float>(origin_x);
  const auto origin_y_f = static_cast<float>(origin_y);
  const auto origin_z_f = static_cast<float>(origin_z);

  for (const auto & point : input.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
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
  output->height = 1U;
  output->is_dense = false;
  return output;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr voxelFilteredCloud(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & input,
  double leaf_size_m)
{
  // leaf_size <= 0 作为配置上的“关闭降采样”，直接复用输入云减少拷贝。
  if (leaf_size_m <= 0.0 || input->size() <= 1U) {
    return input;
  }

  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(input);
  const auto leaf = static_cast<float>(leaf_size_m);
  filter.setLeafSize(leaf, leaf, leaf);
  filter.filter(*output);
  output->is_dense = false;
  return output;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr statisticalFilteredCloud(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & input,
  bool enabled,
  int mean_k,
  double stddev_mul_thresh)
{
  if (!enabled || input->size() <= static_cast<std::size_t>(mean_k)) {
    return input;
  }

  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::StatisticalOutlierRemoval<pcl::PointXYZ> filter;
  filter.setInputCloud(input);
  filter.setMeanK(mean_k);
  filter.setStddevMulThresh(stddev_mul_thresh);
  filter.filter(*output);
  output->is_dense = false;
  return output;
}

}  // namespace

CloudFusionNode::CloudFusionNode(const rclcpp::NodeOptions & options)
: Node("cloud_fusion_node", options),
  sync_policy_(declare_parameter<double>("max_sync_interval_sec", 0.1)),
  has_camera_cloud_(false),
  lidar_received_count_(0),
  camera_received_count_(0),
  fused_published_count_(0),
  unmatched_lidar_count_(0),
  cloud_id_(0)
{
  const auto lidar_cloud_topic =
    declare_parameter<std::string>("lidar_cloud_topic", "/fusion/cloud");
  const auto camera_cloud_topic =
    declare_parameter<std::string>("camera_cloud_topic", "/depth_camera/points");
  const auto output_cloud_topic =
    declare_parameter<std::string>("output_cloud_topic", "/fusion/cloud/fused");
  const auto output_model_cloud_topic =
    declare_parameter<std::string>("output_model_cloud_topic", "/model/cloud");

  output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
  cloud_type_ = declare_parameter<std::string>("cloud_type", "fused_cloud");
  enable_camera_fusion_ = declare_parameter<bool>("enable_camera_fusion", true);
  publish_model_cloud_ = declare_parameter<bool>("publish_model_cloud", false);
  lidar_min_range_m_ = declare_parameter<double>("lidar_min_range_m", 0.1);
  lidar_max_range_m_ = declare_parameter<double>("lidar_max_range_m", 120.0);
  camera_min_range_m_ = declare_parameter<double>("camera_min_range_m", 0.2);
  camera_max_range_m_ = declare_parameter<double>("camera_max_range_m", 8.0);
  lidar_range_origin_frame_id_ =
    declare_parameter<std::string>("lidar_range_origin_frame_id", "lidar_link");
  camera_range_origin_frame_id_ =
    declare_parameter<std::string>("camera_range_origin_frame_id", "camera_depth_frame");
  fusion_voxel_leaf_size_m_ = declare_parameter<double>("fusion_voxel_leaf_size_m", 0.05);
  enable_statistical_outlier_removal_ =
    declare_parameter<bool>("enable_statistical_outlier_removal", true);
  sor_mean_k_ = declare_parameter<int>("sor_mean_k", 12);
  sor_stddev_mul_thresh_ = declare_parameter<double>("sor_stddev_mul_thresh", 1.0);
  statistics_log_period_sec_ = declare_parameter<double>("statistics_log_period_sec", 5.0);

  lidar_min_range_m_ = std::max(0.0, lidar_min_range_m_);
  camera_min_range_m_ = std::max(0.0, camera_min_range_m_);
  if (lidar_max_range_m_ > 0.0 && lidar_max_range_m_ <= lidar_min_range_m_) {
    RCLCPP_WARN(get_logger(), "lidar_max_range_m <= lidar_min_range_m，已关闭激光最大距离过滤。");
    lidar_max_range_m_ = 0.0;
  }
  if (camera_max_range_m_ > 0.0 && camera_max_range_m_ <= camera_min_range_m_) {
    RCLCPP_WARN(get_logger(), "camera_max_range_m <= camera_min_range_m，已关闭相机最大距离过滤。");
    camera_max_range_m_ = 0.0;
  }
  fusion_voxel_leaf_size_m_ = std::max(0.0, fusion_voxel_leaf_size_m_);
  sor_mean_k_ = std::max(3, sor_mean_k_);
  sor_stddev_mul_thresh_ = std::max(0.1, sor_stddev_mul_thresh_);
  statistics_log_period_sec_ = std::max(0.0, statistics_log_period_sec_);

  transformer_ = std::make_unique<CloudTransformer>(*this);

  const auto qos = rclcpp::SensorDataQoS();
  fused_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_cloud_topic, qos);

  if (publish_model_cloud_) {
    model_cloud_pub_ = create_publisher<robot_interfaces::msg::ModelCloud>(
      output_model_cloud_topic, qos);
  }

  lidar_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    lidar_cloud_topic,
    qos,
    std::bind(&CloudFusionNode::lidarCloudCallback, this, std::placeholders::_1));

  if (enable_camera_fusion_) {
    camera_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      camera_cloud_topic,
      qos,
      std::bind(&CloudFusionNode::cameraCloudCallback, this, std::placeholders::_1));
  }

  RCLCPP_INFO(
    get_logger(),
    "Cloud fusion started: lidar='%s', camera='%s', output='%s'",
    lidar_cloud_topic.c_str(),
    enable_camera_fusion_ ? camera_cloud_topic.c_str() : "(disabled)",
    output_cloud_topic.c_str());
  RCLCPP_INFO(
    get_logger(),
    "fusion voxel=%.3f, sor=%s(k=%d,std=%.2f), lidar_range=[%.2f, %.2f]@'%s', camera_range=[%.2f, %.2f]@'%s'",
    fusion_voxel_leaf_size_m_,
    enable_statistical_outlier_removal_ ? "true" : "false",
    sor_mean_k_,
    sor_stddev_mul_thresh_,
    lidar_min_range_m_,
    lidar_max_range_m_,
    lidar_range_origin_frame_id_.empty() ? "<cloud_origin>" : lidar_range_origin_frame_id_.c_str(),
    camera_min_range_m_,
    camera_max_range_m_,
    camera_range_origin_frame_id_.empty() ? "<cloud_origin>" : camera_range_origin_frame_id_.c_str());
}

void CloudFusionNode::cameraCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  ++camera_received_count_;
  std::lock_guard<std::mutex> lock(camera_mutex_);
  latest_camera_cloud_ = *msg;
  has_camera_cloud_ = true;
}

bool CloudFusionNode::mergeCloudsAsXYZ(
  const sensor_msgs::msg::PointCloud2 & lidar_cloud,
  const sensor_msgs::msg::PointCloud2 & camera_cloud,
  sensor_msgs::msg::PointCloud2 & fused_cloud)
{
  pcl::PointCloud<pcl::PointXYZ> lidar_xyz;
  pcl::PointCloud<pcl::PointXYZ> camera_xyz;

  if (!toXYZCloud(lidar_cloud, lidar_xyz)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert lidar cloud to XYZ for fusion.");
    return false;
  }

  if (!toXYZCloud(camera_cloud, camera_xyz)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert camera cloud to XYZ for fusion.");
    return false;
  }

  pcl::PointCloud<pcl::PointXYZ> merged;
  merged.reserve(lidar_xyz.size() + camera_xyz.size());
  merged += lidar_xyz;
  merged += camera_xyz;
  merged.width = static_cast<u32>(merged.size());
  merged.height = 1;
  merged.is_dense = false;

  auto merged_ptr = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(std::move(merged));
  // 先体素降采样再做统计滤波，降低 SOR 的邻域搜索成本。
  auto fused_ptr = voxelFilteredCloud(merged_ptr, fusion_voxel_leaf_size_m_);
  fused_ptr = statisticalFilteredCloud(
    fused_ptr,
    enable_statistical_outlier_removal_,
    sor_mean_k_,
    sor_stddev_mul_thresh_);

  pcl::toROSMsg(*fused_ptr, fused_cloud);
  fused_cloud.header = lidar_cloud.header;
  return true;
}

bool CloudFusionNode::rangeFilterCloudAsXYZ(
  const sensor_msgs::msg::PointCloud2 & input_cloud,
  double min_range_m,
  double max_range_m,
  const std::string & range_origin_frame_id,
  const char * source_name,
  sensor_msgs::msg::PointCloud2 & output_cloud)
{
  pcl::PointCloud<pcl::PointXYZ> input_xyz;
  if (!toXYZCloud(input_cloud, input_xyz)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert %s cloud to XYZ for range filtering.",
      source_name);
    return false;
  }

  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_z = 0.0;
  bool apply_range_limits = true;

  if (!range_origin_frame_id.empty()) {
    // 距离阈值应围绕真实传感器原点计算，而不是围绕输出坐标系原点计算。
    apply_range_limits = transformer_->lookupFrameOrigin(
      input_cloud.header.frame_id,
      range_origin_frame_id,
      input_cloud.header.stamp,
      origin_x,
      origin_y,
      origin_z);
    if (!apply_range_limits) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Cannot resolve %s range origin frame '%s' in cloud frame '%s'; skipping distance limits.",
        source_name,
        range_origin_frame_id.c_str(),
        input_cloud.header.frame_id.c_str());
    }
  }

  const auto filtered = rangeFilteredCloud(
    input_xyz,
    min_range_m,
    max_range_m,
    apply_range_limits,
    origin_x,
    origin_y,
    origin_z);
  pcl::toROSMsg(*filtered, output_cloud);
  output_cloud.header = input_cloud.header;
  return true;
}

bool CloudFusionNode::postprocessSingleCloudAsXYZ(
  const sensor_msgs::msg::PointCloud2 & input_cloud,
  sensor_msgs::msg::PointCloud2 & output_cloud)
{
  pcl::PointCloud<pcl::PointXYZ> input_xyz;
  if (!toXYZCloud(input_cloud, input_xyz)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert single-source cloud to XYZ.");
    return false;
  }

  auto working = rangeFilteredCloud(input_xyz, 0.0, 0.0, false, 0.0, 0.0, 0.0);
  working = voxelFilteredCloud(working, fusion_voxel_leaf_size_m_);
  working = statisticalFilteredCloud(
    working,
    enable_statistical_outlier_removal_,
    sor_mean_k_,
    sor_stddev_mul_thresh_);

  pcl::toROSMsg(*working, output_cloud);
  output_cloud.header = input_cloud.header;
  return true;
}

void CloudFusionNode::lidarCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  ++lidar_received_count_;

  sensor_msgs::msg::PointCloud2 range_filtered_lidar;
  const auto * lidar_input = msg.get();
  if (rangeFilterCloudAsXYZ(
      *msg,
      lidar_min_range_m_,
      lidar_max_range_m_,
      lidar_range_origin_frame_id_,
      "lidar",
      range_filtered_lidar))
  {
    lidar_input = &range_filtered_lidar;
  }

  sensor_msgs::msg::PointCloud2 lidar_cloud;
  if (!transformer_->transform(*lidar_input, output_frame_id_, lidar_cloud)) {
    return;
  }

  sensor_msgs::msg::PointCloud2 camera_snapshot;
  bool use_camera = false;

  if (enable_camera_fusion_) {
    // 只在互斥区里复制最新相机帧；后续 TF 和 PCL 处理都使用快照，避免阻塞相机回调。
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (has_camera_cloud_) {
      const rclcpp::Time lidar_stamp(msg->header.stamp);
      const rclcpp::Time camera_stamp(latest_camera_cloud_.header.stamp);
      if (sync_policy_.isWithinTolerance(lidar_stamp, camera_stamp)) {
        camera_snapshot = latest_camera_cloud_;
        use_camera = true;
      }
    }
  }
  if (enable_camera_fusion_ && !use_camera) {
    ++unmatched_lidar_count_;
  }

  sensor_msgs::msg::PointCloud2 output_cloud;
  if (use_camera) {
    sensor_msgs::msg::PointCloud2 range_filtered_camera;
    sensor_msgs::msg::PointCloud2 transformed_camera;
    // 相机和雷达分别先按各自原点过滤，再统一变换到雷达输出帧做融合。
    if (rangeFilterCloudAsXYZ(
          camera_snapshot,
          camera_min_range_m_,
          camera_max_range_m_,
          camera_range_origin_frame_id_,
          "camera",
          range_filtered_camera) &&
        transformer_->transform(range_filtered_camera, lidar_cloud.header.frame_id, transformed_camera) &&
        mergeCloudsAsXYZ(lidar_cloud, transformed_camera, output_cloud))
    {
      output_cloud.header.stamp = msg->header.stamp;
      output_cloud.header.frame_id = lidar_cloud.header.frame_id;
    } else {
      // 相机侧失败不影响主雷达链路，退化为单源点云输出。
      if (!postprocessSingleCloudAsXYZ(lidar_cloud, output_cloud)) {
        output_cloud = std::move(lidar_cloud);
      }
    }
  } else {
    if (!postprocessSingleCloudAsXYZ(lidar_cloud, output_cloud)) {
      output_cloud = std::move(lidar_cloud);
    }
  }

  fused_cloud_pub_->publish(output_cloud);
  ++fused_published_count_;
  if (statistics_log_period_sec_ > 0.0) {
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(statistics_log_period_sec_ * 1000.0)),
      "融合统计: lidar=%llu camera=%llu published=%llu unmatched_lidar=%llu output_points=%u",
      static_cast<unsigned long long>(lidar_received_count_),
      static_cast<unsigned long long>(camera_received_count_),
      static_cast<unsigned long long>(fused_published_count_),
      static_cast<unsigned long long>(unmatched_lidar_count_),
      output_cloud.width * output_cloud.height);
  }
  publishModelCloud(output_cloud);
}

void CloudFusionNode::publishModelCloud(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (!publish_model_cloud_ || !model_cloud_pub_) {
    return;
  }

  robot_interfaces::msg::ModelCloud model_cloud;
  model_cloud.header = cloud.header;
  model_cloud.cloud = cloud;
  model_cloud.cloud_type = cloud_type_;
  model_cloud.cloud_id = cloud_id_++;
  model_cloud_pub_->publish(std::move(model_cloud));
}

}  // namespace cloud_fusion_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cloud_fusion_pkg::CloudFusionNode>());
  rclcpp::shutdown();
  return 0;
}
