#include "cloud_fusion_pkg/cloud_fusion_node.hpp"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "cloud_fusion_pkg/point_cloud_utils.hpp"

namespace cloud_fusion_pkg
{

namespace
{

GeometryFusionMode geometryModeFromString(const std::string & mode)
{
  if (mode == "legacy_centroid") {
    return GeometryFusionMode::kLegacyCentroid;
  }
  return GeometryFusionMode::kStructureAware;
}

const char * geometryModeName(GeometryFusionMode mode)
{
  return mode == GeometryFusionMode::kLegacyCentroid ?
         "legacy_centroid" :
         "structure_aware";
}

}  // namespace

CloudFusionNode::CloudFusionNode(const rclcpp::NodeOptions & options)
: Node("cloud_fusion_node", options),
  sync_policy_(declare_parameter<double>("max_sync_interval_sec", 0.1)),
  lidar_received_count_(0),
  camera_received_count_(0),
  fused_published_count_(0),
  unmatched_lidar_count_(0),
  unmatched_no_camera_count_(0),
  unmatched_out_of_sync_count_(0),
  camera_tf_failure_count_(0),
  fusion_failure_count_(0),
  camera_geometry_without_color_count_(0),
  boundary_witness_scan_count_(0),
  boundary_witness_conflict_count_(0),
  boundary_witness_adaptive_frame_count_(0),
  boundary_witness_suppressed_camera_count_(0),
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
  geometry_fusion_mode_ =
    declare_parameter<std::string>("geometry_fusion_mode", "structure_aware");
  enable_camera_fusion_ = declare_parameter<bool>("enable_camera_fusion", true);
  enable_camera_geometry_fusion_ =
    declare_parameter<bool>("enable_camera_geometry_fusion", true);
  publish_model_cloud_ = declare_parameter<bool>("publish_model_cloud", true);
  camera_buffer_size_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("camera_buffer_size", 5)));
  camera_buffer_max_age_sec_ =
    declare_parameter<double>("camera_buffer_max_age_sec", 1.0);
  lidar_min_range_m_ = declare_parameter<double>("lidar_min_range_m", 0.1);
  lidar_max_range_m_ = declare_parameter<double>("lidar_max_range_m", 120.0);
  camera_min_range_m_ = declare_parameter<double>("camera_min_range_m", 0.2);
  camera_max_range_m_ = declare_parameter<double>("camera_max_range_m", 8.0);
  lidar_origin_frame_ =
    declare_parameter<std::string>("lidar_range_origin_frame_id", "lidar_link");
  camera_origin_frame_ =
    declare_parameter<std::string>("camera_range_origin_frame_id", "camera_depth_frame");
  voxel_size_m_ = declare_parameter<double>("fusion_voxel_leaf_size_m", 0.05);
  min_lidar_pts_ = declare_parameter<int>("min_lidar_voxel_points", 1);
  min_color_pts_ = declare_parameter<int>("min_color_voxel_points", 2);
  min_camera_geometry_pts_ =
    declare_parameter<int>("min_camera_geometry_voxel_points", 4);
  color_search_radius_ = declare_parameter<int>("color_voxel_neighbor_radius", 1);
  max_color_stddev_ = declare_parameter<double>("max_color_stddev", 55.0);
  max_sensor_offset_m_ = declare_parameter<double>("max_sensor_centroid_offset_m", 0.15);
  color_time_tol_sec_ = declare_parameter<double>("color_time_tolerance_sec", 0.1);
  min_color_conf_ = declare_parameter<double>("min_color_confidence", 0.08);
  camera_geometry_weight_ = declare_parameter<double>("camera_geometry_weight", 0.20);
  camera_only_min_conf_ = declare_parameter<double>("camera_only_min_confidence", 0.30);
  structure_min_points_ = declare_parameter<int>("structure_min_points", 6);
  structure_planarity_ratio_threshold_ =
    declare_parameter<double>("structure_planarity_ratio_threshold", 6.0);
  structure_plane_residual_tolerance_m_ =
    declare_parameter<double>("structure_plane_residual_tolerance_m", 0.03);
  sor_enabled_ =
    declare_parameter<bool>("enable_statistical_outlier_removal", true);
  sor_mean_k_ = declare_parameter<int>("sor_mean_k", 12);
  sor_stddev_ = declare_parameter<double>("sor_stddev_mul_thresh", 1.0);
  log_period_sec_ = declare_parameter<double>("statistics_log_period_sec", 5.0);
  enable_boundary_witness_mesh_ =
    declare_parameter<bool>("enable_boundary_witness_mesh", true);
  boundary_witness_axis_ = declare_parameter<std::string>("boundary_witness_axis", "x");
  boundary_witness_frame_stride_ = declare_parameter<int>("boundary_witness_frame_stride", 10);
  boundary_witness_eps_boundary_m_ =
    declare_parameter<double>("boundary_witness_eps_boundary_m", 0.05);
  boundary_witness_eps_resource_ =
    declare_parameter<double>("boundary_witness_eps_resource", 0.03);
  boundary_witness_shared_capacity_ =
    declare_parameter<double>("boundary_witness_shared_capacity", 1.25);
  boundary_witness_min_gap_m_ = declare_parameter<double>("boundary_witness_min_gap_m", 0.02);
  boundary_witness_weak_safety_threshold_ =
    declare_parameter<double>("boundary_witness_weak_safety_threshold", 0.12);
  boundary_witness_resource_points_ =
    declare_parameter<double>("boundary_witness_resource_point_capacity", 120000.0);
  boundary_witness_min_support_points_ =
    declare_parameter<double>("boundary_witness_min_support_points", 1000.0);
  boundary_witness_shrink_ratio_ =
    declare_parameter<double>("boundary_witness_separator_shrink_ratio", 0.72);
  boundary_witness_log_period_sec_ =
    declare_parameter<double>("boundary_witness_log_period_sec", 5.0);
  boundary_witness_adaptive_control_ =
    declare_parameter<bool>("boundary_witness_adaptive_control", true);
  boundary_witness_adaptive_cooldown_frames_ =
    declare_parameter<int>("boundary_witness_adaptive_cooldown_frames", 5);
  boundary_witness_conflict_min_conf_multiplier_ =
    declare_parameter<double>("boundary_witness_conflict_min_conf_multiplier", 2.5);
  boundary_witness_conflict_sensor_gap_multiplier_ =
    declare_parameter<double>("boundary_witness_conflict_sensor_gap_multiplier", 0.65);
  boundary_witness_hard_skip_shrink_m_ =
    declare_parameter<double>("boundary_witness_hard_skip_shrink_m", 0.50);
  boundary_witness_hard_skip_resource_ =
    declare_parameter<double>("boundary_witness_hard_skip_resource", 1.80);
  const double tf_lookup_timeout_sec =
    std::max(0.0, declare_parameter<double>("tf_lookup_timeout_sec", 0.05));

  if (geometry_fusion_mode_ != "structure_aware" && geometry_fusion_mode_ != "legacy_centroid") {
    RCLCPP_WARN(
      get_logger(),
      "geometry_fusion_mode must be structure_aware or legacy_centroid; falling back to "
      "structure_aware.");
    geometry_fusion_mode_ = "structure_aware";
  }
  lidar_min_range_m_ = std::max(0.0, lidar_min_range_m_);
  camera_min_range_m_ = std::max(0.0, camera_min_range_m_);
  camera_buffer_max_age_sec_ = std::max(0.0, camera_buffer_max_age_sec_);
  if (lidar_max_range_m_ > 0.0 && lidar_max_range_m_ <= lidar_min_range_m_) {
    RCLCPP_WARN(get_logger(), "lidar_max_range_m <= lidar_min_range_m，已关闭激光最大距离过滤。");
    lidar_max_range_m_ = 0.0;
  }
  if (camera_max_range_m_ > 0.0 && camera_max_range_m_ <= camera_min_range_m_) {
    RCLCPP_WARN(get_logger(), "camera_max_range_m <= camera_min_range_m，已关闭相机最大距离过滤。");
    camera_max_range_m_ = 0.0;
  }
  voxel_size_m_ = std::max(0.0, voxel_size_m_);
  min_lidar_pts_ = std::max(1, min_lidar_pts_);
  min_color_pts_ = std::max(1, min_color_pts_);
  min_camera_geometry_pts_ = std::max(1, min_camera_geometry_pts_);
  color_search_radius_ = std::clamp(color_search_radius_, 0, 2);
  max_color_stddev_ = std::max(0.0, max_color_stddev_);
  max_sensor_offset_m_ = std::max(0.0, max_sensor_offset_m_);
  color_time_tol_sec_ = std::max(0.0, color_time_tol_sec_);
  min_color_conf_ = std::clamp(min_color_conf_, 0.0, 1.0);
  camera_geometry_weight_ = std::clamp(camera_geometry_weight_, 0.0, 0.5);
  camera_only_min_conf_ = std::clamp(camera_only_min_conf_, 0.0, 1.0);
  structure_min_points_ = std::max(1, structure_min_points_);
  structure_planarity_ratio_threshold_ = std::max(0.0, structure_planarity_ratio_threshold_);
  structure_plane_residual_tolerance_m_ =
    std::max(0.0, structure_plane_residual_tolerance_m_);
  if (voxel_size_m_ <= 0.0) {
    RCLCPP_WARN(
      get_logger(),
      "fusion_voxel_leaf_size_m <= 0; voxel fusion is disabled and input geometry "
      "will pass through.");
  }
  sor_mean_k_ = std::max(3, sor_mean_k_);
  sor_stddev_ = std::max(0.1, sor_stddev_);
  log_period_sec_ = std::max(0.0, log_period_sec_);
  if (boundary_witness_axis_ != "x" && boundary_witness_axis_ != "y" &&
    boundary_witness_axis_ != "z" && boundary_witness_axis_ != "X" &&
    boundary_witness_axis_ != "Y" && boundary_witness_axis_ != "Z")
  {
    RCLCPP_WARN(
      get_logger(),
      "boundary_witness_axis must be x/y/z; falling back to x.");
    boundary_witness_axis_ = "x";
  }
  boundary_witness_frame_stride_ = std::max(1, boundary_witness_frame_stride_);
  boundary_witness_eps_boundary_m_ = std::max(0.0, boundary_witness_eps_boundary_m_);
  boundary_witness_eps_resource_ = std::max(0.0, boundary_witness_eps_resource_);
  boundary_witness_shared_capacity_ = std::max(0.01, boundary_witness_shared_capacity_);
  boundary_witness_min_gap_m_ = std::max(0.0, boundary_witness_min_gap_m_);
  boundary_witness_weak_safety_threshold_ =
    std::clamp(boundary_witness_weak_safety_threshold_, 0.0, 1.0);
  boundary_witness_resource_points_ = std::max(1.0, boundary_witness_resource_points_);
  boundary_witness_min_support_points_ = std::max(1.0, boundary_witness_min_support_points_);
  boundary_witness_shrink_ratio_ = std::clamp(boundary_witness_shrink_ratio_, 0.1, 1.0);
  boundary_witness_log_period_sec_ = std::max(0.0, boundary_witness_log_period_sec_);
  boundary_witness_adaptive_cooldown_frames_ =
    std::max(0, boundary_witness_adaptive_cooldown_frames_);
  boundary_witness_conflict_min_conf_multiplier_ =
    std::max(1.0, boundary_witness_conflict_min_conf_multiplier_);
  boundary_witness_conflict_sensor_gap_multiplier_ =
    std::clamp(boundary_witness_conflict_sensor_gap_multiplier_, 0.05, 1.0);
  boundary_witness_hard_skip_shrink_m_ = std::max(0.0, boundary_witness_hard_skip_shrink_m_);
  boundary_witness_hard_skip_resource_ = std::max(0.0, boundary_witness_hard_skip_resource_);
  boundary_witness_cooldown_remaining_ = 0;

  transformer_ = std::make_unique<CloudTransformer>(*this, tf_lookup_timeout_sec);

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

  const auto geometry_mode = geometryModeFromString(geometry_fusion_mode_);
  RCLCPP_INFO(
    get_logger(),
    "Cloud fusion started: lidar='%s', camera='%s', output='%s'",
    lidar_cloud_topic.c_str(),
    enable_camera_fusion_ ? camera_cloud_topic.c_str() : "(disabled)",
    output_cloud_topic.c_str());
  RCLCPP_INFO(
    get_logger(),
    "fusion mode='voxel_meta_dual_geometry', geometry_mode='%s', voxel=%.3f, lidar_min=%d, "
    "color_min=%d, camera_geom=%s(min=%d,weight=%.2f,only_conf=%.2f), "
    "color_radius=%d, max_color_std=%.1f, max_sensor_offset=%.3f, "
    "time_tol=%.3f, min_conf=%.2f, structure(min=%d,ratio=%.2f,residual=%.3f), "
    "camera_buffer=%zu(age=%.2f), sor=%s(k=%d,std=%.2f), tf_timeout=%.3f, "
    "lidar_range=[%.2f, %.2f]@'%s', camera_range=[%.2f, %.2f]@'%s'",
    geometryModeName(geometry_mode),
    voxel_size_m_,
    min_lidar_pts_,
    min_color_pts_,
    enable_camera_geometry_fusion_ ? "true" : "false",
    min_camera_geometry_pts_,
    camera_geometry_weight_,
    camera_only_min_conf_,
    color_search_radius_,
    max_color_stddev_,
    max_sensor_offset_m_,
    color_time_tol_sec_,
    min_color_conf_,
    structure_min_points_,
    structure_planarity_ratio_threshold_,
    structure_plane_residual_tolerance_m_,
    camera_buffer_size_,
    camera_buffer_max_age_sec_,
    sor_enabled_ ? "true" : "false",
    sor_mean_k_,
    sor_stddev_,
    tf_lookup_timeout_sec,
    lidar_min_range_m_,
    lidar_max_range_m_,
    lidar_origin_frame_.empty() ? "<cloud_origin>" : lidar_origin_frame_.c_str(),
    camera_min_range_m_,
    camera_max_range_m_,
    camera_origin_frame_.empty() ? "<cloud_origin>" : camera_origin_frame_.c_str());
  RCLCPP_INFO(
    get_logger(),
    "boundary witness mesh=%s(axis=%s,stride=%d,epsB=%.3f,epsR=%.3f,capacity=%.2f,min_gap=%.3f,"
    "adaptive=%s)",
    enable_boundary_witness_mesh_ ? "enabled" : "disabled",
    boundary_witness_axis_.c_str(),
    boundary_witness_frame_stride_,
    boundary_witness_eps_boundary_m_,
    boundary_witness_eps_resource_,
    boundary_witness_shared_capacity_,
    boundary_witness_min_gap_m_,
    boundary_witness_adaptive_control_ ? "true" : "false");
}

void CloudFusionNode::cameraCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  ++camera_received_count_;
  if (!msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(camera_mutex_);
  camera_cloud_buffer_.push_back(std::move(msg));
  while (camera_cloud_buffer_.size() > camera_buffer_size_) {
    camera_cloud_buffer_.pop_front();
  }
}

bool CloudFusionNode::mergeClouds(
  const sensor_msgs::msg::PointCloud2 & lidar_cloud,
  const sensor_msgs::msg::PointCloud2 & camera_cloud,
  double camera_time_offset_sec,
  const BoundaryWitnessAdaptiveControls & boundary_decision,
  sensor_msgs::msg::PointCloud2 & fused_cloud)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar_xyzrgb;
  pcl::PointCloud<pcl::PointXYZRGB> camera_xyzrgb;
  if (!toXYZRGBCloud(lidar_cloud, lidar_xyzrgb)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert lidar cloud to XYZRGB for fusion.");
    return false;
  }

  FusionTuning tuning;
  tuning.voxel = voxel_size_m_;
  tuning.min_lidar = static_cast<u32>(min_lidar_pts_);
  tuning.min_color = static_cast<u32>(min_color_pts_);
  tuning.enable_camera_geometry = enable_camera_geometry_fusion_;
  tuning.min_camera_geometry = static_cast<u32>(min_camera_geometry_pts_);
  tuning.color_radius = color_search_radius_;
  tuning.max_color_std = max_color_stddev_;
  tuning.max_sensor_gap = max_sensor_offset_m_;
  tuning.frame_score = timeScore(camera_time_offset_sec, color_time_tol_sec_);
  tuning.min_conf = min_color_conf_;
  tuning.camera_geometry_weight = camera_geometry_weight_;
  tuning.camera_only_min_conf = camera_only_min_conf_;
  tuning.geometry_mode = geometryModeFromString(geometry_fusion_mode_);
  tuning.structure_min_points = static_cast<u32>(structure_min_points_);
  tuning.structure_planarity_ratio_threshold = structure_planarity_ratio_threshold_;
  tuning.structure_plane_residual_tolerance_m = structure_plane_residual_tolerance_m_;
  tuning = applyBoundaryWitnessAdaptiveControls(tuning, boundary_decision);

  if (boundary_decision.adaptive) {
    RCLCPP_DEBUG_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
      "BWM adaptive fusion: min_conf=%.3f sensor_gap=%.3f frame_score=%.3f reason='%s'",
      tuning.min_conf,
      tuning.max_sensor_gap,
      tuning.frame_score,
      boundary_decision.reason.c_str());
  }

  const pcl::PointCloud<pcl::PointXYZRGB> * camera_ptr = nullptr;
  const bool need_camera_cloud =
    tuning.voxel <= 0.0 ||
    canUseCameraEvidence(tuning) ||
    (tuning.enable_camera_geometry && tuning.frame_score > 0.0);
  if (need_camera_cloud) {
    if (!toXYZRGBCloud(camera_cloud, camera_xyzrgb)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Cannot convert camera cloud to XYZRGB for fusion.");
      return false;
    }
    if (!hasRealColorSamples(camera_xyzrgb)) {
      ++camera_geometry_without_color_count_;
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Camera cloud has no RGB fields; using camera geometry only for this frame.");
    }
    camera_ptr = &camera_xyzrgb;
  }

  auto fused_ptr = buildVoxelFusionCloud(lidar_xyzrgb, camera_ptr, tuning);
  fused_ptr = outlierFilteredCloud(
    fused_ptr,
    sor_enabled_,
    sor_mean_k_,
    sor_stddev_);

  toROSMsgWithRealColorOnly(*fused_ptr, fused_cloud);
  fused_cloud.header = lidar_cloud.header;
  return true;
}

bool CloudFusionNode::rangeFilter(
  const sensor_msgs::msg::PointCloud2 & input_cloud,
  double min_range_m,
  double max_range_m,
  const std::string & origin_frame,
  const char * source_name,
  sensor_msgs::msg::PointCloud2 & output_cloud)
{
  pcl::PointCloud<pcl::PointXYZRGB> input_xyzrgb;
  if (!toXYZRGBCloud(input_cloud, input_xyzrgb)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert %s cloud to XYZRGB for range filtering.",
      source_name);
    return false;
  }

  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_z = 0.0;
  bool apply_range_limits = true;
  if (!origin_frame.empty()) {
    apply_range_limits = transformer_->lookupFrameOrigin(
      input_cloud.header.frame_id,
      origin_frame,
      input_cloud.header.stamp,
      origin_x,
      origin_y,
      origin_z);
    if (!apply_range_limits) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Cannot resolve %s range origin frame '%s' in cloud frame '%s'; skipping distance "
        "limits.",
        source_name,
        origin_frame.c_str(),
        input_cloud.header.frame_id.c_str());
    }
  }

  const auto filtered = rangeFilteredCloud(
    input_xyzrgb,
    min_range_m,
    max_range_m,
    apply_range_limits,
    origin_x,
    origin_y,
    origin_z);
  toROSMsgWithRealColorOnly(*filtered, output_cloud);
  output_cloud.header = input_cloud.header;
  return true;
}

bool CloudFusionNode::postprocessSingle(
  const sensor_msgs::msg::PointCloud2 & input_cloud,
  sensor_msgs::msg::PointCloud2 & output_cloud)
{
  pcl::PointCloud<pcl::PointXYZRGB> input_xyzrgb;
  if (!toXYZRGBCloud(input_cloud, input_xyzrgb)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert single-source cloud to XYZRGB.");
    return false;
  }

  FusionTuning tuning;
  tuning.voxel = voxel_size_m_;
  tuning.min_lidar = static_cast<u32>(min_lidar_pts_);
  tuning.min_color = static_cast<u32>(min_color_pts_);
  tuning.enable_camera_geometry = false;
  tuning.min_camera_geometry = static_cast<u32>(min_camera_geometry_pts_);
  tuning.color_radius = color_search_radius_;
  tuning.max_color_std = max_color_stddev_;
  tuning.max_sensor_gap = max_sensor_offset_m_;
  tuning.frame_score = 1.0;
  tuning.min_conf = min_color_conf_;
  tuning.camera_geometry_weight = camera_geometry_weight_;
  tuning.camera_only_min_conf = camera_only_min_conf_;
  tuning.geometry_mode = geometryModeFromString(geometry_fusion_mode_);
  tuning.structure_min_points = static_cast<u32>(structure_min_points_);
  tuning.structure_planarity_ratio_threshold = structure_planarity_ratio_threshold_;
  tuning.structure_plane_residual_tolerance_m = structure_plane_residual_tolerance_m_;

  auto working = buildVoxelFusionCloud(input_xyzrgb, nullptr, tuning);
  working = outlierFilteredCloud(
    working,
    sor_enabled_,
    sor_mean_k_,
    sor_stddev_);

  toROSMsgWithRealColorOnly(*working, output_cloud);
  output_cloud.header = input_cloud.header;
  return true;
}

void CloudFusionNode::lidarCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  const auto callback_start = std::chrono::steady_clock::now();
  ++lidar_received_count_;

  sensor_msgs::msg::PointCloud2 range_filtered_lidar;
  const auto * lidar_input = msg.get();
  if (rangeFilter(
      *msg,
      lidar_min_range_m_,
      lidar_max_range_m_,
      lidar_origin_frame_,
      "lidar",
      range_filtered_lidar))
  {
    lidar_input = &range_filtered_lidar;
  }

  sensor_msgs::msg::PointCloud2 transformed_lidar;
  const sensor_msgs::msg::PointCloud2 * lidar_cloud = lidar_input;
  if (!output_frame_id_.empty() && lidar_input->header.frame_id != output_frame_id_) {
    if (!transformer_->transform(*lidar_input, output_frame_id_, transformed_lidar)) {
      return;
    }
    lidar_cloud = &transformed_lidar;
  }

  sensor_msgs::msg::PointCloud2::ConstSharedPtr camera_snapshot;
  bool use_camera = false;
  double camera_time_offset_sec = 0.0;
  if (enable_camera_fusion_) {
    std::lock_guard<std::mutex> lock(camera_mutex_);
    const rclcpp::Time lidar_stamp(msg->header.stamp);
    if (camera_buffer_max_age_sec_ > 0.0) {
      camera_cloud_buffer_.erase(
        std::remove_if(
          camera_cloud_buffer_.begin(),
          camera_cloud_buffer_.end(),
          [lidar_stamp, this](const auto & cloud) {
            if (!cloud) {
              return true;
            }
            const rclcpp::Time camera_stamp(cloud->header.stamp);
            return (lidar_stamp - camera_stamp).seconds() > camera_buffer_max_age_sec_;
          }),
        camera_cloud_buffer_.end());
    }

    if (camera_cloud_buffer_.empty()) {
      ++unmatched_no_camera_count_;
    } else {
      std::vector<rclcpp::Time> camera_stamps;
      camera_stamps.reserve(camera_cloud_buffer_.size());
      for (const auto & cloud : camera_cloud_buffer_) {
        camera_stamps.emplace_back(cloud->header.stamp);
      }

      const auto selected_index = sync_policy_.selectClosest(lidar_stamp, camera_stamps);
      if (selected_index.has_value()) {
        const auto & selected = camera_cloud_buffer_[*selected_index];
        const rclcpp::Time camera_stamp(selected->header.stamp);
        camera_time_offset_sec =
          std::abs(static_cast<double>((camera_stamp - lidar_stamp).nanoseconds())) * 1.0e-9;
        camera_snapshot = selected;
        use_camera = true;
      } else {
        ++unmatched_out_of_sync_count_;
      }
    }
  }
  if (enable_camera_fusion_ && !use_camera) {
    ++unmatched_lidar_count_;
  }

  sensor_msgs::msg::PointCloud2 output_cloud;
  sensor_msgs::msg::PointCloud2 boundary_camera_cloud;
  const sensor_msgs::msg::PointCloud2 * boundary_camera_cloud_ptr = nullptr;
  BoundaryWitnessAdaptiveControls boundary_decision;
  if (use_camera) {
    sensor_msgs::msg::PointCloud2 range_filtered_camera;
    sensor_msgs::msg::PointCloud2 transformed_camera;
    const bool camera_ready = rangeFilter(
      *camera_snapshot,
      camera_min_range_m_,
      camera_max_range_m_,
      camera_origin_frame_,
      "camera",
      range_filtered_camera) &&
      transformer_->transform(
      range_filtered_camera, lidar_cloud->header.frame_id,
      transformed_camera);
    if (!camera_ready) {
      ++camera_tf_failure_count_;
    }
    if (camera_ready) {
      boundary_camera_cloud = transformed_camera;
      boundary_camera_cloud_ptr = &boundary_camera_cloud;
      boundary_decision = analyzeBoundaryWitnessMesh(
        *lidar_cloud,
        boundary_camera_cloud_ptr,
        camera_time_offset_sec);
    }
    if (boundary_decision.suppress_camera) {
      ++boundary_witness_suppressed_camera_count_;
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
        "BWM suppressed camera fusion: suppressed=%" PRIu64 " reason='%s'",
        static_cast<std::uint64_t>(boundary_witness_suppressed_camera_count_),
        boundary_decision.reason.c_str());
      if (!postprocessSingle(*lidar_cloud, output_cloud)) {
        output_cloud = *lidar_cloud;
      }
    } else {
      const bool merged_with_camera =
        camera_ready &&
        mergeClouds(
        *lidar_cloud,
        transformed_camera,
        camera_time_offset_sec,
        boundary_decision,
        output_cloud);

      if (merged_with_camera) {
        output_cloud.header.stamp = msg->header.stamp;
        output_cloud.header.frame_id = lidar_cloud->header.frame_id;
      } else {
        if (camera_ready) {
          ++fusion_failure_count_;
        }
        if (!postprocessSingle(*lidar_cloud, output_cloud)) {
          output_cloud = *lidar_cloud;
        }
      }
    }
  } else {
    if (!postprocessSingle(*lidar_cloud, output_cloud)) {
      output_cloud = *lidar_cloud;
    }
  }

  fused_cloud_pub_->publish(output_cloud);
  ++fused_published_count_;
  const auto process_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - callback_start).count();
  if (log_period_sec_ > 0.0) {
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(log_period_sec_ * 1000.0)),
      "融合统计: lidar=%" PRIu64 " camera=%" PRIu64 " published=%" PRIu64
      " unmatched=%" PRIu64 "(none=%" PRIu64 ",sync=%" PRIu64 ")"
      " camera_tf_fail=%" PRIu64 " fusion_fail=%" PRIu64 " no_rgb=%" PRIu64
      " output_points=%u process_ms=%.2f bwm_adaptive=%" PRIu64
      " bwm_suppressed=%" PRIu64,
      static_cast<std::uint64_t>(lidar_received_count_),
      static_cast<std::uint64_t>(camera_received_count_),
      static_cast<std::uint64_t>(fused_published_count_),
      static_cast<std::uint64_t>(unmatched_lidar_count_),
      static_cast<std::uint64_t>(unmatched_no_camera_count_),
      static_cast<std::uint64_t>(unmatched_out_of_sync_count_),
      static_cast<std::uint64_t>(camera_tf_failure_count_),
      static_cast<std::uint64_t>(fusion_failure_count_),
      static_cast<std::uint64_t>(camera_geometry_without_color_count_),
      output_cloud.width * output_cloud.height,
      process_ms,
      static_cast<std::uint64_t>(boundary_witness_adaptive_frame_count_),
      static_cast<std::uint64_t>(boundary_witness_suppressed_camera_count_));
  }
  publishModelCloud(output_cloud);
}

BoundaryWitnessAdaptiveControls CloudFusionNode::analyzeBoundaryWitnessMesh(
  const sensor_msgs::msg::PointCloud2 & lidar_cloud,
  const sensor_msgs::msg::PointCloud2 * camera_cloud,
  double camera_time_offset_sec)
{
  BoundaryWitnessAdaptiveControls decision;
  if (!enable_boundary_witness_mesh_ || camera_cloud == nullptr) {
    return decision;
  }

  const bool scan_frame =
    boundary_witness_frame_stride_ <= 1 ||
    fused_published_count_ % static_cast<u64>(boundary_witness_frame_stride_) == 0U;
  if (!scan_frame) {
    if (boundary_witness_adaptive_control_ && boundary_witness_cooldown_remaining_ > 0) {
      decision = boundary_witness_last_decision_;
      decision.scanned = false;
      decision.adaptive = true;
      decision.reason = boundary_witness_last_decision_.reason + " (cooldown)";
      --boundary_witness_cooldown_remaining_;
      ++boundary_witness_adaptive_frame_count_;
      return decision;
    }
    return decision;
  }

  decision.scanned = true;
  std::vector<bw::EdgeNode> edges;
  std::map<int, int> default_plan;
  std::size_t camera_point_count = 0U;

  const auto lidar_summary = summarizeBoundaryWitnessCloud(
    lidar_cloud,
    boundary_witness_resource_points_,
    boundary_witness_min_support_points_,
    1.0);
  if (lidar_summary.valid) {
    bw::EdgeNode lidar_edge(0, "lidar", 1);
    addRuntimeBoundaryWitnessPlans(
      lidar_edge,
      lidar_summary.step,
      boundary_witness_axis_,
      boundary_witness_shrink_ratio_,
      boundary_witness_min_gap_m_,
      -1.0);
    default_plan[lidar_edge.id()] = 0;
    edges.push_back(lidar_edge);
  }

  const auto camera_safety_scale = timeScore(camera_time_offset_sec, color_time_tol_sec_);
  const auto camera_summary = summarizeBoundaryWitnessCloud(
    *camera_cloud,
    boundary_witness_resource_points_,
    boundary_witness_min_support_points_,
    camera_safety_scale);
  if (camera_summary.valid) {
    camera_point_count = camera_summary.point_count;
    bw::EdgeNode camera_edge(1, "camera", 1);
    addRuntimeBoundaryWitnessPlans(
      camera_edge,
      camera_summary.step,
      boundary_witness_axis_,
      boundary_witness_shrink_ratio_,
      boundary_witness_min_gap_m_,
      1.0);
    default_plan[camera_edge.id()] = 0;
    edges.push_back(camera_edge);
  }

  if (edges.size() < 2U) {
    return decision;
  }

  ++boundary_witness_scan_count_;
  std::vector<bw::WitnessSketch> sketches;
  sketches.reserve(edges.size());
  for (const auto & edge : edges) {
    sketches.push_back(
      edge.buildSoundSketch(
        default_plan.at(edge.id()),
        boundary_witness_eps_boundary_m_,
        boundary_witness_eps_resource_));
  }

  bw::CloudCoordinator coordinator(
    boundary_witness_shared_capacity_,
    boundary_witness_min_gap_m_,
    boundary_witness_weak_safety_threshold_);
  const auto conflicts = coordinator.detectConflicts(sketches);
  if (conflicts.empty()) {
    boundary_witness_cooldown_remaining_ = 0;
    boundary_witness_last_decision_ = BoundaryWitnessAdaptiveControls{};
    RCLCPP_DEBUG_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
      "Boundary Witness Mesh scan ok: scans=%" PRIu64 " lidar_points=%zu camera_points=%zu axis=%s",
      static_cast<std::uint64_t>(boundary_witness_scan_count_),
      lidar_summary.point_count,
      camera_point_count,
      boundary_witness_axis_.c_str());
    return decision;
  }

  decision.conflict = true;
  ++boundary_witness_conflict_count_;
  const auto frontier = coordinator.exactificationFrontier(conflicts);
  std::map<int, std::vector<bw::ExactWitness>> exacts;
  for (int edge_id : frontier) {
    for (const auto & edge : edges) {
      if (edge.id() == edge_id) {
        for (const auto & plan : edge.candidates()) {
          exacts[edge_id].push_back(edge.buildExactWitness(plan.plan_id));
        }
      }
    }
  }

  const auto policy = coordinator.synthesize(edges, conflicts, exacts, default_plan);
  const double resource_pressure = maxBoundaryWitnessResourcePressure(sketches);
  std::ostringstream cert_summary;
  for (std::size_t i = 0; i < conflicts.size(); ++i) {
    if (i > 0U) {
      cert_summary << "; ";
    }
    cert_summary << conflicts[i].edge_a << "v" << conflicts[i].edge_b << "@["
                 << bw::joinInts(conflicts[i].risky_steps) << "]";
  }

  decision.adaptive = boundary_witness_adaptive_control_;
  if (decision.adaptive) {
    decision.min_conf_multiplier = boundary_witness_conflict_min_conf_multiplier_;
    decision.sensor_gap_multiplier = boundary_witness_conflict_sensor_gap_multiplier_;
    decision.frame_score_multiplier = 0.75;
  }
  decision.objective = policy.objective;
  decision.total_shrink = policy.total_shrink;
  const double assignment_count = std::max<std::size_t>(1U, policy.assignments.size());
  const double avg_shrink = policy.feasible ? policy.total_shrink / assignment_count :
    std::numeric_limits<double>::infinity();
  decision.suppress_camera = decision.adaptive &&
    (!policy.feasible ||
    avg_shrink >= boundary_witness_hard_skip_shrink_m_ ||
    resource_pressure >= boundary_witness_hard_skip_resource_);

  std::ostringstream reason;
  reason << "certs={" << cert_summary.str() << "}, resource=" << resource_pressure
         << ", avg_shrink=" << avg_shrink;
  decision.reason = reason.str();

  if (decision.adaptive) {
    boundary_witness_last_decision_ = decision;
    boundary_witness_cooldown_remaining_ = boundary_witness_adaptive_cooldown_frames_;
    ++boundary_witness_adaptive_frame_count_;
  }

  if (policy.feasible) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
      "Boundary Witness Mesh conflict: scans=%" PRIu64 " conflicts=%" PRIu64
      " certs={%s}, exact_edges=%d, objective=%.3f, shrink=%.3f, resource=%.3f, "
      "adaptive=%s, suppress_camera=%s, assignments={%s}",
      static_cast<std::uint64_t>(boundary_witness_scan_count_),
      static_cast<std::uint64_t>(boundary_witness_conflict_count_),
      cert_summary.str().c_str(),
      policy.exact_messages,
      policy.objective,
      policy.total_shrink,
      resource_pressure,
      decision.adaptive ? "true" : "false",
      decision.suppress_camera ? "true" : "false",
      summarizeBoundaryWitnessAssignments(policy).c_str());
  } else {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
      "Boundary Witness Mesh conflict has no feasible separator: scans=%" PRIu64
      " conflicts=%" PRIu64 " certs={%s}",
      static_cast<std::uint64_t>(boundary_witness_scan_count_),
      static_cast<std::uint64_t>(boundary_witness_conflict_count_),
      cert_summary.str().c_str());
  }
  return decision;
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

#ifndef CLOUD_FUSION_PKG_DISABLE_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cloud_fusion_pkg::CloudFusionNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
