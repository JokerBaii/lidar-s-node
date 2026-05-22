#pragma once

#include <cstddef>
#include <memory>
#include <unordered_map>
#include <vector>

#include "mapping_runtime_pkg/common/types.hpp"

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

namespace mapping_runtime::fusion
{

/**
 * @brief 几何一致性判定模式。
 *
 * `kStructureAware` 默认启用 LiDAR 局部结构/平面判别；`kLegacyCentroid`
 * 保留旧的质心距离门控，便于回归对比和现场兜底。
 */
enum class GeometryFusionMode
{
  kStructureAware,
  kLegacyCentroid
};

struct VoxelKey
{
  i64 x = 0;
  i64 y = 0;
  i64 z = 0;

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelHash
{
  std::size_t operator()(const VoxelKey & key) const;
};

/**
 * @brief 体素级颜色统计。
 *
 * 只用于评价相机颜色证据是否稳定，不改变建模端输出合同。
 */
struct ColorStats
{
  double sum_r = 0.0;
  double sum_g = 0.0;
  double sum_b = 0.0;
  double sum_r2 = 0.0;
  double sum_g2 = 0.0;
  double sum_b2 = 0.0;
  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_z = 0.0;
  u32 count = 0U;

  void add(const pcl::PointXYZRGB & point);
  bool hasEnoughSamples(u32 min_pts) const;
  void averageColor(double & r, double & g, double & b) const;
  double colorStddev() const;
  double centroidDistanceSq(const pcl::PointXYZRGB & point) const;
};

/**
 * @brief 体素级几何统计。
 *
 * 除质心和方差外，也保留协方差交叉项，供结构感知模式做局部平面判别。
 */
struct GeometryStats
{
  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_z = 0.0;
  double sum_x2 = 0.0;
  double sum_y2 = 0.0;
  double sum_z2 = 0.0;
  double sum_xy = 0.0;
  double sum_xz = 0.0;
  double sum_yz = 0.0;
  u32 count = 0U;

  void add(const pcl::PointXYZRGB & point);
  bool hasEnoughSamples(u32 min_pts) const;
  pcl::PointXYZRGB centroid() const;
  double centroidDistanceSq(const pcl::PointXYZRGB & point) const;
  double spatialStddev() const;
};

struct VoxelCell
{
  GeometryStats lidar;
  GeometryStats camera_geometry;
  ColorStats camera;
};

using VoxelGrid = std::unordered_map<VoxelKey, VoxelCell, VoxelHash>;
using LidarVoxelKeys = std::vector<VoxelKey>;
using CameraVoxelKeys = std::vector<VoxelKey>;

struct MetaScore
{
  double support = 0.0;
  double geometry = 0.0;
  double color = 0.0;
  double time = 0.0;
  double confidence = 0.0;
};

/**
 * @brief 节点参数汇总后的融合调参快照。
 *
 * 该结构把节点参数和运行时风险门控统一收拢到算法核心，避免把 ROS 参数细节散落到
 * 结构拟合、颜色评分和 camera-only 判定逻辑里。
 */
struct FusionTuning
{
  double voxel = 0.05;
  u32 min_lidar = 1U;
  u32 min_color = 2U;
  bool enable_camera_geometry = true;
  u32 min_camera_geometry = 4U;
  int color_radius = 1;
  double max_color_std = 55.0;
  double max_sensor_gap = 0.15;
  double frame_score = 1.0;
  double min_conf = 0.08;
  double camera_geometry_weight = 0.20;
  double camera_only_min_conf = 0.30;
  GeometryFusionMode geometry_mode = GeometryFusionMode::kStructureAware;
  u32 structure_min_points = 6U;
  double structure_planarity_ratio_threshold = 6.0;
  double structure_plane_residual_tolerance_m = 0.03;
};

double timeScore(double offset_sec, double tolerance_sec);

/**
 * @brief 判断当前时间置信度下，相机颜色证据是否还有机会达到最小阈值。
 */
bool canUseCameraEvidence(const FusionTuning & tuning);

/**
 * @brief 构建 LiDAR 主导的融合点云。
 *
 * 输出内部仍使用 `PointXYZRGB` 表示颜色状态；当没有真实 RGB 证据时，后续发布层会
 * 将其退回为 XYZ，保持 `/fusion/cloud/fused` 与 `/model/cloud` 的兼容合同。
 */
pcl::PointCloud<pcl::PointXYZRGB>::Ptr buildVoxelFusionCloud(
  const pcl::PointCloud<pcl::PointXYZRGB> & lidar_cloud,
  const pcl::PointCloud<pcl::PointXYZRGB> * camera_cloud,
  const FusionTuning & tuning);

}  // namespace mapping_runtime::fusion
