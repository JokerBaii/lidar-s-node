#include "mapping_runtime_pkg/fusion/fusion_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Dense>

namespace mapping_runtime::fusion
{

namespace
{

struct StructureDescriptor
{
  bool sufficient = false;
  bool planar = false;
  pcl::PointXYZRGB centroid{};
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  double support = 0.0;
  double planarity_ratio = 0.0;
  double planarity_confidence = 0.0;
  double structure_confidence = 0.0;
  double spatial_stddev = std::numeric_limits<double>::infinity();
};

VoxelKey voxelKey(const pcl::PointXYZRGB & point, double inv_leaf)
{
  return VoxelKey{
    static_cast<i64>(std::floor(static_cast<double>(point.x) * inv_leaf)),
    static_cast<i64>(std::floor(static_cast<double>(point.y) * inv_leaf)),
    static_cast<i64>(std::floor(static_cast<double>(point.z) * inv_leaf))};
}

Eigen::Vector3d centroidVector(const GeometryStats & stats)
{
  if (stats.count == 0U) {
    return Eigen::Vector3d::Zero();
  }
  const auto inv = 1.0 / static_cast<double>(stats.count);
  return Eigen::Vector3d{
    stats.sum_x * inv,
    stats.sum_y * inv,
    stats.sum_z * inv};
}

Eigen::Matrix3d covarianceMatrix(const GeometryStats & stats)
{
  if (stats.count == 0U) {
    return Eigen::Matrix3d::Zero();
  }

  const auto inv = 1.0 / static_cast<double>(stats.count);
  const auto mean = centroidVector(stats);
  Eigen::Matrix3d second_moment = Eigen::Matrix3d::Zero();
  second_moment(0, 0) = stats.sum_x2 * inv;
  second_moment(1, 1) = stats.sum_y2 * inv;
  second_moment(2, 2) = stats.sum_z2 * inv;
  second_moment(0, 1) = stats.sum_xy * inv;
  second_moment(1, 0) = second_moment(0, 1);
  second_moment(0, 2) = stats.sum_xz * inv;
  second_moment(2, 0) = second_moment(0, 2);
  second_moment(1, 2) = stats.sum_yz * inv;
  second_moment(2, 1) = second_moment(1, 2);
  return second_moment - mean * mean.transpose();
}

StructureDescriptor describeStructure(
  const GeometryStats & stats,
  const FusionTuning & tuning)
{
  StructureDescriptor descriptor;
  if (stats.count == 0U) {
    return descriptor;
  }

  descriptor.centroid = stats.centroid();
  descriptor.spatial_stddev = stats.spatialStddev();
  descriptor.support = std::min(
    1.0,
    static_cast<double>(stats.count) /
    static_cast<double>(std::max<u32>(tuning.structure_min_points * 2U, 1U)));
  if (!stats.hasEnoughSamples(tuning.structure_min_points)) {
    return descriptor;
  }

  descriptor.sufficient = true;
  descriptor.covariance = covarianceMatrix(stats);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(descriptor.covariance);
  if (solver.info() != Eigen::Success) {
    return descriptor;
  }

  const auto eigenvalues = solver.eigenvalues().cwiseMax(0.0);
  const auto eigenvectors = solver.eigenvectors();
  const double smallest = eigenvalues(0);
  const double middle = eigenvalues(1);
  descriptor.normal = eigenvectors.col(0).normalized();
  descriptor.planarity_ratio = middle / std::max(smallest, 1.0e-9);
  if (tuning.structure_planarity_ratio_threshold <= 0.0) {
    descriptor.planarity_confidence = 1.0;
  } else if (descriptor.planarity_ratio > tuning.structure_planarity_ratio_threshold) {
    descriptor.planarity_confidence = std::clamp(
      descriptor.planarity_ratio / tuning.structure_planarity_ratio_threshold - 1.0,
      0.0,
      1.0);
  }

  const auto residual_limit = std::max(tuning.structure_plane_residual_tolerance_m, 1.0e-6);
  const auto flatness = std::clamp(1.0 - std::sqrt(smallest) / residual_limit, 0.0, 1.0);
  descriptor.planar =
    descriptor.planarity_ratio >= tuning.structure_planarity_ratio_threshold &&
    descriptor.planarity_confidence > 0.0 &&
    flatness > 0.0;
  descriptor.structure_confidence = descriptor.support *
    std::clamp(0.5 * descriptor.planarity_confidence + 0.5 * flatness, 0.0, 1.0);
  return descriptor;
}

double centroidConsistencyScore(
  const GeometryStats & camera,
  const pcl::PointXYZRGB & lidar_centroid,
  const FusionTuning & tuning)
{
  const auto dist_sq = camera.centroidDistanceSq(lidar_centroid);
  if (!std::isfinite(dist_sq)) {
    return 0.0;
  }

  if (tuning.max_sensor_gap > 0.0) {
    if (dist_sq > tuning.max_sensor_gap * tuning.max_sensor_gap) {
      return 0.0;
    }
    const auto sigma_sq = std::max(tuning.max_sensor_gap * tuning.max_sensor_gap, 1.0e-6);
    return std::exp(-0.5 * dist_sq / sigma_sq);
  }

  return 1.0;
}

double pointToPlaneResidualRms(
  const GeometryStats & query,
  const StructureDescriptor & plane_reference)
{
  if (query.count == 0U || !plane_reference.planar) {
    return std::numeric_limits<double>::infinity();
  }

  const Eigen::Vector3d query_centroid = centroidVector(query);
  const Eigen::Vector3d plane_centroid{
    static_cast<double>(plane_reference.centroid.x),
    static_cast<double>(plane_reference.centroid.y),
    static_cast<double>(plane_reference.centroid.z)};
  const Eigen::Vector3d & normal = plane_reference.normal;
  const auto query_covariance = covarianceMatrix(query);
  const double offset = normal.dot(query_centroid - plane_centroid);
  const double projected_variance = (normal.transpose() * query_covariance * normal).value();
  const double variance = std::max(0.0, projected_variance);
  return std::sqrt(std::max(0.0, variance + offset * offset));
}

struct GeometryConsistency
{
  double score = 0.0;
  double residual_m = std::numeric_limits<double>::infinity();
  bool used_plane = false;
};

GeometryConsistency evaluateGeometryConsistency(
  const GeometryStats & lidar,
  const GeometryStats & camera,
  const pcl::PointXYZRGB & lidar_centroid,
  const FusionTuning & tuning)
{
  GeometryConsistency consistency;
  if (camera.count == 0U) {
    return consistency;
  }

  if (tuning.geometry_mode == GeometryFusionMode::kStructureAware) {
    const auto lidar_structure = describeStructure(lidar, tuning);
    const auto camera_structure = describeStructure(camera, tuning);
    if (lidar_structure.planar && camera_structure.sufficient) {
      consistency.used_plane = true;
      consistency.residual_m = pointToPlaneResidualRms(camera, lidar_structure);
      const auto tolerance = std::max(tuning.structure_plane_residual_tolerance_m, 1.0e-6);
      if (!std::isfinite(consistency.residual_m) || consistency.residual_m > tolerance) {
        return consistency;
      }
      const auto sigma_sq = tolerance * tolerance;
      const auto residual_score = std::exp(
        -0.5 * consistency.residual_m * consistency.residual_m / sigma_sq);
      consistency.score =
        residual_score *
        std::max(0.1, camera_structure.structure_confidence);
      return consistency;
    }
  }

  consistency.residual_m = std::sqrt(std::max(0.0, camera.centroidDistanceSq(lidar_centroid)));
  consistency.score = centroidConsistencyScore(camera, lidar_centroid, tuning);
  return consistency;
}

void addLidarToVoxels(
  const pcl::PointCloud<pcl::PointXYZRGB> & cloud,
  double voxel_size,
  VoxelGrid & voxels,
  LidarVoxelKeys & lidar_keys)
{
  if (cloud.empty() || voxel_size <= 0.0) {
    return;
  }

  const auto inv_leaf = 1.0 / voxel_size;
  for (const auto & point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }

    const auto key = voxelKey(point, inv_leaf);
    const auto result = voxels.try_emplace(key);
    if (result.second) {
      lidar_keys.push_back(key);
    }
    result.first->second.lidar.add(point);
  }
}

void addCameraToVoxels(
  const pcl::PointCloud<pcl::PointXYZRGB> & cloud,
  double voxel_size,
  VoxelGrid & voxels,
  CameraVoxelKeys & camera_keys)
{
  if (cloud.empty() || voxel_size <= 0.0) {
    return;
  }

  const auto inv_leaf = 1.0 / voxel_size;
  for (const auto & point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }

    const auto key = voxelKey(point, inv_leaf);
    auto & cell = voxels[key];
    if (cell.camera_geometry.count == 0U) {
      camera_keys.push_back(key);
    }
    cell.camera_geometry.add(point);
    if (point.a != 0U) {
      cell.camera.add(point);
    }
  }
}

MetaScore evaluateMeta(
  const VoxelCell & camera_cell,
  const GeometryStats & lidar,
  const pcl::PointXYZRGB & lidar_centroid,
  const FusionTuning & tuning)
{
  MetaScore score;
  score.time = tuning.frame_score;
  if (!camera_cell.camera.hasEnoughSamples(tuning.min_color) || score.time <= 0.0) {
    return score;
  }

  const auto color_stddev = camera_cell.camera.colorStddev();
  if (tuning.max_color_std > 0.0 && color_stddev > tuning.max_color_std) {
    return score;
  }

  const auto geometry = evaluateGeometryConsistency(
    lidar,
    camera_cell.camera_geometry,
    lidar_centroid,
    tuning);
  score.geometry = geometry.score;
  if (score.geometry <= 0.0) {
    return score;
  }

  score.support = std::min(
    1.0,
    static_cast<double>(camera_cell.camera.count) /
    static_cast<double>(std::max<u32>(tuning.min_color * 2U, 1U)));
  score.color = tuning.max_color_std > 0.0 ?
    std::clamp(1.0 - color_stddev / tuning.max_color_std, 0.05, 1.0) :
    1.0;
  score.confidence = score.support * score.geometry * score.color * score.time;
  return score;
}

bool applyMetaColor(
  const VoxelGrid & voxels,
  const VoxelKey & center,
  pcl::PointXYZRGB & point,
  const FusionTuning & tuning)
{
  if (voxels.empty() || tuning.voxel <= 0.0) {
    return false;
  }

  const auto center_iter = voxels.find(center);
  if (center_iter == voxels.end() || center_iter->second.lidar.count == 0U) {
    return false;
  }

  const auto search_radius = std::max(0, tuning.color_radius);
  double weight_sum = 0.0;
  double sum_r = 0.0;
  double sum_g = 0.0;
  double sum_b = 0.0;

  for (int dx = -search_radius; dx <= search_radius; ++dx) {
    for (int dy = -search_radius; dy <= search_radius; ++dy) {
      for (int dz = -search_radius; dz <= search_radius; ++dz) {
        const VoxelKey key{center.x + dx, center.y + dy, center.z + dz};
        const auto iter = voxels.find(key);
        if (iter == voxels.end()) {
          continue;
        }

        const auto score = evaluateMeta(iter->second, center_iter->second.lidar, point, tuning);
        if (score.confidence <= 0.0) {
          continue;
        }

        double r = 0.0;
        double g = 0.0;
        double b = 0.0;
        iter->second.camera.averageColor(r, g, b);
        sum_r += r * score.confidence;
        sum_g += g * score.confidence;
        sum_b += b * score.confidence;
        weight_sum += score.confidence;
      }
    }
  }

  if (weight_sum < tuning.min_conf) {
    return false;
  }

  const auto inv_weight = 1.0 / weight_sum;
  point.r = static_cast<u8>(std::clamp(std::lround(sum_r * inv_weight), 0L, 255L));
  point.g = static_cast<u8>(std::clamp(std::lround(sum_g * inv_weight), 0L, 255L));
  point.b = static_cast<u8>(std::clamp(std::lround(sum_b * inv_weight), 0L, 255L));
  point.a = 255U;
  return true;
}

double cameraGeometryConfidence(const GeometryStats & camera, const FusionTuning & tuning)
{
  if (!tuning.enable_camera_geometry ||
    !camera.hasEnoughSamples(tuning.min_camera_geometry) ||
    tuning.frame_score <= 0.0 ||
    tuning.voxel <= 0.0)
  {
    return 0.0;
  }

  const auto spatial_stddev = camera.spatialStddev();
  const auto stddev_limit = std::max(tuning.voxel * 1.5, 1.0e-6);
  if (!std::isfinite(spatial_stddev) || spatial_stddev > stddev_limit) {
    return 0.0;
  }

  const auto support = std::min(
    1.0,
    static_cast<double>(camera.count) /
    static_cast<double>(std::max<u32>(tuning.min_camera_geometry * 2U, 1U)));
  double stability = std::clamp(1.0 - spatial_stddev / stddev_limit, 0.05, 1.0);
  if (tuning.geometry_mode == GeometryFusionMode::kStructureAware) {
    const auto structure = describeStructure(camera, tuning);
    if (structure.planar) {
      stability = std::max(stability, structure.structure_confidence);
    }
  }
  return support * stability * tuning.frame_score;
}

bool applyCameraGeometrySupplement(
  const GeometryStats & lidar,
  const GeometryStats & camera,
  pcl::PointXYZRGB & point,
  const FusionTuning & tuning)
{
  const auto base_confidence = cameraGeometryConfidence(camera, tuning);
  if (base_confidence <= 0.0) {
    return false;
  }

  const auto consistency = evaluateGeometryConsistency(lidar, camera, point, tuning);
  if (consistency.score <= 0.0) {
    return false;
  }

  const auto weight = std::clamp(tuning.camera_geometry_weight, 0.0, 0.5) *
    base_confidence * consistency.score;
  if (weight <= 0.0) {
    return false;
  }

  const auto camera_centroid = camera.centroid();
  point.x = static_cast<float>(
    static_cast<double>(point.x) * (1.0 - weight) +
    static_cast<double>(camera_centroid.x) * weight);
  point.y = static_cast<float>(
    static_cast<double>(point.y) * (1.0 - weight) +
    static_cast<double>(camera_centroid.y) * weight);
  point.z = static_cast<float>(
    static_cast<double>(point.z) * (1.0 - weight) +
    static_cast<double>(camera_centroid.z) * weight);
  return true;
}

bool cameraOnlyConflictsWithNearbyLidar(
  const VoxelGrid & voxels,
  const VoxelKey & camera_key,
  const GeometryStats & camera,
  const FusionTuning & tuning)
{
  if (tuning.geometry_mode != GeometryFusionMode::kStructureAware) {
    return false;
  }

  const auto tolerance = std::max(tuning.structure_plane_residual_tolerance_m, 1.0e-6);
  const auto camera_centroid = camera.centroid();
  const auto nearby_limit = tuning.max_sensor_gap > 0.0 ?
    std::max(tuning.max_sensor_gap * 1.5, tuning.voxel * 1.5) :
    tuning.voxel * 1.5;

  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        const VoxelKey key{camera_key.x + dx, camera_key.y + dy, camera_key.z + dz};
        const auto iter = voxels.find(key);
        if (iter == voxels.end() || iter->second.lidar.count == 0U) {
          continue;
        }

        const auto lidar_structure = describeStructure(iter->second.lidar, tuning);
        if (!lidar_structure.planar) {
          continue;
        }

        const auto lidar_centroid = iter->second.lidar.centroid();
        const auto delta_x = static_cast<double>(camera_centroid.x) - lidar_centroid.x;
        const auto delta_y = static_cast<double>(camera_centroid.y) - lidar_centroid.y;
        const auto delta_z = static_cast<double>(camera_centroid.z) - lidar_centroid.z;
        const auto centroid_gap = std::sqrt(
          delta_x * delta_x + delta_y * delta_y + delta_z * delta_z);
        if (centroid_gap > nearby_limit) {
          continue;
        }

        if (pointToPlaneResidualRms(camera, lidar_structure) > tolerance) {
          return true;
        }
      }
    }
  }

  return false;
}

bool tryApplyCameraOnlyColor(
  const VoxelCell & cell,
  const FusionTuning & tuning,
  pcl::PointXYZRGB & point)
{
  if (!cell.camera.hasEnoughSamples(tuning.min_color) || tuning.frame_score <= 0.0) {
    return false;
  }

  const auto color_stddev = cell.camera.colorStddev();
  if (tuning.max_color_std > 0.0 && color_stddev > tuning.max_color_std) {
    return false;
  }

  double r = 0.0;
  double g = 0.0;
  double b = 0.0;
  cell.camera.averageColor(r, g, b);
  point.r = static_cast<u8>(std::clamp(std::lround(r), 0L, 255L));
  point.g = static_cast<u8>(std::clamp(std::lround(g), 0L, 255L));
  point.b = static_cast<u8>(std::clamp(std::lround(b), 0L, 255L));
  point.a = 255U;
  return true;
}

bool makeCameraOnlyPoint(
  const VoxelGrid & voxels,
  const VoxelKey & key,
  const VoxelCell & cell,
  const FusionTuning & tuning,
  pcl::PointXYZRGB & point)
{
  const auto confidence = cameraGeometryConfidence(cell.camera_geometry, tuning);
  if (confidence < tuning.camera_only_min_conf) {
    return false;
  }

  if (cameraOnlyConflictsWithNearbyLidar(voxels, key, cell.camera_geometry, tuning)) {
    return false;
  }

  point = cell.camera_geometry.centroid();
  tryApplyCameraOnlyColor(cell, tuning, point);
  return true;
}

}  // namespace

std::size_t VoxelHash::operator()(const VoxelKey & key) const
{
  std::size_t seed = std::hash<i64>{}(key.x);
  seed ^= std::hash<i64>{}(key.y) + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
  seed ^= std::hash<i64>{}(key.z) + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
  return seed;
}

void ColorStats::add(const pcl::PointXYZRGB & point)
{
  const auto r = static_cast<double>(point.r);
  const auto g = static_cast<double>(point.g);
  const auto b = static_cast<double>(point.b);
  sum_r += r;
  sum_g += g;
  sum_b += b;
  sum_r2 += r * r;
  sum_g2 += g * g;
  sum_b2 += b * b;
  sum_x += static_cast<double>(point.x);
  sum_y += static_cast<double>(point.y);
  sum_z += static_cast<double>(point.z);
  ++count;
}

bool ColorStats::hasEnoughSamples(u32 min_pts) const
{
  return count >= min_pts;
}

void ColorStats::averageColor(double & r, double & g, double & b) const
{
  if (count == 0U) {
    return;
  }

  const auto inv = 1.0 / static_cast<double>(count);
  r = sum_r * inv;
  g = sum_g * inv;
  b = sum_b * inv;
}

double ColorStats::colorStddev() const
{
  if (count == 0U) {
    return std::numeric_limits<double>::infinity();
  }

  const auto inv = 1.0 / static_cast<double>(count);
  const auto mean_r = sum_r * inv;
  const auto mean_g = sum_g * inv;
  const auto mean_b = sum_b * inv;
  const auto var_r = std::max(0.0, sum_r2 * inv - mean_r * mean_r);
  const auto var_g = std::max(0.0, sum_g2 * inv - mean_g * mean_g);
  const auto var_b = std::max(0.0, sum_b2 * inv - mean_b * mean_b);
  return std::sqrt((var_r + var_g + var_b) / 3.0);
}

double ColorStats::centroidDistanceSq(const pcl::PointXYZRGB & point) const
{
  if (count == 0U) {
    return std::numeric_limits<double>::infinity();
  }

  const auto inv = 1.0 / static_cast<double>(count);
  const auto dx = static_cast<double>(point.x) - sum_x * inv;
  const auto dy = static_cast<double>(point.y) - sum_y * inv;
  const auto dz = static_cast<double>(point.z) - sum_z * inv;
  return dx * dx + dy * dy + dz * dz;
}

void GeometryStats::add(const pcl::PointXYZRGB & point)
{
  const auto x = static_cast<double>(point.x);
  const auto y = static_cast<double>(point.y);
  const auto z = static_cast<double>(point.z);
  sum_x += x;
  sum_y += y;
  sum_z += z;
  sum_x2 += x * x;
  sum_y2 += y * y;
  sum_z2 += z * z;
  sum_xy += x * y;
  sum_xz += x * z;
  sum_yz += y * z;
  ++count;
}

bool GeometryStats::hasEnoughSamples(u32 min_pts) const
{
  return count >= min_pts;
}

pcl::PointXYZRGB GeometryStats::centroid() const
{
  pcl::PointXYZRGB point{};
  if (count == 0U) {
    return point;
  }

  const auto inv = 1.0 / static_cast<double>(count);
  point.x = static_cast<float>(sum_x * inv);
  point.y = static_cast<float>(sum_y * inv);
  point.z = static_cast<float>(sum_z * inv);
  point.r = 180U;
  point.g = 180U;
  point.b = 180U;
  point.a = 0U;
  return point;
}

double GeometryStats::centroidDistanceSq(const pcl::PointXYZRGB & point) const
{
  if (count == 0U) {
    return std::numeric_limits<double>::infinity();
  }

  const auto inv = 1.0 / static_cast<double>(count);
  const auto dx = static_cast<double>(point.x) - sum_x * inv;
  const auto dy = static_cast<double>(point.y) - sum_y * inv;
  const auto dz = static_cast<double>(point.z) - sum_z * inv;
  return dx * dx + dy * dy + dz * dz;
}

double GeometryStats::spatialStddev() const
{
  if (count == 0U) {
    return std::numeric_limits<double>::infinity();
  }

  const auto inv = 1.0 / static_cast<double>(count);
  const auto mean_x = sum_x * inv;
  const auto mean_y = sum_y * inv;
  const auto mean_z = sum_z * inv;
  const auto var_x = std::max(0.0, sum_x2 * inv - mean_x * mean_x);
  const auto var_y = std::max(0.0, sum_y2 * inv - mean_y * mean_y);
  const auto var_z = std::max(0.0, sum_z2 * inv - mean_z * mean_z);
  return std::sqrt((var_x + var_y + var_z) / 3.0);
}

double timeScore(double offset_sec, double tolerance_sec)
{
  if (tolerance_sec <= 0.0) {
    return 1.0;
  }

  const auto normalized = std::clamp(std::abs(offset_sec) / tolerance_sec, 0.0, 1.0);
  return 1.0 - normalized * normalized;
}

bool canUseCameraEvidence(const FusionTuning & tuning)
{
  if (tuning.frame_score <= 0.0) {
    return false;
  }

  const auto radius = std::max(0, tuning.color_radius);
  const auto diameter = static_cast<double>(radius * 2 + 1);
  const auto max_possible_conf = tuning.frame_score * diameter * diameter * diameter;
  return max_possible_conf >= tuning.min_conf;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr buildVoxelFusionCloud(
  const pcl::PointCloud<pcl::PointXYZRGB> & lidar_cloud,
  const pcl::PointCloud<pcl::PointXYZRGB> * camera_cloud,
  const FusionTuning & tuning)
{
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
  if (tuning.voxel <= 0.0) {
    *output = lidar_cloud;
    if (camera_cloud != nullptr) {
      output->reserve(lidar_cloud.size() + camera_cloud->size());
      *output += *camera_cloud;
    }
    output->width = static_cast<u32>(output->size());
    output->height = 1U;
    output->is_dense = false;
    return output;
  }

  if (lidar_cloud.empty()) {
    return output;
  }

  VoxelGrid voxels;
  LidarVoxelKeys lidar_keys;
  CameraVoxelKeys camera_keys;
  const auto use_camera_color = camera_cloud != nullptr && canUseCameraEvidence(tuning);
  const auto use_camera_geometry =
    camera_cloud != nullptr && tuning.enable_camera_geometry && tuning.frame_score > 0.0;
  const auto use_camera = use_camera_color || use_camera_geometry;
  voxels.reserve(lidar_cloud.size() + (use_camera ? camera_cloud->size() : 0U));
  lidar_keys.reserve(lidar_cloud.size());
  if (use_camera) {
    camera_keys.reserve(camera_cloud->size());
  }

  addLidarToVoxels(lidar_cloud, tuning.voxel, voxels, lidar_keys);
  if (use_camera) {
    addCameraToVoxels(*camera_cloud, tuning.voxel, voxels, camera_keys);
  }

  output->reserve(lidar_keys.size() + camera_keys.size());
  for (const auto & key : lidar_keys) {
    const auto item = voxels.find(key);
    if (item == voxels.end()) {
      continue;
    }

    const auto & cell = item->second;
    if (!cell.lidar.hasEnoughSamples(tuning.min_lidar)) {
      continue;
    }

    auto point = cell.lidar.centroid();
    if (use_camera_geometry) {
      applyCameraGeometrySupplement(cell.lidar, cell.camera_geometry, point, tuning);
    }
    if (use_camera_color) {
      applyMetaColor(voxels, key, point, tuning);
    }
    output->push_back(point);
  }

  if (use_camera_geometry) {
    for (const auto & key : camera_keys) {
      const auto item = voxels.find(key);
      if (item == voxels.end()) {
        continue;
      }

      const auto & cell = item->second;
      if (cell.lidar.count > 0U) {
        continue;
      }

      pcl::PointXYZRGB point{};
      if (makeCameraOnlyPoint(voxels, key, cell, tuning, point)) {
        output->push_back(point);
      }
    }
  }

  output->width = static_cast<u32>(output->size());
  output->height = 1U;
  output->is_dense = false;
  return output;
}

}  // namespace mapping_runtime::fusion
