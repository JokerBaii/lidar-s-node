#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <string>
#include <unordered_map>

#include "builtin_interfaces/msg/time.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include "pcl/PolygonMesh.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

namespace mapping_runtime::reconstruction
{

bool toPointXYZRGBCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  pcl::PointCloud<pcl::PointXYZRGB> & output,
  std::string & error_message);

struct ReconstructionVoxelKey
{
  std::int64_t x = 0;
  std::int64_t y = 0;
  std::int64_t z = 0;

  bool operator==(const ReconstructionVoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct ReconstructionVoxelKeyHash
{
  std::size_t operator()(const ReconstructionVoxelKey & key) const;
};

class IncrementalReconstruction
{
public:
  IncrementalReconstruction(double voxel_leaf_size_m = 0.05, std::size_t max_voxels = 500000U);

  void configure(double voxel_leaf_size_m, std::size_t max_voxels);

  void clear();

  bool accumulate(
    const pcl::PointCloud<pcl::PointXYZRGB> & input,
    const std::string & frame_id,
    const builtin_interfaces::msg::Time & stamp);

  bool empty() const;

  std::size_t voxelCount() const;

  std::string frameId() const;

  builtin_interfaces::msg::Time stamp() const;

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr snapshotCloud() const;

private:
  struct VoxelValue
  {
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;
    double sum_r = 0.0;
    double sum_g = 0.0;
    double sum_b = 0.0;
    std::size_t count = 0U;
  };

  ReconstructionVoxelKey voxelKey(const pcl::PointXYZRGB & point) const;

  void trimLocked();

  double voxel_leaf_size_m_;
  std::size_t max_voxels_;
  std::string frame_id_;
  builtin_interfaces::msg::Time stamp_;
  std::unordered_map<ReconstructionVoxelKey, VoxelValue, ReconstructionVoxelKeyHash> voxels_;
  std::deque<ReconstructionVoxelKey> insertion_order_;
};

bool exportPolygonMeshFile(
  const pcl::PolygonMesh & mesh,
  const std::filesystem::path & path,
  std::string & error_message);

bool buildGreedyProjectionMesh(
  const pcl::PointCloud<pcl::PointXYZRGB> & input,
  double search_radius_m,
  double mu,
  int max_nearest_neighbors,
  pcl::PolygonMesh & mesh,
  std::string & error_message);

std::size_t countMeshTriangles(const pcl::PolygonMesh & mesh);

visualization_msgs::msg::Marker makeMeshPreviewMarker(
  const pcl::PolygonMesh & mesh,
  const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp,
  std::size_t max_triangles);

visualization_msgs::msg::Marker makeMeshPreviewDeleteMarker(
  const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp);

}  // namespace mapping_runtime::reconstruction
