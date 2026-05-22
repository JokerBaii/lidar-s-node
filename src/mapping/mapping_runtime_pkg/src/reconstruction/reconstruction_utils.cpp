#include "mapping_runtime_pkg/reconstruction/reconstruction_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "pcl/PCLPointCloud2.h"
#include "pcl/common/io.h"
#include "pcl/conversions.h"
#include "pcl/features/normal_3d.h"
#include "pcl/io/ply_io.h"
#include "pcl/kdtree/kdtree_flann.h"
#include "pcl/search/kdtree.h"
#include "pcl/surface/gp3.h"
#include "pcl_conversions/pcl_conversions.h"
#include "std_msgs/msg/color_rgba.hpp"

namespace mapping_runtime::reconstruction
{

namespace
{

bool hasColorField(const sensor_msgs::msg::PointCloud2 & cloud)
{
  return std::any_of(
    cloud.fields.begin(),
    cloud.fields.end(),
    [](const auto & field) {
      return field.name == "rgb" || field.name == "rgba" ||
      field.name == "r" || field.name == "g" || field.name == "b";
    });
}

void setVisibleGrey(pcl::PointXYZRGB & point)
{
  point.r = 180U;
  point.g = 180U;
  point.b = 180U;
  point.a = 255U;
}

std_msgs::msg::ColorRGBA colorFromPoint(const pcl::PointXYZRGBNormal & point)
{
  std_msgs::msg::ColorRGBA color;
  color.r = static_cast<float>(point.r) / 255.0F;
  color.g = static_cast<float>(point.g) / 255.0F;
  color.b = static_cast<float>(point.b) / 255.0F;
  color.a = 1.0F;
  return color;
}

geometry_msgs::msg::Point geometryPointFromPoint(const pcl::PointXYZRGBNormal & point)
{
  geometry_msgs::msg::Point output;
  output.x = point.x;
  output.y = point.y;
  output.z = point.z;
  return output;
}

}  // namespace

bool toPointXYZRGBCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  pcl::PointCloud<pcl::PointXYZRGB> & output,
  std::string & error_message)
{
  error_message.clear();
  output.clear();

  try {
    if (input.width == 0U || input.height == 0U) {
      output.width = 0U;
      output.height = 1U;
      output.is_dense = false;
      return true;
    }

    if (hasColorField(input)) {
      pcl::fromROSMsg(input, output);
      for (auto & point : output.points) {
        if (point.a == 0U) {
          point.a = 255U;
        }
      }
    } else {
      pcl::PointCloud<pcl::PointXYZ> xyz_only;
      pcl::fromROSMsg(input, xyz_only);
      output.reserve(xyz_only.size());
      for (const auto & point : xyz_only.points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
          continue;
        }

        pcl::PointXYZRGB xyzrgb;
        xyzrgb.x = point.x;
        xyzrgb.y = point.y;
        xyzrgb.z = point.z;
        setVisibleGrey(xyzrgb);
        output.push_back(xyzrgb);
      }
      output.width = static_cast<std::uint32_t>(output.size());
      output.height = 1U;
      output.is_dense = false;
    }

    pcl::PointCloud<pcl::PointXYZRGB> filtered;
    filtered.reserve(output.size());
    for (const auto & point : output.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      filtered.push_back(point);
    }
    filtered.width = static_cast<std::uint32_t>(filtered.size());
    filtered.height = 1U;
    filtered.is_dense = false;
    output = std::move(filtered);
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to convert PointCloud2 to PointXYZRGB: " + std::string(ex.what());
    return false;
  }
}

std::size_t ReconstructionVoxelKeyHash::operator()(const ReconstructionVoxelKey & key) const
{
  std::size_t seed = std::hash<std::int64_t>{}(key.x);
  seed ^= std::hash<std::int64_t>{}(key.y) + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
  seed ^= std::hash<std::int64_t>{}(key.z) + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
  return seed;
}

IncrementalReconstruction::IncrementalReconstruction(
  double voxel_leaf_size_m,
  std::size_t max_voxels)
: voxel_leaf_size_m_(std::max(1.0e-4, voxel_leaf_size_m)),
  max_voxels_(std::max<std::size_t>(1U, max_voxels))
{
}

void IncrementalReconstruction::configure(double voxel_leaf_size_m, std::size_t max_voxels)
{
  voxel_leaf_size_m_ = std::max(1.0e-4, voxel_leaf_size_m);
  max_voxels_ = std::max<std::size_t>(1U, max_voxels);
  trimLocked();
}

void IncrementalReconstruction::clear()
{
  frame_id_.clear();
  stamp_ = builtin_interfaces::msg::Time{};
  voxels_.clear();
  insertion_order_.clear();
}

bool IncrementalReconstruction::accumulate(
  const pcl::PointCloud<pcl::PointXYZRGB> & input,
  const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp)
{
  if (input.empty()) {
    return true;
  }

  if (!frame_id_.empty() && frame_id_ != frame_id) {
    clear();
  }

  frame_id_ = frame_id;
  stamp_ = stamp;

  for (const auto & point : input.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }

    const auto key = voxelKey(point);
    const auto iter = voxels_.find(key);
    if (iter == voxels_.end()) {
      insertion_order_.push_back(key);
      auto & value = voxels_[key];
      value.sum_x = point.x;
      value.sum_y = point.y;
      value.sum_z = point.z;
      value.sum_r = point.r;
      value.sum_g = point.g;
      value.sum_b = point.b;
      value.count = 1U;
    } else {
      auto & value = iter->second;
      value.sum_x += point.x;
      value.sum_y += point.y;
      value.sum_z += point.z;
      value.sum_r += point.r;
      value.sum_g += point.g;
      value.sum_b += point.b;
      ++value.count;
    }
  }

  trimLocked();
  return true;
}

bool IncrementalReconstruction::empty() const
{
  return voxels_.empty();
}

std::size_t IncrementalReconstruction::voxelCount() const
{
  return voxels_.size();
}

std::string IncrementalReconstruction::frameId() const
{
  return frame_id_;
}

builtin_interfaces::msg::Time IncrementalReconstruction::stamp() const
{
  return stamp_;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr IncrementalReconstruction::snapshotCloud() const
{
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
  output->reserve(voxels_.size());

  for (const auto & item : voxels_) {
    const auto & value = item.second;
    if (value.count == 0U) {
      continue;
    }

    const auto inv = 1.0 / static_cast<double>(value.count);
    pcl::PointXYZRGB point;
    point.x = static_cast<float>(value.sum_x * inv);
    point.y = static_cast<float>(value.sum_y * inv);
    point.z = static_cast<float>(value.sum_z * inv);
    point.r = static_cast<std::uint8_t>(std::clamp(std::lround(value.sum_r * inv), 0L, 255L));
    point.g = static_cast<std::uint8_t>(std::clamp(std::lround(value.sum_g * inv), 0L, 255L));
    point.b = static_cast<std::uint8_t>(std::clamp(std::lround(value.sum_b * inv), 0L, 255L));
    point.a = 255U;
    output->push_back(point);
  }

  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1U;
  output->is_dense = false;
  return output;
}

ReconstructionVoxelKey IncrementalReconstruction::voxelKey(const pcl::PointXYZRGB & point) const
{
  const auto inv_leaf = 1.0 / voxel_leaf_size_m_;
  return ReconstructionVoxelKey{
    static_cast<std::int64_t>(std::floor(static_cast<double>(point.x) * inv_leaf)),
    static_cast<std::int64_t>(std::floor(static_cast<double>(point.y) * inv_leaf)),
    static_cast<std::int64_t>(std::floor(static_cast<double>(point.z) * inv_leaf))};
}

void IncrementalReconstruction::trimLocked()
{
  while (voxels_.size() > max_voxels_ && !insertion_order_.empty()) {
    voxels_.erase(insertion_order_.front());
    insertion_order_.pop_front();
  }
}

bool exportPolygonMeshFile(
  const pcl::PolygonMesh & mesh,
  const std::filesystem::path & path,
  std::string & error_message)
{
  error_message.clear();
  if (mesh.polygons.empty()) {
    error_message = "Cannot export an empty polygon mesh.";
    return false;
  }

  try {
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }

    if (pcl::io::savePLYFileBinary(path.string(), mesh) != 0) {
      error_message = "PCL failed to write mesh file: " + path.string();
      return false;
    }
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to export mesh file: " + std::string(ex.what());
    return false;
  }
}

bool buildGreedyProjectionMesh(
  const pcl::PointCloud<pcl::PointXYZRGB> & input,
  double search_radius_m,
  double mu,
  int max_nearest_neighbors,
  pcl::PolygonMesh & mesh,
  std::string & error_message)
{
  error_message.clear();
  mesh = pcl::PolygonMesh{};

  if (input.size() < 3U) {
    error_message = "Need at least 3 accumulated points to build a mesh.";
    return false;
  }

  const auto safe_radius = std::max(1.0e-3, search_radius_m);
  const auto safe_mu = std::max(1.0, mu);
  const auto safe_max_nn = std::max(3, max_nearest_neighbors);

  try {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>(input);

    auto search_tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZRGB>>();
    search_tree->setInputCloud(cloud);

    pcl::NormalEstimation<pcl::PointXYZRGB, pcl::Normal> normal_estimation;
    normal_estimation.setInputCloud(cloud);
    normal_estimation.setSearchMethod(search_tree);
    normal_estimation.setRadiusSearch(safe_radius);

    auto normals = std::make_shared<pcl::PointCloud<pcl::Normal>>();
    normal_estimation.compute(*normals);
    if (normals->size() != cloud->size()) {
      error_message = "Normal estimation did not produce a normal for each accumulated point.";
      return false;
    }

    auto cloud_with_normals = std::make_shared<pcl::PointCloud<pcl::PointXYZRGBNormal>>();
    pcl::concatenateFields(*cloud, *normals, *cloud_with_normals);

    auto reconstruction_tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZRGBNormal>>();
    reconstruction_tree->setInputCloud(cloud_with_normals);

    pcl::GreedyProjectionTriangulation<pcl::PointXYZRGBNormal> triangulation;
    triangulation.setSearchRadius(safe_radius);
    triangulation.setMu(safe_mu);
    triangulation.setMaximumNearestNeighbors(safe_max_nn);
    triangulation.setMaximumSurfaceAngle(static_cast<float>(M_PI / 4.0));
    triangulation.setMinimumAngle(static_cast<float>(M_PI / 18.0));
    triangulation.setMaximumAngle(static_cast<float>(2.0 * M_PI / 3.0));
    triangulation.setNormalConsistency(false);
    triangulation.setInputCloud(cloud_with_normals);
    triangulation.setSearchMethod(reconstruction_tree);
    triangulation.reconstruct(mesh);

    if (mesh.polygons.empty()) {
      error_message = "Greedy projection triangulation produced no polygons.";
      return false;
    }
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to build polygon mesh: " + std::string(ex.what());
    return false;
  }
}

std::size_t countMeshTriangles(const pcl::PolygonMesh & mesh)
{
  return std::count_if(
    mesh.polygons.begin(),
    mesh.polygons.end(),
    [](const auto & polygon) {
      return polygon.vertices.size() == 3U;
    });
}

visualization_msgs::msg::Marker makeMeshPreviewMarker(
  const pcl::PolygonMesh & mesh,
  const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp,
  std::size_t max_triangles)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = stamp;
  marker.ns = "model_mesh";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.color.a = 1.0F;

  pcl::PointCloud<pcl::PointXYZRGBNormal> vertices;
  pcl::fromPCLPointCloud2(mesh.cloud, vertices);

  const auto triangle_limit = std::max<std::size_t>(1U, max_triangles);
  std::size_t emitted = 0U;
  for (const auto & polygon : mesh.polygons) {
    if (polygon.vertices.size() != 3U) {
      continue;
    }
    if (emitted >= triangle_limit) {
      break;
    }

    const auto & a = vertices.at(polygon.vertices[0]);
    const auto & b = vertices.at(polygon.vertices[1]);
    const auto & c = vertices.at(polygon.vertices[2]);

    marker.points.push_back(geometryPointFromPoint(a));
    marker.points.push_back(geometryPointFromPoint(b));
    marker.points.push_back(geometryPointFromPoint(c));
    marker.colors.push_back(colorFromPoint(a));
    marker.colors.push_back(colorFromPoint(b));
    marker.colors.push_back(colorFromPoint(c));
    ++emitted;
  }

  return marker;
}

visualization_msgs::msg::Marker makeMeshPreviewDeleteMarker(
  const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = stamp;
  marker.ns = "model_mesh";
  marker.id = 0;
  marker.action = visualization_msgs::msg::Marker::DELETE;
  return marker;
}

}  // namespace mapping_runtime::reconstruction
