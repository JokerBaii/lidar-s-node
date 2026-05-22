#include "mapping_runtime_pkg/reconstruction/model_export_utils.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>
#include <vector>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl/io/pcd_io.h"
#include "pcl/io/ply_io.h"
#include "pcl_conversions/pcl_conversions.h"

namespace mapping_runtime::reconstruction
{

namespace
{

std::string lowerCopy(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return value;
}

bool supportedPointCloudFormat(const std::string & format)
{
  return format == "pcd" || format == "ply";
}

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

bool flattenPointCloudData(
  const sensor_msgs::msg::PointCloud2 & input,
  std::vector<std::uint8_t> & output,
  std::string & error_message)
{
  output.clear();

  const auto points_per_row = static_cast<std::size_t>(input.width);
  const auto rows = static_cast<std::size_t>(input.height);
  const auto point_step = static_cast<std::size_t>(input.point_step);
  const auto row_step = static_cast<std::size_t>(input.row_step);
  const auto row_bytes = points_per_row * point_step;
  output.reserve(points_per_row * rows * point_step);

  for (std::size_t row = 0; row < rows; ++row) {
    const auto offset = row * row_step;
    if (offset + row_bytes > input.data.size()) {
      error_message = "PointCloud2 data buffer is smaller than declared row layout.";
      output.clear();
      return false;
    }

    output.insert(
      output.end(),
      input.data.begin() + static_cast<std::ptrdiff_t>(offset),
      input.data.begin() + static_cast<std::ptrdiff_t>(offset + row_bytes));
  }

  return true;
}

}  // namespace

std::size_t pointCount(const sensor_msgs::msg::PointCloud2 & cloud)
{
  return static_cast<std::size_t>(cloud.width) * static_cast<std::size_t>(cloud.height);
}

bool compatiblePointCloudLayout(
  const sensor_msgs::msg::PointCloud2 & lhs,
  const sensor_msgs::msg::PointCloud2 & rhs,
  std::string & error_message)
{
  if (lhs.point_step == 0U || rhs.point_step == 0U) {
    error_message = "PointCloud2 point_step must be non-zero.";
    return false;
  }
  if (lhs.point_step != rhs.point_step) {
    error_message = "PointCloud2 point_step mismatch.";
    return false;
  }
  if (lhs.is_bigendian != rhs.is_bigendian) {
    error_message = "PointCloud2 endianness mismatch.";
    return false;
  }
  if (lhs.fields.size() != rhs.fields.size()) {
    error_message = "PointCloud2 field count mismatch.";
    return false;
  }

  for (std::size_t i = 0; i < lhs.fields.size(); ++i) {
    const auto & left = lhs.fields[i];
    const auto & right = rhs.fields[i];
    if (left.name != right.name ||
      left.offset != right.offset ||
      left.datatype != right.datatype ||
      left.count != right.count)
    {
      error_message = "PointCloud2 field layout mismatch.";
      return false;
    }
  }

  return true;
}

bool appendPointCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  sensor_msgs::msg::PointCloud2 & output,
  std::string & error_message)
{
  if (pointCount(input) == 0U) {
    return true;
  }

  std::vector<std::uint8_t> input_flattened;
  if (!flattenPointCloudData(input, input_flattened, error_message)) {
    return false;
  }

  if (pointCount(output) == 0U) {
    output = input;
    output.data = std::move(input_flattened);
    output.height = 1U;
    output.width = static_cast<std::uint32_t>(pointCount(input));
    output.row_step = output.point_step * output.width;
    return true;
  }

  if (!compatiblePointCloudLayout(output, input, error_message)) {
    return false;
  }

  std::vector<std::uint8_t> output_flattened;
  if (!flattenPointCloudData(output, output_flattened, error_message)) {
    return false;
  }

  output_flattened.insert(
    output_flattened.end(),
    input_flattened.begin(),
    input_flattened.end());

  const auto merged_points = pointCount(output) + pointCount(input);
  output.data = std::move(output_flattened);
  output.width = static_cast<std::uint32_t>(merged_points);
  output.height = 1U;
  output.row_step = output.point_step * output.width;
  output.is_dense = output.is_dense && input.is_dense;
  return true;
}

std::string detectPointCloudFormat(
  const std::filesystem::path & path,
  const std::string & fallback_format)
{
  auto fallback = lowerCopy(fallback_format);
  if (!supportedPointCloudFormat(fallback)) {
    fallback = "ply";
  }

  auto extension = lowerCopy(path.extension().string());
  while (!extension.empty() && extension.front() == '.') {
    extension.erase(extension.begin());
  }

  return supportedPointCloudFormat(extension) ? extension : fallback;
}

bool exportPointCloudFile(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const std::filesystem::path & path,
  std::string & error_message)
{
  if (pointCount(cloud) == 0U) {
    error_message = "Cannot export an empty model cloud.";
    return false;
  }

  try {
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }

    const auto format = detectPointCloudFormat(path, "ply");
    int rc = -1;

    if (hasColorField(cloud)) {
      pcl::PointCloud<pcl::PointXYZRGB> pcl_cloud;
      pcl::fromROSMsg(cloud, pcl_cloud);
      if (format == "pcd") {
        rc = pcl::io::savePCDFileBinary(path.string(), pcl_cloud);
      } else {
        rc = pcl::io::savePLYFileBinary(path.string(), pcl_cloud);
      }
    } else {
      pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
      pcl::fromROSMsg(cloud, pcl_cloud);
      if (format == "pcd") {
        rc = pcl::io::savePCDFileBinary(path.string(), pcl_cloud);
      } else {
        rc = pcl::io::savePLYFileBinary(path.string(), pcl_cloud);
      }
    }

    if (rc != 0) {
      error_message = "PCL failed to write model file: " + path.string();
      return false;
    }
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to export model file: " + std::string(ex.what());
    return false;
  }
}

}  // namespace mapping_runtime::reconstruction
