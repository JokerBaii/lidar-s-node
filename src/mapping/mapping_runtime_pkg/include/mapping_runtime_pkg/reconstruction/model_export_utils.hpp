#pragma once

#include <cstddef>
#include <filesystem>
#include <string>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace mapping_runtime::reconstruction
{

std::size_t pointCount(const sensor_msgs::msg::PointCloud2 & cloud);

bool compatiblePointCloudLayout(
  const sensor_msgs::msg::PointCloud2 & lhs,
  const sensor_msgs::msg::PointCloud2 & rhs,
  std::string & error_message);

bool appendPointCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  sensor_msgs::msg::PointCloud2 & output,
  std::string & error_message);

std::string detectPointCloudFormat(
  const std::filesystem::path & path,
  const std::string & fallback_format);

bool exportPointCloudFile(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const std::filesystem::path & path,
  std::string & error_message);

}  // namespace mapping_runtime::reconstruction
