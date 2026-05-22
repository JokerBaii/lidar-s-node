#pragma once

#include "sensor_msgs/msg/point_cloud2.hpp"

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

namespace mapping_runtime::fusion
{

/**
 * @brief 将任意含 x/y/z 的 PointCloud2 适配成内部 `PointXYZRGB` 表示。
 *
 * 这里的 RGB 只表示“当前帧是否存在真实颜色证据”；最终是否发布 RGB 字段由
 * `toROSMsgWithRealColorOnly` 决定。
 */
bool toXYZRGBCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  pcl::PointCloud<pcl::PointXYZRGB> & output);

/// 按传感器原点对内部点云做距离过滤。
pcl::PointCloud<pcl::PointXYZRGB>::Ptr rangeFilteredCloud(
  const pcl::PointCloud<pcl::PointXYZRGB> & input,
  double min_range_m,
  double max_range_m,
  bool apply_range_limits,
  double origin_x,
  double origin_y,
  double origin_z);

/// 对内部点云应用统计离群点剔除。
pcl::PointCloud<pcl::PointXYZRGB>::Ptr outlierFilteredCloud(
  const pcl::PointCloud<pcl::PointXYZRGB>::Ptr & input,
  bool enabled,
  int mean_k,
  double stddev_mul_thresh);

/// 判断内部点云里是否存在真实颜色观测。
bool hasRealColorSamples(const pcl::PointCloud<pcl::PointXYZRGB> & cloud);

/**
 * @brief 只在存在真实颜色时发布 XYZRGB，否则回退成 XYZ。
 */
void toROSMsgWithRealColorOnly(
  pcl::PointCloud<pcl::PointXYZRGB> & input,
  sensor_msgs::msg::PointCloud2 & output);

}  // namespace mapping_runtime::fusion
