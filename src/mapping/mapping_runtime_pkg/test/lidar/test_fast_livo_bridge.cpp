#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "sensor_msgs/msg/point_cloud2.hpp"

#define private public
#define MAPPING_RUNTIME_LIDAR_DISABLE_MAIN
#include "../../src/lidar/fast_livo_bridge_node.cpp"
#undef MAPPING_RUNTIME_LIDAR_DISABLE_MAIN
#undef private

namespace mapping_runtime::lidar
{
namespace
{

class RclcppGuard
{
public:
  RclcppGuard()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  ~RclcppGuard()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

sensor_msgs::msg::PointCloud2 makePointXYZINormalCloud()
{
  pcl::PointCloud<pcl::PointXYZINormal> cloud;
  cloud.width = 3U;
  cloud.height = 1U;
  cloud.is_dense = false;
  cloud.points.resize(3U);

  cloud.points[0].x = 0.2F;
  cloud.points[0].y = 0.0F;
  cloud.points[0].z = 0.0F;
  cloud.points[0].intensity = 3.0F;
  cloud.points[0].normal_x = 0.0F;
  cloud.points[0].normal_y = 1.0F;
  cloud.points[0].normal_z = 0.0F;
  cloud.points[0].curvature = 0.10F;

  cloud.points[1].x = 1.0F;
  cloud.points[1].y = 0.2F;
  cloud.points[1].z = 0.1F;
  cloud.points[1].intensity = 42.0F;
  cloud.points[1].normal_x = 1.0F;
  cloud.points[1].normal_y = 0.0F;
  cloud.points[1].normal_z = 0.0F;
  cloud.points[1].curvature = 0.35F;

  cloud.points[2].x = 2.0F;
  cloud.points[2].y = 0.3F;
  cloud.points[2].z = std::numeric_limits<float>::quiet_NaN();
  cloud.points[2].intensity = 99.0F;
  cloud.points[2].normal_x = 0.0F;
  cloud.points[2].normal_y = 0.0F;
  cloud.points[2].normal_z = 1.0F;
  cloud.points[2].curvature = 0.80F;

  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(cloud, output);
  output.header.frame_id = "camera_init";
  return output;
}

sensor_msgs::msg::PointCloud2 makePointXYZCloud()
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.width = 2U;
  cloud.height = 1U;
  cloud.is_dense = true;
  cloud.points.resize(2U);
  cloud.points[0].x = 1.0F;
  cloud.points[0].y = 0.0F;
  cloud.points[0].z = 0.0F;
  cloud.points[1].x = 2.0F;
  cloud.points[1].y = 0.0F;
  cloud.points[1].z = 0.0F;

  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(cloud, output);
  output.header.frame_id = "camera_init";
  return output;
}

bool hasField(const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  return std::any_of(
    cloud.fields.begin(),
    cloud.fields.end(),
    [&name](const auto & field) {
      return field.name == name;
    });
}

TEST(FastLivoBridgeNodeTest, PreprocessPreservesAuxiliaryFieldsAfterFiltering)
{
  RclcppGuard guard;
  (void)guard;

  auto options = rclcpp::NodeOptions();
  options.append_parameter_override("range_origin_frame_id", "");
  options.append_parameter_override("min_range_m", 0.5);
  options.append_parameter_override("max_range_m", 10.0);
  options.append_parameter_override("enable_horizontal_fov_filter", false);
  options.append_parameter_override("voxel_leaf_size_m", 0.0);
  options.append_parameter_override("enable_statistical_outlier_removal", false);
  options.append_parameter_override("statistics_log_period_sec", 0.0);
  FastLivoBridgeNode node(options);

  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(node.preprocessCloud(makePointXYZINormalCloud(), output));
  ASSERT_EQ(output.width, 1U);

  EXPECT_TRUE(hasField(output, "intensity"));
  EXPECT_TRUE(hasField(output, "normal_x"));
  EXPECT_TRUE(hasField(output, "normal_y"));
  EXPECT_TRUE(hasField(output, "normal_z"));
  EXPECT_TRUE(hasField(output, "curvature"));

  pcl::PointCloud<pcl::PointXYZINormal> filtered;
  pcl::fromROSMsg(output, filtered);
  ASSERT_EQ(filtered.size(), 1U);
  EXPECT_FLOAT_EQ(filtered.front().x, 1.0F);
  EXPECT_FLOAT_EQ(filtered.front().intensity, 42.0F);
  EXPECT_FLOAT_EQ(filtered.front().normal_x, 1.0F);
  EXPECT_FLOAT_EQ(filtered.front().normal_y, 0.0F);
  EXPECT_FLOAT_EQ(filtered.front().normal_z, 0.0F);
  EXPECT_FLOAT_EQ(filtered.front().curvature, 0.35F);
}

TEST(FastLivoBridgeNodeTest, PreprocessKeepsSchemaForEmptyFilteredCloud)
{
  RclcppGuard guard;
  (void)guard;

  auto options = rclcpp::NodeOptions();
  options.append_parameter_override("range_origin_frame_id", "");
  options.append_parameter_override("min_range_m", 5.0);
  options.append_parameter_override("max_range_m", 10.0);
  options.append_parameter_override("enable_horizontal_fov_filter", false);
  options.append_parameter_override("voxel_leaf_size_m", 0.0);
  options.append_parameter_override("enable_statistical_outlier_removal", false);
  options.append_parameter_override("statistics_log_period_sec", 0.0);
  FastLivoBridgeNode node(options);

  const auto input = makePointXYZINormalCloud();
  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(node.preprocessCloud(input, output));

  EXPECT_EQ(output.width, 0U);
  EXPECT_EQ(output.height, 1U);
  EXPECT_EQ(output.row_step, 0U);
  EXPECT_EQ(output.fields.size(), input.fields.size());
  EXPECT_TRUE(hasField(output, "curvature"));
}

TEST(FastLivoBridgeNodeTest, OutputCloudReturnsNullWhenTransformIsUnavailable)
{
  RclcppGuard guard;
  (void)guard;

  auto options = rclcpp::NodeOptions();
  options.append_parameter_override("output_frame_id", "map");
  options.append_parameter_override("range_origin_frame_id", "");
  options.append_parameter_override("statistics_log_period_sec", 0.0);
  FastLivoBridgeNode node(options);

  sensor_msgs::msg::PointCloud2 transformed;
  const auto * output = node.outputCloud(makePointXYZCloud(), transformed);
  EXPECT_EQ(output, nullptr);
}

}  // namespace
}  // namespace mapping_runtime::lidar
