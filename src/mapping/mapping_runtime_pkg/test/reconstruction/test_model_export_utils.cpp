#include <filesystem>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "mapping_runtime_pkg/reconstruction/model_export_utils.hpp"

namespace mapping_runtime::reconstruction
{
namespace
{

sensor_msgs::msg::PointCloud2 makeXYZCloud(const std::vector<float> & xs)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.width = static_cast<std::uint32_t>(xs.size());
  cloud.height = 1U;
  cloud.is_dense = true;
  cloud.points.resize(xs.size());

  for (std::size_t i = 0; i < xs.size(); ++i) {
    cloud.points[i].x = xs[i];
    cloud.points[i].y = 0.0F;
    cloud.points[i].z = 1.0F;
  }

  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  msg.header.frame_id = "map";
  return msg;
}

sensor_msgs::msg::PointCloud2 makeXYZRGBCloud()
{
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  cloud.width = 1U;
  cloud.height = 1U;
  cloud.is_dense = true;
  cloud.points.resize(1U);
  cloud.points[0].x = 0.0F;
  cloud.points[0].y = 0.0F;
  cloud.points[0].z = 1.0F;
  cloud.points[0].r = 255U;
  cloud.points[0].g = 0U;
  cloud.points[0].b = 0U;

  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  msg.header.frame_id = "map";
  return msg;
}

TEST(ModelExportUtilsTest, AppendsCompatiblePointCloudsIntoSingleUnorganizedCloud)
{
  auto output = makeXYZCloud({1.0F, 2.0F});
  const auto input = makeXYZCloud({3.0F});

  std::string error_message;
  ASSERT_TRUE(appendPointCloud(input, output, error_message)) << error_message;
  EXPECT_EQ(pointCount(output), 3U);
  EXPECT_EQ(output.height, 1U);
  EXPECT_EQ(output.width, 3U);
  EXPECT_EQ(output.row_step, output.point_step * output.width);
  EXPECT_EQ(output.data.size(), static_cast<std::size_t>(output.row_step));
}

TEST(ModelExportUtilsTest, RejectsIncompatiblePointCloudLayouts)
{
  auto output = makeXYZCloud({1.0F});
  const auto input = makeXYZRGBCloud();

  std::string error_message;
  EXPECT_FALSE(appendPointCloud(input, output, error_message));
  EXPECT_FALSE(error_message.empty());
}

TEST(ModelExportUtilsTest, DetectsPointCloudFormatFromExtensionOrFallback)
{
  EXPECT_EQ(detectPointCloudFormat("model.pcd", "ply"), "pcd");
  EXPECT_EQ(detectPointCloudFormat("model.unknown", "pcd"), "pcd");
  EXPECT_EQ(detectPointCloudFormat("model", "unsupported"), "ply");
}

TEST(ModelExportUtilsTest, ExportsPointCloudToPlyAndPcd)
{
  const auto cloud = makeXYZCloud({1.0F, 2.0F, 3.0F});
  const auto temp_root = std::filesystem::temp_directory_path() /
    "mapping_runtime_model_export_test";
  std::filesystem::remove_all(temp_root);
  std::filesystem::create_directories(temp_root);

  const auto ply_path = temp_root / "model.ply";
  const auto pcd_path = temp_root / "model.pcd";

  std::string error_message;
  ASSERT_TRUE(exportPointCloudFile(cloud, ply_path, error_message)) << error_message;
  ASSERT_TRUE(exportPointCloudFile(cloud, pcd_path, error_message)) << error_message;
  EXPECT_TRUE(std::filesystem::exists(ply_path));
  EXPECT_TRUE(std::filesystem::exists(pcd_path));

  std::filesystem::remove_all(temp_root);
}

}  // namespace
}  // namespace mapping_runtime::reconstruction
