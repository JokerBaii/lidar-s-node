#include <filesystem>
#include <vector>

#include "gtest/gtest.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "mapping_runtime_pkg/reconstruction/reconstruction_utils.hpp"

namespace mapping_runtime::reconstruction
{
namespace
{

sensor_msgs::msg::PointCloud2 makeXYZCloud()
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.width = 2U;
  cloud.height = 1U;
  cloud.is_dense = true;
  cloud.points.resize(2U);
  cloud.points[0].x = 0.1F;
  cloud.points[0].y = 0.0F;
  cloud.points[0].z = 1.0F;
  cloud.points[1].x = 0.2F;
  cloud.points[1].y = 0.0F;
  cloud.points[1].z = 1.1F;

  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  msg.header.frame_id = "map";
  return msg;
}

pcl::PointCloud<pcl::PointXYZRGB> makeVoxelCloud()
{
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  cloud.width = 3U;
  cloud.height = 1U;
  cloud.is_dense = true;
  cloud.points.resize(3U);

  cloud.points[0].x = 0.10F;
  cloud.points[0].y = 0.10F;
  cloud.points[0].z = 0.10F;
  cloud.points[0].r = 255U;
  cloud.points[0].g = 0U;
  cloud.points[0].b = 0U;

  cloud.points[1].x = 0.20F;
  cloud.points[1].y = 0.10F;
  cloud.points[1].z = 0.10F;
  cloud.points[1].r = 0U;
  cloud.points[1].g = 255U;
  cloud.points[1].b = 0U;

  cloud.points[2].x = 1.20F;
  cloud.points[2].y = 0.10F;
  cloud.points[2].z = 0.10F;
  cloud.points[2].r = 0U;
  cloud.points[2].g = 0U;
  cloud.points[2].b = 255U;

  return cloud;
}

pcl::PointCloud<pcl::PointXYZRGB> makePlanarGridCloud()
{
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  for (int y = 0; y < 5; ++y) {
    for (int x = 0; x < 5; ++x) {
      pcl::PointXYZRGB point;
      point.x = static_cast<float>(x) * 0.05F;
      point.y = static_cast<float>(y) * 0.05F;
      point.z = 0.0F;
      point.r = static_cast<std::uint8_t>(40 + x * 20);
      point.g = static_cast<std::uint8_t>(40 + y * 20);
      point.b = 180U;
      point.a = 255U;
      cloud.push_back(point);
    }
  }
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1U;
  cloud.is_dense = true;
  return cloud;
}

TEST(ReconstructionUtilsTest, ConvertsXyzCloudToVisibleGreyXyzrgb)
{
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  std::string error_message;
  ASSERT_TRUE(toPointXYZRGBCloud(makeXYZCloud(), cloud, error_message)) << error_message;
  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_EQ(cloud[0].r, 180U);
  EXPECT_EQ(cloud[0].g, 180U);
  EXPECT_EQ(cloud[0].b, 180U);
  EXPECT_EQ(cloud[0].a, 255U);
}

TEST(ReconstructionUtilsTest, AggregatesPointsIntoBoundedVoxels)
{
  IncrementalReconstruction reconstruction(0.5, 2U);
  auto cloud = makeVoxelCloud();

  builtin_interfaces::msg::Time stamp;
  stamp.sec = 123;
  ASSERT_TRUE(reconstruction.accumulate(cloud, "map", stamp));
  EXPECT_EQ(reconstruction.frameId(), "map");
  EXPECT_EQ(reconstruction.voxelCount(), 2U);

  const auto snapshot = reconstruction.snapshotCloud();
  ASSERT_NE(snapshot, nullptr);
  ASSERT_EQ(snapshot->size(), 2U);

  bool saw_blended_voxel = false;
  for (const auto & point : snapshot->points) {
    if (point.x < 0.5F) {
      saw_blended_voxel = true;
      EXPECT_NEAR(point.x, 0.15F, 1.0e-3F);
      EXPECT_NEAR(point.y, 0.10F, 1.0e-3F);
      EXPECT_NEAR(point.z, 0.10F, 1.0e-3F);
      EXPECT_EQ(point.r, 128U);
      EXPECT_EQ(point.g, 128U);
      EXPECT_EQ(point.b, 0U);
    }
  }
  EXPECT_TRUE(saw_blended_voxel);

  pcl::PointCloud<pcl::PointXYZRGB> other_frame_cloud;
  pcl::PointXYZRGB point;
  point.x = -0.1F;
  point.y = 0.0F;
  point.z = 0.0F;
  point.r = 10U;
  point.g = 20U;
  point.b = 30U;
  point.a = 255U;
  other_frame_cloud.push_back(point);
  other_frame_cloud.width = 1U;
  other_frame_cloud.height = 1U;
  ASSERT_TRUE(reconstruction.accumulate(other_frame_cloud, "odom", stamp));
  EXPECT_EQ(reconstruction.frameId(), "odom");
  EXPECT_EQ(reconstruction.voxelCount(), 1U);
}

TEST(ReconstructionUtilsTest, BuildsMeshPreviewAndExportsBinaryPly)
{
  const auto cloud = makePlanarGridCloud();
  pcl::PolygonMesh mesh;
  std::string error_message;
  ASSERT_TRUE(buildGreedyProjectionMesh(cloud, 0.11, 2.5, 50, mesh, error_message))
    << error_message;

  const auto triangle_count = countMeshTriangles(mesh);
  EXPECT_GT(triangle_count, 0U);

  const auto marker = makeMeshPreviewMarker(mesh, "map", builtin_interfaces::msg::Time{}, 5U);
  EXPECT_EQ(marker.type, visualization_msgs::msg::Marker::TRIANGLE_LIST);
  EXPECT_EQ(marker.points.size(), 15U);
  EXPECT_EQ(marker.colors.size(), 15U);

  const auto delete_marker = makeMeshPreviewDeleteMarker("map", builtin_interfaces::msg::Time{});
  EXPECT_EQ(delete_marker.action, visualization_msgs::msg::Marker::DELETE);

  const auto temp_root =
    std::filesystem::temp_directory_path() / "mapping_runtime_reconstruction_test";
  std::filesystem::remove_all(temp_root);
  std::filesystem::create_directories(temp_root);
  const auto mesh_path = temp_root / "mesh.ply";

  ASSERT_TRUE(exportPolygonMeshFile(mesh, mesh_path, error_message)) << error_message;
  EXPECT_TRUE(std::filesystem::exists(mesh_path));

  std::filesystem::remove_all(temp_root);
}

}  // namespace
}  // namespace mapping_runtime::reconstruction
