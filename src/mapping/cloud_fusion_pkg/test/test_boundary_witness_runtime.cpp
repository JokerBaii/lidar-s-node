#include "gtest/gtest.h"

#include <algorithm>
#include <vector>

#include "cloud_fusion_pkg/boundary_witness_runtime.hpp"
#include "cloud_fusion_pkg/fusion_core.hpp"
#include "pcl_conversions/pcl_conversions.h"

namespace cloud_fusion_pkg
{
namespace
{

sensor_msgs::msg::PointCloud2 makePointCloud(const std::vector<bw::Vec3> & points)
{
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.height = 1U;
  cloud.is_dense = true;
  cloud.points.reserve(points.size());

  for (const auto & point : points) {
    pcl::PointXYZRGB pcl_point;
    pcl_point.x = static_cast<float>(point.x);
    pcl_point.y = static_cast<float>(point.y);
    pcl_point.z = static_cast<float>(point.z);
    cloud.points.push_back(pcl_point);
  }

  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  return msg;
}

pcl::PointXYZRGB makeRgbPoint(
  float x,
  float y,
  float z,
  std::uint8_t r = 180U,
  std::uint8_t g = 180U,
  std::uint8_t b = 180U,
  std::uint8_t a = 0U)
{
  pcl::PointXYZRGB point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.r = r;
  point.g = g;
  point.b = b;
  point.a = a;
  return point;
}

FusionTuning makeTestTuning()
{
  FusionTuning tuning;
  tuning.voxel = 0.10;
  tuning.min_lidar = 1U;
  tuning.min_color = 2U;
  tuning.enable_camera_geometry = true;
  tuning.min_camera_geometry = 2U;
  tuning.color_radius = 0;
  tuning.max_color_std = 20.0;
  tuning.max_sensor_gap = 0.20;
  tuning.frame_score = 1.0;
  tuning.min_conf = 0.01;
  tuning.camera_geometry_weight = 0.30;
  tuning.camera_only_min_conf = 0.10;
  tuning.geometry_mode = GeometryFusionMode::kStructureAware;
  tuning.structure_min_points = 4U;
  tuning.structure_planarity_ratio_threshold = 3.0;
  tuning.structure_plane_residual_tolerance_m = 0.02;
  return tuning;
}

void addPlanarPatch(
  pcl::PointCloud<pcl::PointXYZRGB> & cloud,
  float x0,
  float y0,
  float z,
  std::uint8_t r = 180U,
  std::uint8_t g = 180U,
  std::uint8_t b = 180U,
  std::uint8_t a = 0U)
{
  cloud.push_back(makeRgbPoint(x0 + 0.00F, y0 + 0.00F, z, r, g, b, a));
  cloud.push_back(makeRgbPoint(x0 + 0.02F, y0 + 0.00F, z, r, g, b, a));
  cloud.push_back(makeRgbPoint(x0 + 0.04F, y0 + 0.00F, z, r, g, b, a));
  cloud.push_back(makeRgbPoint(x0 + 0.00F, y0 + 0.02F, z, r, g, b, a));
  cloud.push_back(makeRgbPoint(x0 + 0.02F, y0 + 0.02F, z, r, g, b, a));
  cloud.push_back(makeRgbPoint(x0 + 0.04F, y0 + 0.02F, z, r, g, b, a));
}

TEST(BoundaryWitnessRuntimeTest, SummarizesPointCloudAsFull3DBox)
{
  const auto cloud = makePointCloud(
      {
        bw::Vec3{-1.0, 2.0, 0.5},
        bw::Vec3{3.0, -2.0, 4.0}});

  const auto summary = summarizeBoundaryWitnessCloud(cloud, 4.0, 2.0, 0.5);

  ASSERT_TRUE(summary.valid);
  EXPECT_EQ(summary.point_count, 2U);
  EXPECT_DOUBLE_EQ(summary.step.center.x, 1.0);
  EXPECT_DOUBLE_EQ(summary.step.center.y, 0.0);
  EXPECT_DOUBLE_EQ(summary.step.center.z, 2.25);
  EXPECT_DOUBLE_EQ(summary.step.half_extent.x, 2.0);
  EXPECT_DOUBLE_EQ(summary.step.half_extent.y, 2.0);
  EXPECT_DOUBLE_EQ(summary.step.half_extent.z, 1.75);
  EXPECT_DOUBLE_EQ(summary.step.resource, 0.5);
  EXPECT_DOUBLE_EQ(summary.step.safety, 0.5);
}

TEST(BoundaryWitnessRuntimeTest, ShiftsSeparatorOnlyOnConfiguredAxis)
{
  struct Case
  {
    std::string axis;
    int shifted_index;
    double direction;
  };
  const std::vector<Case> cases{{"x", 0, 1.0}, {"Y", 1, -1.0}, {"z", 2, 1.0}};

  for (const auto & item : cases) {
    bw::EdgeNode edge(7, "edge", 1);
    const bw::StepState observed{
      bw::Vec3{10.0, 20.0, 30.0},
      bw::Vec3{1.0, 2.0, 3.0},
      0.8,
      0.2};

    addRuntimeBoundaryWitnessPlans(edge, observed, item.axis, 0.5, 0.25, item.direction);

    ASSERT_EQ(edge.candidates().size(), 3U);
    const auto & shrink = edge.candidates()[1].steps.front();
    EXPECT_DOUBLE_EQ(shrink.half_extent.x, 0.5);
    EXPECT_DOUBLE_EQ(shrink.half_extent.y, 1.0);
    EXPECT_DOUBLE_EQ(shrink.half_extent.z, 1.5);

    const auto & separator = edge.candidates()[2].steps.front();
    const std::vector<double> original_center{
      observed.center.x,
      observed.center.y,
      observed.center.z};
    const std::vector<double> half_extent{
      observed.half_extent.x,
      observed.half_extent.y,
      observed.half_extent.z};
    const std::vector<double> shifted_center{
      separator.center.x,
      separator.center.y,
      separator.center.z};

    for (int i = 0; i < 3; ++i) {
      const double expected = i == item.shifted_index ?
        original_center[i] + item.direction * (half_extent[i] + 0.25) :
        original_center[i];
      EXPECT_DOUBLE_EQ(shifted_center[i], expected);
    }
  }
}

TEST(BoundaryWitnessRuntimeTest, AdaptiveControlsOnlyTightenCameraFusion)
{
  auto tuning = makeTestTuning();
  BoundaryWitnessAdaptiveControls controls;
  controls.adaptive = true;
  controls.min_conf_multiplier = 2.0;
  controls.sensor_gap_multiplier = 0.5;
  controls.frame_score_multiplier = 0.75;

  const auto adapted = applyBoundaryWitnessAdaptiveControls(tuning, controls);

  EXPECT_EQ(adapted.min_lidar, tuning.min_lidar);
  EXPECT_EQ(adapted.geometry_mode, tuning.geometry_mode);
  EXPECT_EQ(adapted.structure_min_points, tuning.structure_min_points);
  EXPECT_TRUE(adapted.enable_camera_geometry);
  EXPECT_LT(adapted.max_sensor_gap, tuning.max_sensor_gap);
  EXPECT_GT(adapted.min_conf, tuning.min_conf);
  EXPECT_LT(adapted.frame_score, tuning.frame_score);
}

TEST(BoundaryWitnessRuntimeTest, AdaptiveControlsCanSuppressCameraWithoutChangingLidarPath)
{
  auto tuning = makeTestTuning();
  BoundaryWitnessAdaptiveControls controls;
  controls.adaptive = true;
  controls.suppress_camera = true;
  controls.min_conf_multiplier = 3.0;

  const auto adapted = applyBoundaryWitnessAdaptiveControls(tuning, controls);

  EXPECT_FALSE(adapted.enable_camera_geometry);
  EXPECT_EQ(adapted.min_lidar, tuning.min_lidar);
  EXPECT_EQ(adapted.voxel, tuning.voxel);
}

TEST(VoxelFusionRuntimeTest, KeepsLidarOnlyGeometryWhenCameraIsMissing)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar;
  lidar.push_back(makeRgbPoint(0.01F, 0.00F, 1.00F));
  lidar.push_back(makeRgbPoint(0.03F, 0.00F, 1.00F));

  const auto fused = buildVoxelFusionCloud(lidar, nullptr, makeTestTuning());

  ASSERT_EQ(fused->size(), 1U);
  EXPECT_NEAR(fused->front().x, 0.02F, 1.0e-5F);
  EXPECT_EQ(fused->front().a, 0U);
}

TEST(VoxelFusionRuntimeTest, UsesPlanarResidualForSharedCameraGeometry)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar;
  addPlanarPatch(lidar, 0.00F, 0.00F, 1.00F);

  pcl::PointCloud<pcl::PointXYZRGB> camera;
  addPlanarPatch(camera, 0.02F, 0.00F, 1.00F, 250U, 10U, 5U, 255U);

  auto tuning = makeTestTuning();
  tuning.camera_geometry_weight = 0.50;
  const auto fused = buildVoxelFusionCloud(lidar, &camera, tuning);

  ASSERT_EQ(fused->size(), 1U);
  EXPECT_GT(fused->front().x, 0.02F);
  EXPECT_LT(fused->front().x, 0.04F);
  EXPECT_EQ(fused->front().r, 250U);
  EXPECT_EQ(fused->front().g, 10U);
  EXPECT_EQ(fused->front().b, 5U);
  EXPECT_EQ(fused->front().a, 255U);
}

TEST(VoxelFusionRuntimeTest, FallsBackToLegacyCentroidWhenStructureIsInsufficient)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar;
  lidar.push_back(makeRgbPoint(0.00F, 0.00F, 1.00F));

  pcl::PointCloud<pcl::PointXYZRGB> camera;
  camera.push_back(makeRgbPoint(0.04F, 0.00F, 1.00F, 250U, 10U, 5U, 255U));
  camera.push_back(makeRgbPoint(0.04F, 0.00F, 1.00F, 250U, 10U, 5U, 255U));
  camera.push_back(makeRgbPoint(0.04F, 0.01F, 1.00F, 250U, 10U, 5U, 255U));
  camera.push_back(makeRgbPoint(0.04F, 0.01F, 1.00F, 250U, 10U, 5U, 255U));

  auto tuning = makeTestTuning();
  tuning.structure_min_points = 8U;
  tuning.camera_geometry_weight = 0.50;
  const auto fused = buildVoxelFusionCloud(lidar, &camera, tuning);

  ASSERT_EQ(fused->size(), 1U);
  EXPECT_GT(fused->front().x, 0.0F);
  EXPECT_LT(fused->front().x, 0.04F);
  EXPECT_EQ(fused->front().a, 255U);
}

TEST(VoxelFusionRuntimeTest, RejectsHighResidualSharedCameraGeometry)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar;
  addPlanarPatch(lidar, 0.00F, 0.00F, 1.00F);

  pcl::PointCloud<pcl::PointXYZRGB> camera;
  addPlanarPatch(camera, 0.00F, 0.00F, 1.06F, 250U, 10U, 5U, 255U);

  auto tuning = makeTestTuning();
  tuning.camera_geometry_weight = 0.50;
  tuning.structure_plane_residual_tolerance_m = 0.02;
  const auto fused = buildVoxelFusionCloud(lidar, &camera, tuning);

  ASSERT_EQ(fused->size(), 1U);
  EXPECT_NEAR(fused->front().z, 1.00F, 1.0e-4F);
  EXPECT_EQ(fused->front().a, 0U);
}

TEST(VoxelFusionRuntimeTest, AddsCameraOnlyGeometryWhenConfidenceIsEnough)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar;
  lidar.push_back(makeRgbPoint(0.00F, 0.00F, 1.00F));

  pcl::PointCloud<pcl::PointXYZRGB> camera;
  camera.push_back(makeRgbPoint(0.30F, 0.00F, 1.00F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.31F, 0.00F, 1.00F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.30F, 0.01F, 1.00F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.31F, 0.01F, 1.00F, 0U, 200U, 20U, 255U));

  const auto fused = buildVoxelFusionCloud(lidar, &camera, makeTestTuning());

  ASSERT_EQ(fused->size(), 2U);
  const auto camera_only = std::find_if(
    fused->begin(),
    fused->end(),
    [](const auto & point) {
      return point.x > 0.20F;
    });
  ASSERT_NE(camera_only, fused->end());
  EXPECT_EQ(camera_only->g, 200U);
  EXPECT_EQ(camera_only->a, 255U);
}

TEST(VoxelFusionRuntimeTest, RejectsCameraOnlyGeometryWhenSupportIsTooLow)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar;
  lidar.push_back(makeRgbPoint(0.00F, 0.00F, 1.00F));

  pcl::PointCloud<pcl::PointXYZRGB> camera;
  camera.push_back(makeRgbPoint(0.30F, 0.00F, 1.00F, 0U, 200U, 20U, 255U));

  const auto fused = buildVoxelFusionCloud(lidar, &camera, makeTestTuning());

  ASSERT_EQ(fused->size(), 1U);
  EXPECT_LT(fused->front().x, 0.10F);
}

TEST(VoxelFusionRuntimeTest, RejectsCameraOnlyGeometryWhenNearPlanarLidarConflicts)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar;
  addPlanarPatch(lidar, 0.00F, 0.00F, 1.00F);

  pcl::PointCloud<pcl::PointXYZRGB> camera;
  camera.push_back(makeRgbPoint(0.13F, 0.01F, 1.08F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.14F, 0.01F, 1.08F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.13F, 0.02F, 1.08F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.14F, 0.02F, 1.08F, 0U, 200U, 20U, 255U));

  auto tuning = makeTestTuning();
  tuning.structure_plane_residual_tolerance_m = 0.02;
  const auto fused = buildVoxelFusionCloud(lidar, &camera, tuning);

  ASSERT_EQ(fused->size(), 1U);
}

TEST(VoxelFusionRuntimeTest, LegacyCentroidModeKeepsCameraOnlyVoxelAsFallback)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar;
  addPlanarPatch(lidar, 0.00F, 0.00F, 1.00F);

  pcl::PointCloud<pcl::PointXYZRGB> camera;
  camera.push_back(makeRgbPoint(0.13F, 0.01F, 1.08F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.14F, 0.01F, 1.08F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.13F, 0.02F, 1.08F, 0U, 200U, 20U, 255U));
  camera.push_back(makeRgbPoint(0.14F, 0.02F, 1.08F, 0U, 200U, 20U, 255U));

  auto tuning = makeTestTuning();
  tuning.geometry_mode = GeometryFusionMode::kLegacyCentroid;
  const auto fused = buildVoxelFusionCloud(lidar, &camera, tuning);

  ASSERT_EQ(fused->size(), 2U);
  const auto camera_only = std::find_if(
    fused->begin(),
    fused->end(),
    [](const auto & point) {
      return point.x > 0.10F;
    });
  ASSERT_NE(camera_only, fused->end());
  EXPECT_EQ(camera_only->a, 255U);
}

}  // namespace
}  // namespace cloud_fusion_pkg
