#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "mapping_runtime_pkg/boundary_witness/boundary_witness_mesh.hpp"
#include "mapping_runtime_pkg/fusion/fusion_core.hpp"

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

namespace mapping_runtime::fusion
{

namespace bw = mapping_runtime::boundary_witness;

/**
 * @brief Boundary Witness Mesh 对融合层的运行时反馈。
 *
 * 这些控制只会收紧相机侧证据，不会改变 LiDAR 主几何输出路径。
 */
struct BoundaryWitnessAdaptiveControls
{
  bool scanned = false;
  bool conflict = false;
  bool adaptive = false;
  bool suppress_camera = false;
  double min_conf_multiplier = 1.0;
  double sensor_gap_multiplier = 1.0;
  double frame_score_multiplier = 1.0;
  double objective = 0.0;
  double total_shrink = 0.0;
  std::string reason;
};

/**
 * @brief 将一帧点云压缩成供 BWM 评估的包围盒摘要。
 */
struct BoundaryWitnessSummary
{
  bool valid = false;
  bw::StepState step;
  std::size_t point_count = 0U;
};

BoundaryWitnessSummary summarizeBoundaryWitnessCloud(
  const pcl::PointCloud<pcl::PointXYZRGB> & cloud,
  double resource_points,
  double min_support_points,
  double safety_scale);

int boundaryWitnessAxisIndex(const std::string & axis);

double boundaryWitnessAxisHalfExtent(const bw::Vec3 & half_extent, int axis_index);

void shiftBoundaryWitnessCenter(bw::Vec3 & center, int axis_index, double delta);

double maxBoundaryWitnessResourcePressure(
  const std::vector<bw::WitnessSketch> & sketches);

void addRuntimeBoundaryWitnessPlans(
  bw::EdgeNode & edge,
  const bw::StepState & observed,
  const std::string & axis,
  double shrink_ratio,
  double min_gap,
  double shift_direction);

std::string summarizeBoundaryWitnessAssignments(
  const bw::GlobalSeparatorPolicy & policy);

/**
 * @brief 把 BWM 风险决策投影回融合参数。
 */
FusionTuning applyBoundaryWitnessAdaptiveControls(
  const FusionTuning & base,
  const BoundaryWitnessAdaptiveControls & controls);

}  // namespace mapping_runtime::fusion
