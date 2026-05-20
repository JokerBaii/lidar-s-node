#include "cloud_fusion_pkg/boundary_witness_runtime.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include "cloud_fusion_pkg/point_cloud_utils.hpp"

namespace cloud_fusion_pkg
{

BoundaryWitnessSummary summarizeBoundaryWitnessCloud(
  const sensor_msgs::msg::PointCloud2 & cloud,
  double resource_points,
  double min_support_points,
  double safety_scale)
{
  BoundaryWitnessSummary summary;
  pcl::PointCloud<pcl::PointXYZRGB> xyzrgb;
  if (!toXYZRGBCloud(cloud, xyzrgb) || xyzrgb.empty()) {
    return summary;
  }

  bw::Vec3 min_bound{
    std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity()};
  bw::Vec3 max_bound{
    -std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity()};

  for (const auto & point : xyzrgb.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }

    min_bound.x = std::min(min_bound.x, static_cast<double>(point.x));
    min_bound.y = std::min(min_bound.y, static_cast<double>(point.y));
    min_bound.z = std::min(min_bound.z, static_cast<double>(point.z));
    max_bound.x = std::max(max_bound.x, static_cast<double>(point.x));
    max_bound.y = std::max(max_bound.y, static_cast<double>(point.y));
    max_bound.z = std::max(max_bound.z, static_cast<double>(point.z));
    ++summary.point_count;
  }

  if (summary.point_count == 0U || !std::isfinite(min_bound.x) ||
    !std::isfinite(min_bound.y) || !std::isfinite(min_bound.z) ||
    !std::isfinite(max_bound.x) || !std::isfinite(max_bound.y) ||
    !std::isfinite(max_bound.z))
  {
    return summary;
  }

  const double safe_resource_points = std::max(1.0, resource_points);
  const double safe_support_points = std::max(1.0, min_support_points);
  summary.valid = true;
  summary.step.center = bw::Vec3{
    0.5 * (min_bound.x + max_bound.x),
    0.5 * (min_bound.y + max_bound.y),
    0.5 * (min_bound.z + max_bound.z)};
  summary.step.half_extent = bw::Vec3{
    std::max(0.001, 0.5 * (max_bound.x - min_bound.x)),
    std::max(0.001, 0.5 * (max_bound.y - min_bound.y)),
    std::max(0.001, 0.5 * (max_bound.z - min_bound.z))};
  summary.step.resource = std::clamp(
    static_cast<double>(summary.point_count) / safe_resource_points,
    0.0,
    1.0);
  summary.step.safety = std::clamp(
    safety_scale * static_cast<double>(summary.point_count) / safe_support_points,
    0.0,
    1.0);
  return summary;
}

int boundaryWitnessAxisIndex(const std::string & axis)
{
  if (axis == "y" || axis == "Y") {
    return 1;
  }
  if (axis == "z" || axis == "Z") {
    return 2;
  }
  return 0;
}

double boundaryWitnessAxisHalfExtent(const bw::Vec3 & half_extent, int axis_index)
{
  if (axis_index == 1) {
    return half_extent.y;
  }
  if (axis_index == 2) {
    return half_extent.z;
  }
  return half_extent.x;
}

void shiftBoundaryWitnessCenter(bw::Vec3 & center, int axis_index, double delta)
{
  if (axis_index == 1) {
    center.y += delta;
    return;
  }
  if (axis_index == 2) {
    center.z += delta;
    return;
  }
  center.x += delta;
}

double maxBoundaryWitnessResourcePressure(
  const std::vector<bw::WitnessSketch> & sketches)
{
  double pressure = 0.0;
  for (std::size_t i = 0; i < sketches.size(); ++i) {
    for (std::size_t j = i + 1U; j < sketches.size(); ++j) {
      const std::size_t steps = std::min(
        sketches[i].resource_lo_hi.size(),
        sketches[j].resource_lo_hi.size());
      for (std::size_t k = 0; k < steps; ++k) {
        pressure = std::max(
          pressure,
          sketches[i].resource_lo_hi[k].hi + sketches[j].resource_lo_hi[k].hi);
      }
    }
  }
  return pressure;
}

void addRuntimeBoundaryWitnessPlans(
  bw::EdgeNode & edge,
  const bw::StepState & observed,
  const std::string & axis,
  double shrink_ratio,
  double min_gap,
  double shift_direction)
{
  const double safe_shrink = std::clamp(shrink_ratio, 0.1, 1.0);
  edge.addCandidate(bw::makeSingleStepPlan(0, "observed", observed, 0.0));

  auto shrink = observed;
  shrink.half_extent = bw::Vec3{
    std::max(0.001, observed.half_extent.x * safe_shrink),
    std::max(0.001, observed.half_extent.y * safe_shrink),
    std::max(0.001, observed.half_extent.z * safe_shrink)};
  shrink.resource = std::clamp(observed.resource * safe_shrink, 0.0, 1.0);
  shrink.safety = std::clamp(observed.safety + 0.10, 0.0, 1.0);
  edge.addCandidate(bw::makeSingleStepPlan(1, "shrink-boundary", shrink, 0.35));

  auto separator = shrink;
  const int axis_index = boundaryWitnessAxisIndex(axis);
  const double shift =
    shift_direction * (boundaryWitnessAxisHalfExtent(observed.half_extent, axis_index) + min_gap);
  shiftBoundaryWitnessCenter(separator.center, axis_index, shift);
  separator.resource = std::clamp(observed.resource * safe_shrink * safe_shrink, 0.0, 1.0);
  separator.safety = std::clamp(observed.safety + 0.20, 0.0, 1.0);
  edge.addCandidate(bw::makeSingleStepPlan(2, "separator-shift", separator, 0.70));
}

std::string summarizeBoundaryWitnessAssignments(
  const bw::GlobalSeparatorPolicy & policy)
{
  std::ostringstream oss;
  for (std::size_t i = 0; i < policy.assignments.size(); ++i) {
    if (i > 0U) {
      oss << "; ";
    }
    const auto & assignment = policy.assignments[i];
    oss << "edge " << assignment.edge_id << "->plan " << assignment.assigned_plan_id
        << " shrink=" << assignment.boundary_shrink;
  }
  return oss.str();
}

FusionTuning applyBoundaryWitnessAdaptiveControls(
  const FusionTuning & base,
  const BoundaryWitnessAdaptiveControls & controls)
{
  FusionTuning tuned = base;
  if (!controls.adaptive) {
    return tuned;
  }

  tuned.enable_camera_geometry = tuned.enable_camera_geometry && !controls.suppress_camera;
  tuned.max_sensor_gap = std::max(0.0, tuned.max_sensor_gap * controls.sensor_gap_multiplier);
  tuned.frame_score = std::clamp(tuned.frame_score * controls.frame_score_multiplier, 0.0, 1.0);
  tuned.min_conf = std::clamp(tuned.min_conf * controls.min_conf_multiplier, 0.0, 1.0);
  tuned.camera_only_min_conf = std::clamp(
    tuned.camera_only_min_conf * controls.min_conf_multiplier,
    0.0,
    1.0);
  return tuned;
}

}  // namespace cloud_fusion_pkg
