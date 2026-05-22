#include "mapping_runtime_pkg/boundary_witness/plan_utils.hpp"

#include <algorithm>
#include <sstream>

namespace mapping_runtime::boundary_witness
{

CandidatePlan makePlan(
  int plan_id,
  const std::string & label,
  const std::vector<Vec3> & centers,
  const std::vector<Vec3> & half_extents,
  const std::vector<double> & resources,
  const std::vector<double> & safeties,
  double cost)
{
  CandidatePlan plan;
  plan.plan_id = plan_id;
  plan.label = label;
  plan.local_cost = cost;
  const size_t steps = std::min(
    {centers.size(), half_extents.size(), resources.size(), safeties.size()});
  plan.steps.reserve(steps);
  for (size_t i = 0; i < steps; ++i) {
    plan.steps.push_back({centers[i], half_extents[i], resources[i], safeties[i]});
  }
  return plan;
}

CandidatePlan makePlan(
  int plan_id,
  const std::string & label,
  const std::vector<double> & centers,
  const std::vector<double> & widths,
  const std::vector<double> & resources,
  const std::vector<double> & safeties,
  double cost)
{
  CandidatePlan plan;
  plan.plan_id = plan_id;
  plan.label = label;
  plan.local_cost = cost;
  const size_t steps = std::min({centers.size(), widths.size(), resources.size(), safeties.size()});
  plan.steps.reserve(steps);
  for (size_t i = 0; i < steps; ++i) {
    plan.steps.push_back(
      {Vec3{centers[i], 0.0, 0.0}, Vec3{widths[i], 0.0, 0.0}, resources[i], safeties[i]});
  }
  return plan;
}

CandidatePlan makeSingleStepPlan(
  int plan_id,
  const std::string & label,
  const StepState & step,
  double cost)
{
  CandidatePlan plan;
  plan.plan_id = plan_id;
  plan.label = label;
  plan.local_cost = cost;
  plan.steps.push_back(step);
  return plan;
}

std::string joinInts(const std::vector<int> & values)
{
  std::ostringstream oss;
  for (size_t i = 0; i < values.size(); ++i) {
    if (i > 0U) {
      oss << ",";
    }
    oss << values[i];
  }
  return oss.str();
}

}  // namespace mapping_runtime::boundary_witness
