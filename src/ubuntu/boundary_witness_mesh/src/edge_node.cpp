#include "boundary_witness_mesh/edge_node.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace boundary_witness_mesh
{

EdgeNode::EdgeNode(int id, std::string name, int horizon)
: id_(id), name_(std::move(name)), horizon_(horizon)
{
  if (horizon_ < 0) {
    throw std::invalid_argument("boundary witness horizon must be non-negative");
  }
}

void EdgeNode::addCandidate(const CandidatePlan & plan)
{
  if (plan.steps.size() != static_cast<size_t>(horizon_)) {
    throw std::invalid_argument("boundary witness candidate length must match edge horizon");
  }
  candidates_.push_back(plan);
}

int EdgeNode::id() const
{
  return id_;
}

const std::string & EdgeNode::name() const
{
  return name_;
}

int EdgeNode::horizon() const
{
  return horizon_;
}

const std::vector<CandidatePlan> & EdgeNode::candidates() const
{
  return candidates_;
}

WitnessSketch EdgeNode::buildSoundSketch(
  int chosen_plan_id,
  double eps_boundary,
  double eps_resource) const
{
  const CandidatePlan * plan = getPlan(chosen_plan_id);
  WitnessSketch sketch;
  sketch.edge_id = id_;
  sketch.chosen_plan_id = chosen_plan_id;
  sketch.horizon = horizon_;
  sketch.certified_eps_boundary = eps_boundary;
  sketch.certified_eps_resource = eps_resource;

  const auto raw_values = static_cast<double>(plan->steps.size() * 9U + 1U);
  sketch.compression_ratio = raw_values > 0.0 ?
    static_cast<double>(plan->steps.size() * 4U) / raw_values : 1.0;

  sketch.boundary_lo_hi.reserve(plan->steps.size());
  sketch.resource_lo_hi.reserve(plan->steps.size());
  sketch.safety_lb.reserve(plan->steps.size());
  for (const auto & step : plan->steps) {
    sketch.boundary_lo_hi.push_back(
      {step.center - step.half_width - eps_boundary,
        step.center + step.half_width + eps_boundary});
    sketch.resource_lo_hi.push_back(
      {std::max(0.0, step.resource - eps_resource),
        step.resource + eps_resource});
    sketch.safety_lb.push_back(step.safety - 0.5 * eps_boundary);
  }
  return sketch;
}

ExactWitness EdgeNode::buildExactWitness(int plan_id) const
{
  const CandidatePlan * plan = getPlan(plan_id);
  return ExactWitness{id_, plan_id, horizon_, plan->steps};
}

double EdgeNode::boundaryWidthForPlan(int plan_id) const
{
  const CandidatePlan * plan = getPlan(plan_id);
  double sum = 0.0;
  for (const auto & step : plan->steps) {
    sum += 2.0 * step.half_width;
  }
  return sum / std::max(1, static_cast<int>(plan->steps.size()));
}

const CandidatePlan * EdgeNode::getPlan(int plan_id) const
{
  for (const auto & plan : candidates_) {
    if (plan.plan_id == plan_id) {
      return &plan;
    }
  }
  throw std::runtime_error("boundary witness plan id not found");
}

}  // namespace boundary_witness_mesh
