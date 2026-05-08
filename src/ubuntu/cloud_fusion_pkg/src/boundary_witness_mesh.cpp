#include "cloud_fusion_pkg/boundary_witness_mesh.hpp"

#include <algorithm>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace cloud_fusion_pkg
{
namespace boundary_witness
{

EdgeNode::EdgeNode(int id, std::string name, int horizon)
: id_(id), name_(std::move(name)), horizon_(horizon)
{
}

void EdgeNode::addCandidate(const CandidatePlan & plan)
{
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

CloudCoordinator::CloudCoordinator(
  double shared_capacity,
  double min_gap,
  double weak_safety_threshold)
: capacity_(shared_capacity),
  min_gap_(min_gap),
  weak_safety_threshold_(weak_safety_threshold)
{
}

std::vector<ConflictCertificate> CloudCoordinator::detectConflicts(
  const std::vector<WitnessSketch> & sketches) const
{
  std::vector<ConflictCertificate> out;
  for (size_t i = 0; i < sketches.size(); ++i) {
    for (size_t j = i + 1; j < sketches.size(); ++j) {
      ConflictCertificate cert;
      cert.edge_a = sketches[i].edge_id;
      cert.edge_b = sketches[j].edge_id;

      const auto steps = std::min(
        {sketches[i].boundary_lo_hi.size(),
          sketches[j].boundary_lo_hi.size(),
          sketches[i].resource_lo_hi.size(),
          sketches[j].resource_lo_hi.size(),
          sketches[i].safety_lb.size(),
          sketches[j].safety_lb.size()});
      for (size_t k = 0; k < steps; ++k) {
        const bool boundary_overlap =
          !(sketches[i].boundary_lo_hi[k].hi + min_gap_ < sketches[j].boundary_lo_hi[k].lo ||
          sketches[j].boundary_lo_hi[k].hi + min_gap_ < sketches[i].boundary_lo_hi[k].lo);
        const bool resource_over =
          sketches[i].resource_lo_hi[k].hi + sketches[j].resource_lo_hi[k].hi > capacity_;
        const bool weak_safety =
          sketches[i].safety_lb[k] < weak_safety_threshold_ ||
          sketches[j].safety_lb[k] < weak_safety_threshold_;
        if ((boundary_overlap && weak_safety) || resource_over) {
          cert.risky_steps.push_back(static_cast<int>(k));
        }
      }

      if (!cert.risky_steps.empty()) {
        cert.reason = "sound-sketch predicts possible conflict";
        out.push_back(cert);
      }
    }
  }
  return out;
}

std::set<int> CloudCoordinator::exactificationFrontier(
  const std::vector<ConflictCertificate> & certificates) const
{
  std::set<int> edges;
  for (const auto & cert : certificates) {
    edges.insert(cert.edge_a);
    edges.insert(cert.edge_b);
  }
  return edges;
}

GlobalSeparatorPolicy CloudCoordinator::synthesize(
  const std::vector<EdgeNode> & edges,
  const std::vector<ConflictCertificate> & certificates,
  const std::map<int, ExactWitness> & exacts,
  const std::map<int, int> & default_plan) const
{
  GlobalSeparatorPolicy policy;
  policy.certificates = certificates;

  std::vector<int> edge_ids;
  std::map<int, std::vector<int>> plan_choices;
  for (const auto & edge : edges) {
    edge_ids.push_back(edge.id());
    if (exacts.find(edge.id()) != exacts.end()) {
      std::vector<int> ids;
      for (const auto & plan : edge.candidates()) {
        ids.push_back(plan.plan_id);
      }
      plan_choices[edge.id()] = ids;
    } else {
      plan_choices[edge.id()] = {default_plan.at(edge.id())};
    }
  }

  EvalResult best;
  std::vector<int> current(edge_ids.size(), -1);
  dfs(edges, edge_ids, plan_choices, 0U, current, best);

  if (!best.feasible) {
    return policy;
  }

  policy.feasible = true;
  policy.total_shrink = best.total_shrink;
  policy.total_local_cost = best.total_cost;
  policy.objective = best.total_shrink + 0.25 * best.total_cost;
  policy.exact_messages = static_cast<int>(exacts.size());
  for (size_t i = 0; i < edge_ids.size(); ++i) {
    const EdgeNode * edge = nullptr;
    for (const auto & candidate_edge : edges) {
      if (candidate_edge.id() == edge_ids[i]) {
        edge = &candidate_edge;
      }
    }
    if (edge == nullptr) {
      continue;
    }

    const int pid = best.chosen_plan_index[i];
    const double base = edge->boundaryWidthForPlan(default_plan.at(edge_ids[i]));
    const double cur = edge->boundaryWidthForPlan(pid);
    const double shrink = std::max(0.0, base - cur);
    std::ostringstream why;
    if (pid == default_plan.at(edge_ids[i])) {
      why << "keep local plan";
    } else {
      why << "switch to plan " << pid << " to separate risky boundary overlap";
    }
    policy.assignments.push_back({edge_ids[i], pid, why.str(), shrink});
  }
  return policy;
}

bool CloudCoordinator::pairFeasible(const CandidatePlan & a, const CandidatePlan & b) const
{
  const size_t steps = std::min(a.steps.size(), b.steps.size());
  for (size_t k = 0; k < steps; ++k) {
    const double a_lo = a.steps[k].center - a.steps[k].half_width;
    const double a_hi = a.steps[k].center + a.steps[k].half_width;
    const double b_lo = b.steps[k].center - b.steps[k].half_width;
    const double b_hi = b.steps[k].center + b.steps[k].half_width;
    const bool overlap = !(a_hi + min_gap_ < b_lo || b_hi + min_gap_ < a_lo);
    const bool resource_ok = a.steps[k].resource + b.steps[k].resource <= capacity_;
    const bool safety_ok = a.steps[k].safety > 0.0 && b.steps[k].safety > 0.0;
    if (overlap || !resource_ok || !safety_ok) {
      return false;
    }
  }
  return true;
}

const CandidatePlan * CloudCoordinator::findPlan(const EdgeNode & edge, int plan_id) const
{
  for (const auto & plan : edge.candidates()) {
    if (plan.plan_id == plan_id) {
      return &plan;
    }
  }
  return nullptr;
}

void CloudCoordinator::dfs(
  const std::vector<EdgeNode> & edges,
  const std::vector<int> & edge_ids,
  const std::map<int, std::vector<int>> & plan_choices,
  size_t idx,
  std::vector<int> & current,
  EvalResult & best) const
{
  if (idx == edge_ids.size()) {
    const EvalResult ev = evaluateAssignment(edges, edge_ids, current);
    if (ev.feasible &&
      (!best.feasible ||
      (ev.total_shrink + 0.25 * ev.total_cost) <
      (best.total_shrink + 0.25 * best.total_cost)))
    {
      best = ev;
    }
    return;
  }

  const auto & choices = plan_choices.at(edge_ids[idx]);
  for (int pid : choices) {
    current[idx] = pid;
    dfs(edges, edge_ids, plan_choices, idx + 1U, current, best);
  }
}

CloudCoordinator::EvalResult CloudCoordinator::evaluateAssignment(
  const std::vector<EdgeNode> & edges,
  const std::vector<int> & edge_ids,
  const std::vector<int> & chosen) const
{
  EvalResult ev;
  ev.feasible = true;
  ev.chosen_plan_index = chosen;

  for (size_t i = 0; i < edge_ids.size(); ++i) {
    const EdgeNode * edge_i = nullptr;
    for (const auto & edge : edges) {
      if (edge.id() == edge_ids[i]) {
        edge_i = &edge;
      }
    }
    if (edge_i == nullptr) {
      ev.feasible = false;
      return ev;
    }

    const CandidatePlan * plan_i = findPlan(*edge_i, chosen[i]);
    if (plan_i == nullptr) {
      ev.feasible = false;
      return ev;
    }

    ev.total_cost += plan_i->local_cost;
    double widest = 0.0;
    for (const auto & plan : edge_i->candidates()) {
      widest = std::max(widest, edge_i->boundaryWidthForPlan(plan.plan_id));
    }
    ev.total_shrink += std::max(0.0, widest - edge_i->boundaryWidthForPlan(chosen[i]));

    for (size_t j = i + 1; j < edge_ids.size(); ++j) {
      const EdgeNode * edge_j = nullptr;
      for (const auto & edge : edges) {
        if (edge.id() == edge_ids[j]) {
          edge_j = &edge;
        }
      }
      if (edge_j == nullptr) {
        ev.feasible = false;
        return ev;
      }

      const CandidatePlan * plan_j = findPlan(*edge_j, chosen[j]);
      if (plan_j == nullptr || !pairFeasible(*plan_i, *plan_j)) {
        ev.feasible = false;
        return ev;
      }
    }
  }
  return ev;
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
    plan.steps.push_back({centers[i], widths[i], resources[i], safeties[i]});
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

}  // namespace boundary_witness
}  // namespace cloud_fusion_pkg
