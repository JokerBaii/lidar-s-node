#include "mapping_runtime_pkg/boundary_witness/cloud_coordinator.hpp"

#include <algorithm>
#include <sstream>

namespace mapping_runtime::boundary_witness
{

namespace
{

bool separatedOnAxis(
  double a_lo,
  double a_hi,
  double b_lo,
  double b_hi,
  double min_gap)
{
  return a_hi + min_gap < b_lo || b_hi + min_gap < a_lo;
}

bool boxesOverlapWithGap(const Box3 & a, const Box3 & b, double min_gap)
{
  return !(
    separatedOnAxis(a.lo.x, a.hi.x, b.lo.x, b.hi.x, min_gap) ||
    separatedOnAxis(a.lo.y, a.hi.y, b.lo.y, b.hi.y, min_gap) ||
    separatedOnAxis(a.lo.z, a.hi.z, b.lo.z, b.hi.z, min_gap));
}

Box3 stepBoundaryBox(const StepState & step)
{
  return Box3{
    Vec3{
      step.center.x - step.half_extent.x,
      step.center.y - step.half_extent.y,
      step.center.z - step.half_extent.z},
    Vec3{
      step.center.x + step.half_extent.x,
      step.center.y + step.half_extent.y,
      step.center.z + step.half_extent.z}};
}

}  // namespace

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
        {sketches[i].boundary_boxes.size(),
          sketches[j].boundary_boxes.size(),
          sketches[i].resource_lo_hi.size(),
          sketches[j].resource_lo_hi.size(),
          sketches[i].safety_lb.size(),
          sketches[j].safety_lb.size()});
      for (size_t k = 0; k < steps; ++k) {
        const bool boundary_overlap =
          boxesOverlapWithGap(
          sketches[i].boundary_boxes[k], sketches[j].boundary_boxes[k],
          min_gap_);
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
  const std::map<int, std::vector<ExactWitness>> & exacts,
  const std::map<int, int> & default_plan) const
{
  GlobalSeparatorPolicy policy;
  policy.certificates = certificates;

  std::vector<int> edge_ids;
  std::map<int, std::vector<int>> plan_choices;
  for (const auto & edge : edges) {
    edge_ids.push_back(edge.id());
    const auto exact_it = exacts.find(edge.id());
    if (exact_it != exacts.end()) {
      std::vector<int> ids;
      for (const auto & witness : exact_it->second) {
        if (witness.edge_id != edge.id() || findPlan(edge, witness.plan_id) == nullptr) {
          continue;
        }
        if (std::find(ids.begin(), ids.end(), witness.plan_id) == ids.end()) {
          ids.push_back(witness.plan_id);
        }
      }
      if (ids.empty()) {
        return policy;
      }
      plan_choices[edge.id()] = ids;
    } else {
      plan_choices[edge.id()] = {default_plan.at(edge.id())};
    }
  }

  EvalResult best;
  std::vector<int> current(edge_ids.size(), -1);
  dfs(edges, edge_ids, plan_choices, exacts, 0U, current, best);

  if (!best.feasible) {
    return policy;
  }

  policy.feasible = true;
  policy.total_shrink = best.total_shrink;
  policy.total_local_cost = best.total_cost;
  policy.objective = best.total_shrink + 0.25 * best.total_cost;
  policy.exact_messages = static_cast<int>(
    std::count_if(
      exacts.begin(),
      exacts.end(),
      [](const auto & item) {return !item.second.empty();}));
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
    const double base = edge->boundarySizeForPlan(default_plan.at(edge_ids[i]));
    const double cur = edge->boundarySizeForPlan(pid);
    const double shrink = std::max(0.0, base - cur);
    std::ostringstream why;
    if (pid == default_plan.at(edge_ids[i])) {
      why << "keep local plan";
    } else {
      why << "switch to plan " << pid << " to separate risky 3D boundary overlap";
    }
    policy.assignments.push_back({edge_ids[i], pid, why.str(), shrink});
  }
  return policy;
}

bool CloudCoordinator::pairFeasible(const CandidatePlan & a, const CandidatePlan & b) const
{
  const size_t steps = std::min(a.steps.size(), b.steps.size());
  for (size_t k = 0; k < steps; ++k) {
    const bool overlap =
      boxesOverlapWithGap(stepBoundaryBox(a.steps[k]), stepBoundaryBox(b.steps[k]), min_gap_);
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

const ExactWitness * CloudCoordinator::findExactWitness(
  const std::map<int, std::vector<ExactWitness>> & exacts,
  int edge_id,
  int plan_id) const
{
  const auto exact_it = exacts.find(edge_id);
  if (exact_it == exacts.end()) {
    return nullptr;
  }

  for (const auto & witness : exact_it->second) {
    if (witness.edge_id == edge_id && witness.plan_id == plan_id) {
      return &witness;
    }
  }
  return nullptr;
}

std::optional<CandidatePlan> CloudCoordinator::resolvePlan(
  const EdgeNode & edge,
  int plan_id,
  const std::map<int, std::vector<ExactWitness>> & exacts) const
{
  const CandidatePlan * base = findPlan(edge, plan_id);
  if (base == nullptr) {
    return std::nullopt;
  }

  CandidatePlan resolved = *base;
  const ExactWitness * exact = findExactWitness(exacts, edge.id(), plan_id);
  if (exact != nullptr) {
    resolved.steps = exact->steps;
  }
  return resolved;
}

void CloudCoordinator::dfs(
  const std::vector<EdgeNode> & edges,
  const std::vector<int> & edge_ids,
  const std::map<int, std::vector<int>> & plan_choices,
  const std::map<int, std::vector<ExactWitness>> & exacts,
  size_t idx,
  std::vector<int> & current,
  EvalResult & best) const
{
  if (idx == edge_ids.size()) {
    const EvalResult ev = evaluateAssignment(edges, edge_ids, current, exacts);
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
    dfs(edges, edge_ids, plan_choices, exacts, idx + 1U, current, best);
  }
}

CloudCoordinator::EvalResult CloudCoordinator::evaluateAssignment(
  const std::vector<EdgeNode> & edges,
  const std::vector<int> & edge_ids,
  const std::vector<int> & chosen,
  const std::map<int, std::vector<ExactWitness>> & exacts) const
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

    const auto plan_i = resolvePlan(*edge_i, chosen[i], exacts);
    if (!plan_i.has_value()) {
      ev.feasible = false;
      return ev;
    }

    ev.total_cost += plan_i->local_cost;
    double widest = 0.0;
    for (const auto & plan : edge_i->candidates()) {
      widest = std::max(widest, edge_i->boundarySizeForPlan(plan.plan_id));
    }
    ev.total_shrink += std::max(0.0, widest - edge_i->boundarySizeForPlan(chosen[i]));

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

      const auto plan_j = resolvePlan(*edge_j, chosen[j], exacts);
      if (!plan_j.has_value() || !pairFeasible(*plan_i, *plan_j)) {
        ev.feasible = false;
        return ev;
      }
    }
  }
  return ev;
}

}  // namespace mapping_runtime::boundary_witness
