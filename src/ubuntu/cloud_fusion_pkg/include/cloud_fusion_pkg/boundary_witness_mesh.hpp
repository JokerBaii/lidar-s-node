#pragma once

#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace cloud_fusion_pkg
{
namespace boundary_witness
{

struct Interval
{
  double lo = 0.0;
  double hi = 0.0;
};

struct StepState
{
  double center = 0.0;        ///< 中心边界位置。
  double half_width = 0.0;    ///< 可行边界半宽。
  double resource = 0.0;      ///< 共享资源占用，通常归一化到 [0, 1]。
  double safety = 0.0;        ///< 本地安全裕度，>0 表示可接受。
};

struct CandidatePlan
{
  int plan_id = 0;
  std::string label;
  std::vector<StepState> steps;
  double local_cost = 0.0;
};

struct WitnessSketch
{
  int edge_id = -1;
  int chosen_plan_id = -1;
  int horizon = 0;
  double compression_ratio = 0.0;
  double certified_eps_boundary = 0.0;
  double certified_eps_resource = 0.0;
  std::vector<Interval> boundary_lo_hi;
  std::vector<Interval> resource_lo_hi;
  std::vector<double> safety_lb;
};

struct ExactWitness
{
  int edge_id = -1;
  int plan_id = -1;
  int horizon = 0;
  std::vector<StepState> steps;
};

struct ConflictCertificate
{
  int edge_a = -1;
  int edge_b = -1;
  std::vector<int> risky_steps;
  std::string reason;
};

struct EdgeConstraint
{
  int edge_id = -1;
  int assigned_plan_id = -1;
  std::string explanation;
  double boundary_shrink = 0.0;
};

struct GlobalSeparatorPolicy
{
  bool feasible = false;
  double objective = std::numeric_limits<double>::infinity();
  double total_shrink = 0.0;
  double total_local_cost = 0.0;
  int exact_messages = 0;
  std::vector<EdgeConstraint> assignments;
  std::vector<ConflictCertificate> certificates;
};

class EdgeNode
{
public:
  EdgeNode(int id, std::string name, int horizon);

  void addCandidate(const CandidatePlan & plan);
  int id() const;
  const std::string & name() const;
  int horizon() const;
  const std::vector<CandidatePlan> & candidates() const;

  WitnessSketch buildSoundSketch(
    int chosen_plan_id,
    double eps_boundary,
    double eps_resource) const;

  ExactWitness buildExactWitness(int plan_id) const;
  double boundaryWidthForPlan(int plan_id) const;

private:
  const CandidatePlan * getPlan(int plan_id) const;

  int id_;
  std::string name_;
  int horizon_;
  std::vector<CandidatePlan> candidates_;
};

class CloudCoordinator
{
public:
  CloudCoordinator(double shared_capacity, double min_gap, double weak_safety_threshold = 0.12);

  std::vector<ConflictCertificate> detectConflicts(
    const std::vector<WitnessSketch> & sketches) const;

  std::set<int> exactificationFrontier(
    const std::vector<ConflictCertificate> & certificates) const;

  GlobalSeparatorPolicy synthesize(
    const std::vector<EdgeNode> & edges,
    const std::vector<ConflictCertificate> & certificates,
    const std::map<int, ExactWitness> & exacts,
    const std::map<int, int> & default_plan) const;

private:
  struct EvalResult
  {
    bool feasible = false;
    double total_shrink = 0.0;
    double total_cost = 0.0;
    std::vector<int> chosen_plan_index;
  };

  bool pairFeasible(const CandidatePlan & a, const CandidatePlan & b) const;
  const CandidatePlan * findPlan(const EdgeNode & edge, int plan_id) const;
  void dfs(
    const std::vector<EdgeNode> & edges,
    const std::vector<int> & edge_ids,
    const std::map<int, std::vector<int>> & plan_choices,
    size_t idx,
    std::vector<int> & current,
    EvalResult & best) const;
  EvalResult evaluateAssignment(
    const std::vector<EdgeNode> & edges,
    const std::vector<int> & edge_ids,
    const std::vector<int> & chosen) const;

  double capacity_;
  double min_gap_;
  double weak_safety_threshold_;
};

CandidatePlan makePlan(
  int plan_id,
  const std::string & label,
  const std::vector<double> & centers,
  const std::vector<double> & widths,
  const std::vector<double> & resources,
  const std::vector<double> & safeties,
  double cost);

CandidatePlan makeSingleStepPlan(
  int plan_id,
  const std::string & label,
  const StepState & step,
  double cost);

std::string joinInts(const std::vector<int> & values);

}  // namespace boundary_witness
}  // namespace cloud_fusion_pkg
