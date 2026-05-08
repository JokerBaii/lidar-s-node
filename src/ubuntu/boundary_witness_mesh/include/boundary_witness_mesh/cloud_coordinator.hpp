#pragma once

#include <map>
#include <optional>
#include <set>
#include <vector>

#include "boundary_witness_mesh/edge_node.hpp"
#include "boundary_witness_mesh/types.hpp"

namespace boundary_witness_mesh
{

/**
 * @brief 协调端的 sketch 冲突检测和 separator 合成器。
 */
class CloudCoordinator
{
public:
  /**
   * @brief 构造协调器。
   *
   * @param shared_capacity 两个边缘节点合计允许的资源容量。
   * @param min_gap 两个边界区间之间要求保留的最小间隙。
   * @param weak_safety_threshold 判定 sketch 安全裕度偏弱的阈值。
   */
  CloudCoordinator(double shared_capacity, double min_gap, double weak_safety_threshold = 0.12);

  /**
   * @brief 仅根据 SOUND sketch 检测潜在跨边缘冲突。
   *
   * @param sketches 边缘节点上传的有界 sketch 列表。
   * @return 可能需要 exactification 的冲突证书集合。
   */
  std::vector<ConflictCertificate> detectConflicts(
    const std::vector<WitnessSketch> & sketches) const;

  /**
   * @brief 从冲突证书中提取需要请求精确 witness 的边缘集合。
   *
   * @param certificates sketch 阶段生成的冲突证书。
   * @return 需要 exactification 的边缘编号集合。
   */
  std::set<int> exactificationFrontier(
    const std::vector<ConflictCertificate> & certificates) const;

  /**
   * @brief 合成全局 separator 策略。
   *
   * @param edges 可参与合成的边缘节点。
   * @param certificates 触发合成的冲突证书。
   * @param exacts exactification 阶段按边缘返回的精确候选 witness。
   * @param default_plan 每个边缘节点的默认计划编号。
   * @return 全局 separator 策略；不可行时 feasible 为 false。
   */
  GlobalSeparatorPolicy synthesize(
    const std::vector<EdgeNode> & edges,
    const std::vector<ConflictCertificate> & certificates,
    const std::map<int, std::vector<ExactWitness>> & exacts,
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
  const ExactWitness * findExactWitness(
    const std::map<int, std::vector<ExactWitness>> & exacts,
    int edge_id,
    int plan_id) const;
  std::optional<CandidatePlan> resolvePlan(
    const EdgeNode & edge,
    int plan_id,
    const std::map<int, std::vector<ExactWitness>> & exacts) const;
  void dfs(
    const std::vector<EdgeNode> & edges,
    const std::vector<int> & edge_ids,
    const std::map<int, std::vector<int>> & plan_choices,
    const std::map<int, std::vector<ExactWitness>> & exacts,
    size_t idx,
    std::vector<int> & current,
    EvalResult & best) const;
  EvalResult evaluateAssignment(
    const std::vector<EdgeNode> & edges,
    const std::vector<int> & edge_ids,
    const std::vector<int> & chosen,
    const std::map<int, std::vector<ExactWitness>> & exacts) const;

  double capacity_;
  double min_gap_;
  double weak_safety_threshold_;
};

}  // namespace boundary_witness_mesh
