#pragma once

#include <string>
#include <vector>

#include "mapping_runtime_pkg/boundary_witness/types.hpp"

namespace mapping_runtime::boundary_witness
{

/**
 * @brief 边缘节点的本地计划容器和 witness 生成器。
 *
 * EdgeNode 持有一个边缘节点在当前预测时域内的候选计划，并负责把默认计划
 * 转换为 SOUND sketch，或在 exactification 阶段返回精确 witness。
 */
class EdgeNode
{
public:
  /**
   * @brief 构造边缘节点。
   *
   * @param id 全局唯一的边缘编号。
   * @param name 可读节点名称。
   * @param horizon 预测时域步数。
   */
  EdgeNode(int id, std::string name, int horizon);

  /**
   * @brief 添加一个本地候选计划。
   *
   * @param plan 待加入的候选计划。
   */
  void addCandidate(const CandidatePlan & plan);

  /**
   * @brief 返回边缘编号。
   */
  int id() const;

  /**
   * @brief 返回边缘名称。
   */
  const std::string & name() const;

  /**
   * @brief 返回预测时域步数。
   */
  int horizon() const;

  /**
   * @brief 返回当前边缘的候选计划列表。
   */
  const std::vector<CandidatePlan> & candidates() const;

  /**
   * @brief 根据指定计划生成认证三维 SOUND sketch。
   *
   * @param chosen_plan_id 默认计划编号。
   * @param eps_boundary 三维边界每个坐标轴上的认证误差上界。
   * @param eps_resource 资源认证误差上界。
   * @return 可由协调端直接使用的有界 sketch。
   */
  WitnessSketch buildSoundSketch(
    int chosen_plan_id,
    double eps_boundary,
    double eps_resource) const;

  /**
   * @brief 根据指定计划生成精确 witness。
   *
   * @param plan_id 计划编号。
   * @return 包含完整状态序列的精确 witness。
   */
  ExactWitness buildExactWitness(int plan_id) const;

  /**
   * @brief 计算指定计划的平均三维边界尺寸。
   *
   * @param plan_id 计划编号。
   * @return 预测时域内平均包围盒对角线长度。
   */
  double boundarySizeForPlan(int plan_id) const;

  /**
   * @brief 兼容旧接口，等价于 boundarySizeForPlan。
   */
  double boundaryWidthForPlan(int plan_id) const;

private:
  const CandidatePlan * getPlan(int plan_id) const;

  int id_;
  std::string name_;
  int horizon_;
  std::vector<CandidatePlan> candidates_;
};

}  // namespace mapping_runtime::boundary_witness
