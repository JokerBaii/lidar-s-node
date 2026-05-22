#pragma once

#include <string>
#include <vector>

#include "mapping_runtime_pkg/boundary_witness/types.hpp"

namespace mapping_runtime::boundary_witness
{

/**
 * @brief 根据三维分列数组创建候选计划。
 *
 * @param plan_id 计划编号。
 * @param label 计划名称。
 * @param centers 每步三维边界中心。
 * @param half_extents 每步三维边界半轴长度。
 * @param resources 每步资源占用。
 * @param safeties 每步安全裕度。
 * @param cost 局部计划代价。
 * @return 长度取所有输入序列最短值的候选计划。
 */
CandidatePlan makePlan(
  int plan_id,
  const std::string & label,
  const std::vector<Vec3> & centers,
  const std::vector<Vec3> & half_extents,
  const std::vector<double> & resources,
  const std::vector<double> & safeties,
  double cost);

/**
 * @brief 兼容旧的一维分列数组创建候选计划，映射到 x 轴薄三维边界。
 *
 * @param centers 每步 x 轴中心位置。
 * @param widths 每步 x 轴半宽。
 */
CandidatePlan makePlan(
  int plan_id,
  const std::string & label,
  const std::vector<double> & centers,
  const std::vector<double> & widths,
  const std::vector<double> & resources,
  const std::vector<double> & safeties,
  double cost);

/**
 * @brief 创建单步候选计划。
 *
 * @param plan_id 计划编号。
 * @param label 计划名称。
 * @param step 单步状态。
 * @param cost 局部计划代价。
 * @return 只包含一个预测步的候选计划。
 */
CandidatePlan makeSingleStepPlan(
  int plan_id,
  const std::string & label,
  const StepState & step,
  double cost);

/**
 * @brief 将整数列表格式化为逗号分隔字符串。
 *
 * @param values 待格式化整数。
 * @return 逗号分隔字符串。
 */
std::string joinInts(const std::vector<int> & values);

}  // namespace mapping_runtime::boundary_witness
