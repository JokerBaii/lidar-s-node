#pragma once

#include <limits>
#include <string>
#include <vector>

namespace mapping_runtime::boundary_witness
{

/**
 * @brief 三维向量，用于表达边界中心、半轴长度或坐标上下界。
 */
struct Vec3
{
  double x = 0.0;  ///< x 轴分量。
  double y = 0.0;  ///< y 轴分量。
  double z = 0.0;  ///< z 轴分量。
};

/**
 * @brief 一维闭区间，用于表达认证后的资源范围。
 */
struct Interval
{
  double lo = 0.0;  ///< 区间下界。
  double hi = 0.0;  ///< 区间上界。
};

/**
 * @brief 三维轴对齐闭包围盒，用于表达认证后的空间边界范围。
 */
struct Box3
{
  Vec3 lo;  ///< 三个坐标轴上的下界。
  Vec3 hi;  ///< 三个坐标轴上的上界。
};

/**
 * @brief 单个预测步的边界、资源和安全状态。
 */
struct StepState
{
  Vec3 center;        ///< 三维空间边界中心。
  Vec3 half_extent;   ///< 三维轴对齐边界半轴长度。
  double resource = 0.0;  ///< 共享资源占用，通常归一化到 [0, 1]。
  double safety = 0.0;    ///< 本地安全裕度，>0 表示可接受。

  StepState() = default;

  StepState(
    Vec3 center_in,
    Vec3 half_extent_in,
    double resource_in,
    double safety_in)
  : center(center_in),
    half_extent(half_extent_in),
    resource(resource_in),
    safety(safety_in)
  {
  }

  /**
   * @brief 兼容旧的一维状态构造，映射为 x 轴上的薄三维边界。
   */
  StepState(
    double center_x,
    double half_width,
    double resource_in,
    double safety_in)
  : StepState(
      Vec3{center_x, 0.0, 0.0},
      Vec3{half_width, 0.0, 0.0},
      resource_in,
      safety_in)
  {
  }
};

/**
 * @brief 边缘节点可选的局部计划。
 */
struct CandidatePlan
{
  int plan_id = 0;  ///< 计划编号，在单个边缘节点内唯一。
  std::string label;  ///< 计划可读名称。
  std::vector<StepState> steps;  ///< 计划在预测时域内的状态序列。
  double local_cost = 0.0;  ///< 局部代价，值越小表示越偏好。
};

/**
 * @brief 边缘节点上传到协调端的有界 SOUND sketch。
 */
struct WitnessSketch
{
  int edge_id = -1;  ///< sketch 所属边缘节点编号。
  int chosen_plan_id = -1;  ///< sketch 对应的默认计划编号。
  int horizon = 0;  ///< sketch 覆盖的预测步数。
  double compression_ratio = 0.0;  ///< sketch 相对原始 witness 的近似压缩比。
  double certified_eps_boundary = 0.0;  ///< 边界认证误差上界。
  double certified_eps_resource = 0.0;  ///< 资源认证误差上界。
  std::vector<Box3> boundary_boxes;  ///< 每步认证三维边界包围盒。
  std::vector<Interval> resource_lo_hi;  ///< 每步认证资源区间。
  std::vector<double> safety_lb;  ///< 每步保守安全裕度下界。
};

/**
 * @brief 冲突触发后边缘节点回传的精确 witness。
 */
struct ExactWitness
{
  int edge_id = -1;  ///< witness 所属边缘节点编号。
  int plan_id = -1;  ///< witness 对应计划编号。
  int horizon = 0;  ///< witness 覆盖的预测步数。
  std::vector<StepState> steps;  ///< 精确状态序列。
};

/**
 * @brief sketch 阶段发现的潜在跨边缘冲突证书。
 */
struct ConflictCertificate
{
  int edge_a = -1;  ///< 冲突边缘 A。
  int edge_b = -1;  ///< 冲突边缘 B。
  std::vector<int> risky_steps;  ///< 存在潜在风险的预测步。
  std::string reason;  ///< 产生证书的原因说明。
};

/**
 * @brief 协调端给单个边缘节点生成的 separator 约束建议。
 */
struct EdgeConstraint
{
  int edge_id = -1;  ///< 约束作用的边缘节点。
  int assigned_plan_id = -1;  ///< 建议采用的计划编号。
  std::string explanation;  ///< 可读解释。
  double boundary_shrink = 0.0;  ///< 相对默认计划的平均三维边界尺寸收缩量。
};

/**
 * @brief 全局 separator 合成结果。
 */
struct GlobalSeparatorPolicy
{
  bool feasible = false;  ///< 是否找到可行 separator。
  double objective = std::numeric_limits<double>::infinity();  ///< 优化目标值。
  double total_shrink = 0.0;  ///< 所有边缘的边界收缩总量。
  double total_local_cost = 0.0;  ///< 所有边缘采用计划的局部代价总和。
  int exact_messages = 0;  ///< exactification 阶段请求的边缘数量。
  std::vector<EdgeConstraint> assignments;  ///< 每个边缘的计划分配。
  std::vector<ConflictCertificate> certificates;  ///< 触发合成的冲突证书。
};

}  // namespace mapping_runtime::boundary_witness
