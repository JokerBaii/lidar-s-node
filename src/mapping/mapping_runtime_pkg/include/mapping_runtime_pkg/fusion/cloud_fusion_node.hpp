#pragma once

#include <memory>
#include <mutex>
#include <deque>
#include <string>

#include "mapping_runtime_pkg/fusion/boundary_witness_runtime.hpp"
#include "mapping_runtime_pkg/fusion/cloud_transformer.hpp"
#include "mapping_runtime_pkg/fusion/fusion_core.hpp"
#include "mapping_runtime_pkg/fusion/sync_policy.hpp"
#include "mapping_runtime_pkg/common/types.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace mapping_runtime::fusion
{

class CloudFusionNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造多源点云融合节点。
   *
   * 节点以激光点云为主时钟，缓存最近相机点云，在时间容差内执行 TF 对齐、
   * LiDAR 主导的结构感知几何融合、元感知上色和统计降噪，最终发布统一坐标系下的
   * `/fusion/cloud/fused` 与 `/model/cloud`。
   */
  explicit CloudFusionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  /**
   * @brief 处理一帧激光点云并触发融合发布。
   *
   * 激光点云是融合流水线的主输入；每帧激光到来时尝试匹配最近缓存的相机点云。
   */
  void lidarCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  /**
   * @brief 缓存最近一帧相机点云。
   *
   * 相机点云只做快照缓存，真正的 TF 对齐和融合在激光回调中完成。
   */
  void cameraCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  /**
   * @brief 将激光点云和相机点云融合为去重降噪后的 XYZRGB 点云。
   *
   * 默认 `structure_aware` 模式会先在体素层估计 LiDAR 局部结构，再用
   * point-to-plane 残差判断相机几何是否可信；结构不足时回退到
   * `legacy_centroid` 质心门控。颜色仍由元感知层决定，Boundary Witness Mesh
   * 只负责在风险帧收紧或屏蔽相机证据。
   */
  bool mergeClouds(
    const pcl::PointCloud<pcl::PointXYZRGB> & lidar_cloud,
    const pcl::PointCloud<pcl::PointXYZRGB> * camera_cloud,
    double camera_time_offset_sec,
    const BoundaryWitnessAdaptiveControls & boundary_decision,
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr & fused_cloud);

  /**
   * @brief 在传感器局部原点上执行距离过滤并输出 XYZRGB 点云。
   */
  bool rangeFilter(
    const pcl::PointCloud<pcl::PointXYZRGB> & input_cloud,
    const std::string & cloud_frame_id,
    const builtin_interfaces::msg::Time & stamp,
    double min_range_m,
    double max_range_m,
    const std::string & origin_frame,
    const char * source_name,
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr & output_cloud);

  /**
   * @brief 对单源激光点云执行与融合输出一致的后处理。
   *
   * 当相机点云未匹配或相机融合关闭时，仍然执行体素降采样和统计降噪，保证
   * 输出点云质量与融合路径一致；距离过滤已在传感器原始坐标系完成。
   */
  bool postprocessSingle(
    const pcl::PointCloud<pcl::PointXYZRGB> & input_cloud,
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr & output_cloud);

  /**
   * @brief 发布建模端使用的 ModelCloud 包装消息。
   *
   * 输入点云合同保持不变：只发布 XYZ 或 XYZRGB，不透出内部 LiDAR 扩展字段。
   */
  void publishModelCloud(const sensor_msgs::msg::PointCloud2 & cloud);

  /**
   * @brief 用边界见证协议生成当前帧的自适应融合决策。
   *
   * 该决策只会收紧颜色阈值、几何容差或直接屏蔽相机证据，不会推翻 LiDAR 主几何。
   */
  BoundaryWitnessAdaptiveControls analyzeBoundaryWitnessMesh(
    const pcl::PointCloud<pcl::PointXYZRGB> & lidar_cloud,
    const pcl::PointCloud<pcl::PointXYZRGB> * camera_cloud,
    double camera_time_offset_sec);

  /// 激光点云订阅器。
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_cloud_sub_;
  /// 相机点云订阅器。
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr camera_cloud_sub_;
  /// 融合点云发布器。
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fused_cloud_pub_;
  /// 建模点云消息发布器。
  rclcpp::Publisher<robot_interfaces::msg::ModelCloud>::SharedPtr model_cloud_pub_;

  std::unique_ptr<CloudTransformer> transformer_;  ///< 点云 TF 变换工具。
  SyncPolicy sync_policy_;  ///< 激光与相机点云时间同步策略。

  mutable std::mutex camera_mutex_;  ///< 保护相机点云快照的互斥锁。
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> camera_cloud_buffer_;  ///< 有界相机点云缓存。

  std::string output_frame_id_;  ///< 融合输出目标坐标系，空值表示沿用激光点云坐标系。
  std::string cloud_type_;  ///< 发布 ModelCloud 时写入的点云类型标识。
  std::string geometry_fusion_mode_;  ///< 几何一致性模式：structure_aware 或 legacy_centroid。
  bool enable_camera_fusion_;  ///< 是否启用相机点云融合。
  bool enable_camera_geometry_fusion_;  ///< 是否允许相机点云补充几何体素。
  bool publish_model_cloud_;  ///< 是否发布建模端 ModelCloud 消息。
  std::size_t camera_buffer_size_;  ///< 相机帧缓存最大帧数。
  double camera_buffer_max_age_sec_;  ///< 相机帧缓存最大保留时间差，单位秒。
  double camera_min_range_m_;  ///< 相机点云保留的最小距离，单位米。
  double camera_max_range_m_;  ///< 相机点云保留的最大距离，单位米，0 表示不限制。
  std::string camera_origin_frame_;  ///< 相机距离过滤使用的原点坐标系。
  double voxel_size_m_;  ///< 体素边长，单位米。
  int min_lidar_pts_;  ///< 生成一个体素输出所需的最小 LiDAR 点数。
  int min_color_pts_;  ///< 元感知层信任一个颜色观测所需的最小相机点数。
  int min_camera_geometry_pts_;  ///< 相机几何体素参与输出所需的最小点数。
  int color_search_radius_;  ///< LiDAR 点查询颜色体素时的邻域半径，单位体素。
  double max_color_stddev_;  ///< 信任颜色体素的最大 RGB 标准差，0 表示不限制。
  double max_sensor_offset_m_;  ///< LiDAR/Camera 体素质心允许的最大距离，0 表示不限制。
  double color_time_tol_sec_;  ///< 相机颜色参与上色的时间置信度衰减尺度，单位秒。
  double min_color_conf_;  ///< 元感知颜色赋值所需的最小综合置信度。
  double camera_geometry_weight_;  ///< 共享体素中相机几何质心的最大融合权重。
  double camera_only_min_conf_;  ///< camera-only 体素输出前所需的最低几何置信度。
  int structure_min_points_;  ///< 体素结构拟合所需的最小点数。
  double structure_planarity_ratio_threshold_;  ///< 局部结构视为平面的最小特征值比。
  double structure_plane_residual_tolerance_m_;  ///< 共享体素允许的点到平面残差阈值。
  bool sor_enabled_;  ///< 是否启用统计离群点滤波。
  int sor_mean_k_;  ///< SOR 邻域平均点数参数。
  double sor_stddev_;  ///< SOR 标准差倍数阈值。
  double log_period_sec_;  ///< 统计日志输出周期，单位秒。
  bool enable_boundary_witness_mesh_;  ///< 是否启用边界见证协议运行时监测。
  std::string boundary_witness_axis_;  ///< 生成边界 sketch 使用的投影轴。
  int boundary_witness_frame_stride_;  ///< 每隔多少帧执行一次边界见证扫描。
  double boundary_witness_eps_boundary_m_;  ///< sketch 边界认证误差，单位米。
  double boundary_witness_eps_resource_;  ///< sketch 资源认证误差。
  double boundary_witness_shared_capacity_;  ///< 两个边缘 witness 共享资源容量。
  double boundary_witness_min_gap_m_;  ///< separator 要求的最小边界间隙，单位米。
  double boundary_witness_weak_safety_threshold_;  ///< sketch 冲突扫描使用的弱安全阈值。
  double boundary_witness_resource_points_;  ///< 资源归一化参考点数。
  double boundary_witness_min_support_points_;  ///< 安全裕度达到 1 所需的最小点数。
  double boundary_witness_shrink_ratio_;  ///< 合成备选 separator 时使用的边界收缩比例。
  double boundary_witness_log_period_sec_;  ///< 边界见证日志节流周期，单位秒。
  bool boundary_witness_adaptive_control_;  ///< 是否让边界见证结果反向调节融合策略。
  int boundary_witness_adaptive_cooldown_frames_;  ///< 风险命中后继续收紧融合的帧数。
  double boundary_witness_conflict_min_conf_multiplier_;  ///< 风险帧颜色置信阈值倍率。
  double boundary_witness_conflict_sensor_gap_multiplier_;  ///< 风险帧几何容差倍率。
  double boundary_witness_hard_skip_shrink_m_;  ///< 平均收缩超过该值时跳过相机证据。
  double boundary_witness_hard_skip_resource_;  ///< 资源压力超过该值时跳过相机证据。
  int boundary_witness_cooldown_remaining_;  ///< 当前剩余自适应冷却帧数。
  BoundaryWitnessAdaptiveControls boundary_witness_last_decision_;  ///< 冷却期复用的上一风险决策。
  u64 lidar_received_count_;  ///< 已接收激光点云帧数。
  u64 camera_received_count_;  ///< 已接收相机点云帧数。
  u64 fused_published_count_;  ///< 已发布融合点云帧数。
  u64 unmatched_lidar_count_;  ///< 未匹配到相机点云的激光帧数。
  u64 unmatched_no_camera_count_;  ///< 未收到任何可用相机帧的激光帧数。
  u64 unmatched_out_of_sync_count_;  ///< 相机缓存存在但时间不同步的激光帧数。
  u64 camera_tf_failure_count_;  ///< 相机点云 TF 或距离过滤失败次数。
  u64 fusion_failure_count_;  ///< 相机参与融合但融合失败并退化为 LiDAR-only 的次数。
  u64 camera_geometry_without_color_count_;  ///< 相机几何参与但缺少真实 RGB 的次数。
  u64 boundary_witness_scan_count_;  ///< 已执行边界见证扫描次数。
  u64 boundary_witness_conflict_count_;  ///< 已检测到的边界见证冲突次数。
  u64 boundary_witness_adaptive_frame_count_;  ///< 已应用边界见证自适应控制的帧数。
  u64 boundary_witness_suppressed_camera_count_;  ///< 已跳过相机证据的风险帧数。
  u32 cloud_id_;  ///< ModelCloud 自增编号。
};

}  // namespace mapping_runtime::fusion
