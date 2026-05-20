#ifndef CLOUD_PROCESSING_PKG__FAST_LIVO_BRIDGE_NODE_HPP_
#define CLOUD_PROCESSING_PKG__FAST_LIVO_BRIDGE_NODE_HPP_

#include <memory>
#include <string>

#include "cloud_processing_pkg/types.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace cloud_processing_pkg
{

class FastLivoBridgeNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造 FAST-LIVO2 点云桥接节点。
   *
   * 节点订阅 FAST-LIVO2 输出点云，按需执行 TF 对齐和点云预处理，再发布到工程内部
   * 统一点云话题。默认主链路只发布 `/fusion/cloud`；只有在显式打开
   * `publish_model_cloud` 时，才会直接额外发布 ModelCloud。
   */
  explicit FastLivoBridgeNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  /**
   * @brief 处理单帧 FAST-LIVO2 注册点云。
   *
   * 处理链路为：字段保留式几何有效性过滤 -> 距离/FOV 过滤 ->
   * 保字段 VoxelGrid / SOR -> TF 对齐 -> 发布 `/fusion/cloud`
   * 以及可选的 ModelCloud。
   */
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  /**
   * @brief 将输入点云变换到目标输出坐标系。
   *
   * output_frame_id 为空时保留原坐标系；设置后通过 TF2 查询对应时刻的变换。
   *
   * @return 返回可发布点云指针；变换失败时返回 nullptr。
   */
  const sensor_msgs::msg::PointCloud2 *
  outputCloud(
    const sensor_msgs::msg::PointCloud2 & input,
    sensor_msgs::msg::PointCloud2 & transformed_cloud);

  /**
   * @brief 对 FAST-LIVO2 点云执行可配置预处理。
   *
   * 当 enable_filtering=false 时仅透传；启用后先按原始 PointCloud2 字段执行几何
   * 有效性、距离和水平视场过滤，再以保字段方式应用 VoxelGrid 和
   * StatisticalOutlierRemoval，避免把 intensity/curvature 等辅助字段在桥接阶段丢掉。
   *
   * @return 处理成功返回 true；无法解析点云字段时返回 false。
   */
  bool preprocessCloud(
    const sensor_msgs::msg::PointCloud2 & input,
    sensor_msgs::msg::PointCloud2 & output);

  /**
   * @brief 解析距离过滤原点在输入点云坐标系中的位置。
   */
  bool resolveRangeOrigin(
    const sensor_msgs::msg::PointCloud2 & input,
    double & origin_x, double & origin_y,
    double & origin_z);

  /// FAST-LIVO2 点云订阅器。
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;  ///< 工程内部点云发布器。
  rclcpp::Publisher<robot_interfaces::msg::ModelCloud>::SharedPtr
    model_cloud_pub_;  ///< 建模点云消息发布器。
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;  ///< TF 查询缓存。
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;  ///< TF 监听器。

  std::string output_frame_id_;  ///< 输出点云目标坐标系，空值表示保留输入坐标系。
  std::string range_origin_frame_id_;  ///< 距离过滤使用的传感器原点坐标系。
  std::string cloud_type_;  ///< 发布 ModelCloud 时写入的点云类型标识。
  bool publish_model_cloud_;  ///< 是否旁路发布 ModelCloud；默认主链路由融合节点统一发布。
  bool enable_filtering_;  ///< 是否启用点云预处理过滤。
  double min_range_m_;  ///< 距离过滤最小半径，单位米。
  double max_range_m_;  ///< 距离过滤最大半径，单位米，0 表示不限制最大距离。
  bool horizontal_fov_filter_enabled_;  ///< 是否启用水平视场角过滤。
  double horizontal_fov_center_deg_;  ///< 水平视场中心角，单位度。
  double horizontal_fov_deg_;  ///< 水平视场角宽度，单位度。
  double tf_lookup_timeout_sec_;  ///< TF 查询等待时间，单位秒。
  double voxel_leaf_size_m_;  ///< 体素降采样叶子尺寸，单位米。
  bool outlier_filter_enabled_;  ///< 是否启用统计离群点滤波。
  int outlier_mean_k_;  ///< SOR 邻域平均点数参数。
  double outlier_stddev_mul_thresh_;  ///< SOR 标准差倍数阈值。
  double stats_log_period_sec_;  ///< 统计日志输出周期，单位秒。
  u64 received_cloud_count_;  ///< 已接收输入点云帧数。
  u64 published_cloud_count_;  ///< 已发布输出点云帧数。
  u64 dropped_cloud_count_;  ///< 因转换或 TF 失败丢弃的点云帧数。
  u32 cloud_id_;  ///< ModelCloud 自增编号。
};

}  // namespace cloud_processing_pkg

#endif  // CLOUD_PROCESSING_PKG__FAST_LIVO_BRIDGE_NODE_HPP_
