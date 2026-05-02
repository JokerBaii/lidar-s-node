#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "cloud_fusion_pkg/cloud_transformer.hpp"
#include "cloud_fusion_pkg/sync_policy.hpp"
#include "cloud_fusion_pkg/types.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace cloud_fusion_pkg
{

class CloudFusionNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造多源点云融合节点。
   *
   * 节点以激光点云为主时钟，缓存最近相机点云，在时间容差内执行 TF 对齐、XYZ
   * 融合、体素去重和统计降噪，最终发布统一坐标系下的融合点云。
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
   * @brief 将激光点云和相机点云融合为去重降噪后的 XYZ 点云。
   *
   * 算法步骤为：PointCloud2 转 XYZ -> 点集拼接 -> VoxelGrid 空间去重 ->
   * 可选 StatisticalOutlierRemoval 去除孤立噪声点。
   */
  bool mergeCloudsAsXYZ(
    const sensor_msgs::msg::PointCloud2 & lidar_cloud,
    const sensor_msgs::msg::PointCloud2 & camera_cloud,
    sensor_msgs::msg::PointCloud2 & fused_cloud);

  /**
   * @brief 在传感器局部原点上执行距离过滤并输出 XYZ 点云。
   */
  bool rangeFilterCloudAsXYZ(
    const sensor_msgs::msg::PointCloud2 & input_cloud,
    double min_range_m,
    double max_range_m,
    const std::string & range_origin_frame_id,
    const char * source_name,
    sensor_msgs::msg::PointCloud2 & output_cloud);

  /**
   * @brief 对单源激光点云执行与融合输出一致的后处理。
   *
   * 当相机点云未匹配或相机融合关闭时，仍然执行体素降采样和统计降噪，保证
   * 输出点云质量与融合路径一致；距离过滤已在传感器原始坐标系完成。
   */
  bool postprocessSingleCloudAsXYZ(
    const sensor_msgs::msg::PointCloud2 & input_cloud,
    sensor_msgs::msg::PointCloud2 & output_cloud);

  /**
   * @brief 发布建模端使用的 ModelCloud 包装消息。
   */
  void publishModelCloud(const sensor_msgs::msg::PointCloud2 & cloud);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr camera_cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fused_cloud_pub_;
  rclcpp::Publisher<robot_interfaces::msg::ModelCloud>::SharedPtr model_cloud_pub_;

  std::unique_ptr<CloudTransformer> transformer_;
  SyncPolicy sync_policy_;

  mutable std::mutex camera_mutex_;
  sensor_msgs::msg::PointCloud2 latest_camera_cloud_;
  bool has_camera_cloud_;

  std::string output_frame_id_;
  std::string cloud_type_;
  bool enable_camera_fusion_;
  bool publish_model_cloud_;
  double lidar_min_range_m_;
  double lidar_max_range_m_;
  double camera_min_range_m_;
  double camera_max_range_m_;
  std::string lidar_range_origin_frame_id_;
  std::string camera_range_origin_frame_id_;
  double fusion_voxel_leaf_size_m_;
  bool enable_statistical_outlier_removal_;
  int sor_mean_k_;
  double sor_stddev_mul_thresh_;
  double statistics_log_period_sec_;
  u64 lidar_received_count_;
  u64 camera_received_count_;
  u64 fused_published_count_;
  u64 unmatched_lidar_count_;
  u32 cloud_id_;
};

}  // namespace cloud_fusion_pkg
