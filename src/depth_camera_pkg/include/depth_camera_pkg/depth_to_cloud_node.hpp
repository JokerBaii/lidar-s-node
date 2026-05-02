#pragma once

#include <mutex>
#include <string>

#include "depth_camera_pkg/types.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace depth_camera_pkg
{

class DepthToCloudNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造深度图转点云节点。
   *
   * 节点订阅深度图和 CameraInfo，使用针孔相机模型把有效深度样本反投影为
   * 非组织化 XYZ 点云，并发布给后续融合节点。
   */
  explicit DepthToCloudNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  /**
   * @brief 缓存最近一次相机内参。
   *
   * CameraInfo 和深度图可能在不同执行线程到达，因此用互斥锁保护缓存。
   */
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);

  /**
   * @brief 将单帧深度图转换为过滤后的 XYZ 点云。
   *
   * 转换流程包含深度范围过滤、自适应像素抽样和最大点数保护，避免高分辨率
   * 深度相机导致下游带宽和 CPU 峰值失控。
   */
  void depthImageCallback(const sensor_msgs::msg::Image::SharedPtr msg);

  /**
   * @brief 读取一个深度像素并转换为米。
   *
   * 支持 16UC1 设备单位深度和 32FC1 米制深度。读取时尊重 Image::is_bigendian，
   * 并避免非对齐指针访问。
   *
   * @param image 输入深度图。
   * @param u 像素列坐标。
   * @param v 像素行坐标。
   * @param depth_m 输出深度，单位为米。
   * @return 样本有限且非零时返回 true。
   */
  bool getDepthValue(
    const sensor_msgs::msg::Image & image,
    int u,
    int v,
    float & depth_m) const;

  /**
   * @brief 根据图像大小和最大点数计算实际像素步长。
   *
   * 参数 pixel_step 是最小步长；设置 max_points_per_cloud 后，节点会在深度范围过滤
   * 之前提高步长，从源头限制单帧点数上限。
   */
  int effectivePixelStep(u32 width, u32 height) const;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

  sensor_msgs::msg::CameraInfo latest_camera_info_;
  bool has_camera_info_;
  std::mutex camera_info_mutex_;

  std::string camera_name_;
  std::string depth_topic_;
  std::string depth_info_topic_;
  std::string output_cloud_topic_;
  std::string output_frame_id_;

  double min_depth_m_;
  double max_depth_m_;
  double depth_scale_;
  int pixel_step_;
  std::size_t max_points_per_cloud_;
  double max_camera_info_age_sec_;
  double statistics_log_period_sec_;
  bool publish_cloud_;
};

}  // namespace depth_camera_pkg
