#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "types.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace depth_camera_pkg
{

class DepthToCloudNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造深度图转点云节点。
   *
   * 节点订阅深度图和 CameraInfo，使用针孔相机模型把有效深度样本反投影为
   * 非组织化 XYZ 点云；启用彩色映射时会从已对齐的彩色图采样 RGB 并发布 XYZRGB 点云。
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
   * @brief 缓存最近一次彩色图。
   */
  void colorImageCallback(const sensor_msgs::msg::Image::SharedPtr msg);

  /**
   * @brief 缓存最近一次彩色相机内参。
   */
  void colorInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);

  /**
   * @brief 将单帧深度图转换为过滤后的 XYZ 或 XYZRGB 点云。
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

  /**
   * @brief 根据深度像素位置映射到彩色图像素位置。
   *
   * 彩色图已对齐到深度视角时按归一化像素缩放；未对齐时使用 depth->color TF 和
   * 彩色相机内参投影。两种模式都会在最终采样前叠加残余像素补偿。
   */
  bool mapDepthPixelToColorPixel(
    const sensor_msgs::msg::Image & depth_image,
    const sensor_msgs::msg::Image & color_image,
    const sensor_msgs::msg::CameraInfo & color_info,
    const geometry_msgs::msg::TransformStamped * depth_to_color_transform,
    int depth_u,
    int depth_v,
    double depth_x,
    double depth_y,
    double depth_z,
    int & color_u,
    int & color_v) const;

  /**
   * @brief 从彩色图中读取一个 RGB 像素。
   */
  bool getColorValue(
    const sensor_msgs::msg::Image & image,
    int u,
    int v,
    u8 & r,
    u8 & g,
    u8 & b) const;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;  ///< 深度图订阅器。
  /// 相机内参订阅器。
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_sub_;  ///< 彩色图订阅器。
  /// 彩色相机内参订阅器。
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_sub_;
  /// 点云发布器。
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;  ///< 深度坐标系到彩色坐标系的 TF 查询缓存。
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;  ///< TF 监听器。

  sensor_msgs::msg::CameraInfo latest_camera_info_;  ///< 最近一次收到的相机内参。
  sensor_msgs::msg::Image latest_color_image_;  ///< 最近一次收到的彩色图。
  sensor_msgs::msg::CameraInfo latest_color_info_;  ///< 最近一次收到的彩色相机内参。
  bool has_camera_info_;  ///< 是否已经收到有效相机内参。
  bool has_color_image_;  ///< 是否已经收到有效彩色图。
  bool has_color_info_;  ///< 是否已经收到有效彩色相机内参。
  std::mutex camera_info_mutex_;  ///< 保护相机内参缓存的互斥锁。
  std::mutex color_mutex_;  ///< 保护彩色图和内参缓存的互斥锁。

  std::string camera_name_;  ///< 相机设备或逻辑名称。
  std::string depth_topic_;  ///< 输入深度图话题名。
  std::string depth_info_topic_;  ///< 输入 CameraInfo 话题名。
  std::string color_topic_;  ///< 输入彩色图话题名。
  std::string color_info_topic_;  ///< 输入彩色 CameraInfo 话题名。
  std::string depth_frame_id_;  ///< 深度光学坐标系名称。
  std::string color_frame_id_;  ///< 彩色光学坐标系名称。
  std::string output_cloud_topic_;  ///< 输出点云话题名。
  std::string output_frame_id_;  ///< 输出点云期望坐标系，空值表示沿用输入坐标系。

  double min_depth_m_;  ///< 保留点的最小深度，单位米。
  double max_depth_m_;  ///< 保留点的最大深度，单位米。
  double depth_scale_;  ///< 16UC1 原始深度转米的比例系数。
  int pixel_step_;  ///< 深度图采样步长。
  std::size_t max_cloud_points_;  ///< 单帧点云允许的最大点数，0 表示不限制。
  double max_camera_info_age_sec_;  ///< CameraInfo 与深度图允许的最大时间差，单位秒。
  double max_color_image_age_sec_;  ///< 彩色图与深度图允许的最大时间差，单位秒。
  double tf_lookup_timeout_sec_;  ///< 未对齐彩色图投影时查询 TF 的等待时间，单位秒。
  double stats_log_period_sec_;  ///< 统计日志输出周期，单位秒。
  double color_pixel_shift_u_px_;  ///< 彩色采样时的残余水平像素补偿。
  double color_pixel_shift_v_px_;  ///< 彩色采样时的残余垂直像素补偿。
  bool publish_cloud_;  ///< 是否发布转换后的点云。
  bool use_color_;  ///< 是否尝试把彩色图映射到点云 RGB 字段。
  bool color_registered_to_depth_;  ///< 彩色图是否已经由驱动对齐到深度图视角。
};

}  // namespace depth_camera_pkg
