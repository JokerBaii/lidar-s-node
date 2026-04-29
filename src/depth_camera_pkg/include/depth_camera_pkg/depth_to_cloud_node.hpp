#pragma once
#include <mutex>
#include <rclcpp/node_options.hpp>
#include <sensor_msgs/msg/detail/camera_info__struct.hpp>
#include <sensor_msgs/msg/detail/image__struct.hpp>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace depth_camera_pkg {

    /**
     * @brief 将深度图像转换为点云的节点
     */
    class DepthToCloudNode : public rclcpp::Node {
    public:
        /**
         * @brief 构造dcn节点
         * @param options ROS2节点配置选项
         */
        explicit DepthToCloudNode(
            const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    private:
        /**
         * @brief 相机内参消息回调函数。
         * @param msg 相机内参消息。
         */
        void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);

        /**
         * @brief 深度图像消息回调函数，用于生成并发布点云。
         * @param msg 深度图像消息。
         */
        void depthImageCallback(const sensor_msgs::msg::Image::SharedPtr msg);

        /**
         * @brief 从深度图像中读取指定像素的有效深度值。
         * @param image 输入深度图像。
         * @param u 像素列坐标。
         * @param v 像素行坐标。
         * @param depth_m 输出深度值，单位为米。
         * @return true 深度值有效。
         * @return false 深度值无效。
         */
        bool getDepthValue(const sensor_msgs::msg::Image&Image,
            int u,
            int v,float&depth_m)const;
        
    private:
        /// 深度图像订阅器。
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;

        /// 相机内参订阅器。
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;

        /// 点云发布器。
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

        /// 最近一次接收到的相机内参。
        sensor_msgs::msg::CameraInfo latest_camera_info_;

        /// 是否已经接收到有效的相机内参。
        bool has_camera_info_;

        /// 相机内参访问互斥锁。
        std::mutex camera_info_mutex_;

        /// 相机名称。
        std::string camera_name_;

        /// 深度图像输入话题名。
        std::string depth_topic_;

        /// 深度相机内参输入话题名。
        std::string depth_info_topic_;

        /// 输出点云话题名。
        std::string output_cloud_topic_;

        /// 输出点云使用的坐标系 ID。
        std::string output_frame_id_;

        /// 最小有效深度，单位为米。
        double min_depth_m_;

        /// 最大有效深度，单位为米。
        double max_depth_m_;

        /// 原始深度值转换为米的缩放系数。
        double depth_scale_;

        /// 是否发布生成的点云。
        bool publish_cloud_;
};

} // namespace depth
