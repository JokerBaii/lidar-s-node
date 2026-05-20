#pragma once

#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_interfaces/action/build_model.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "robot_interfaces/msg/system_state.hpp"
#include "robot_interfaces/srv/reset_system.hpp"
#include "robot_interfaces/srv/save_map.hpp"
#include "robot_interfaces/srv/start_mapping.hpp"
#include "robot_interfaces/srv/stop_mapping.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace system_manager_pkg
{

class SystemManagerNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造系统管理节点。
   *
   * 节点统一管理建图状态、地图保存、系统重置和建模 action，是多机建图流程的
   * 控制面入口。
   */
  explicit SystemManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  ~SystemManagerNode() override;

private:
  using StartMapping = robot_interfaces::srv::StartMapping;
  using StopMapping = robot_interfaces::srv::StopMapping;
  using SaveMap = robot_interfaces::srv::SaveMap;
  using ResetSystem = robot_interfaces::srv::ResetSystem;
  using BuildModel = robot_interfaces::action::BuildModel;
  using GoalHandleBuildModel = rclcpp_action::ServerGoalHandle<BuildModel>;

  /**
   * @brief 定时发布当前系统状态。
   */
  void publishState();

  /**
   * @brief 原子更新状态、消息和进度。
   */
  void setState(const std::string & state, const std::string & message, float progress);

  /**
   * @brief 处理开始建图请求。
   */
  void handleStartMapping(
    const std::shared_ptr<StartMapping::Request> request,
    std::shared_ptr<StartMapping::Response> response);

  /**
   * @brief 处理停止建图请求。
   */
  void handleStopMapping(
    const std::shared_ptr<StopMapping::Request> request,
    std::shared_ptr<StopMapping::Response> response);

  /**
   * @brief 处理保存地图请求。
   */
  void handleSaveMap(
    const std::shared_ptr<SaveMap::Request> request,
    std::shared_ptr<SaveMap::Response> response);

  /**
   * @brief 处理系统重置请求。
   */
  void handleResetSystem(
    const std::shared_ptr<ResetSystem::Request> request,
    std::shared_ptr<ResetSystem::Response> response);

  /**
   * @brief 校验建模 action goal 是否可以接收。
   */
  rclcpp_action::GoalResponse handleBuildModelGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const BuildModel::Goal> goal);

  /**
   * @brief 响应建模 action 取消请求。
   */
  rclcpp_action::CancelResponse handleBuildModelCancel(
    const std::shared_ptr<GoalHandleBuildModel> goal_handle);

  /**
   * @brief 在后台线程执行建模 action。
   */
  void handleBuildAccepted(const std::shared_ptr<GoalHandleBuildModel> goal_handle);

  /**
   * @brief 执行建模 action 的阶段进度和产物写入。
   */
  void executeBuildModel(const std::shared_ptr<GoalHandleBuildModel> goal_handle);

  /**
   * @brief 生成地图输出路径。
   */
  std::string defaultMapPath(const std::string & requested_path, const std::string & format) const;

  /**
   * @brief 生成模型点云输出路径。
   */
  std::string defaultModelPath(
    const std::string & requested_path,
    const std::string & model_name) const;

  /**
   * @brief 订阅融合后的建模点云并维护导出缓存。
   */
  void modelCloudCallback(robot_interfaces::msg::ModelCloud::ConstSharedPtr msg);

  /**
   * @brief 从当前缓存构造导出快照。
   */
  bool buildModelSnapshot(
    sensor_msgs::msg::PointCloud2 & cloud,
    std::string & cloud_type,
    std::string & error_message) const;

  /**
   * @brief 清空内存中的建模点云缓存。
   *
   * 调用方必须已经持有 model_cache_mutex_。
   */
  void clearModelCacheLocked();

  /**
   * @brief 追加模型帧后按容量约束裁剪缓存。
   *
   * 调用方必须已经持有 model_cache_mutex_。
   */
  void trimModelCacheLocked();

  /**
   * @brief 写入地图或模型产物的元数据文件。
   */
  bool writeMetadataFile(
    const std::string & path,
    const std::string & artifact_type,
    std::string & error_message) const;

  /**
   * @brief 追加一条状态历史记录。
   *
   * 调用方必须已经持有 state_mutex_。
   */
  void appendHistoryLocked(const std::string & state, const std::string & message);

  /**
   * @brief 清理地图名或模型名中的危险字符。
   */
  std::string sanitizeArtifactName(const std::string & value, const std::string & fallback) const;

  /**
   * @brief 标准化地图文件格式字符串。
   */
  std::string normalizeMapFormat(const std::string & format) const;

  /**
   * @brief 删除运行缓存目录。
   */
  bool clearCache(std::string & error_message) const;

  /**
   * @brief 返回当前墙钟时间的可读字符串。
   */
  std::string currentWallTimeString() const;


  /// 系统状态发布器。
  rclcpp::Publisher<robot_interfaces::msg::SystemState>::SharedPtr state_pub_;
  rclcpp::Subscription<robot_interfaces::msg::ModelCloud>::SharedPtr
    model_cloud_sub_;  ///< 建模点云缓存订阅器。
  rclcpp::TimerBase::SharedPtr state_timer_;  ///< 周期发布系统状态的定时器。
  rclcpp::Service<StartMapping>::SharedPtr start_mapping_srv_;  ///< 开始建图服务。
  rclcpp::Service<StopMapping>::SharedPtr stop_mapping_srv_;  ///< 停止建图服务。
  rclcpp::Service<SaveMap>::SharedPtr save_map_srv_;  ///< 保存地图服务。
  rclcpp::Service<ResetSystem>::SharedPtr reset_system_srv_;  ///< 系统重置服务。
  rclcpp_action::Server<BuildModel>::SharedPtr build_model_server_;  ///< 建模 action 服务端。

  mutable std::mutex state_mutex_;  ///< 保护状态字段和历史记录的互斥锁。
  mutable std::mutex model_cache_mutex_;  ///< 保护建模点云缓存的互斥锁。
  std::string state_;  ///< 当前系统状态名称。
  std::string message_;  ///< 当前状态的描述消息。
  std::string active_map_name_;  ///< 当前建图任务使用的地图名称。
  std::vector<std::string> state_history_;  ///< 有界保存的状态变化历史。
  float progress_;  ///< 当前任务进度，范围为 0 到 1。
  bool mapping_active_;  ///< 建图流程是否处于运行状态。
  bool building_model_;  ///< 建模 action 是否正在执行。
  std::atomic_bool shutdown_requested_;  ///< 节点析构时通知后台线程退出的标志。
  std::mutex build_thread_mutex_;  ///< 保护建模后台线程对象的互斥锁。
  std::thread build_thread_;  ///< 执行建模 action 的后台线程。

  std::string map_directory_;  ///< 默认地图输出目录。
  std::string cache_directory_;  ///< 运行缓存目录。
  std::string default_map_format_;  ///< 默认地图保存格式。
  std::string model_input_topic_;  ///< 建模点云输入话题。
  std::string model_output_directory_;  ///< 默认模型输出目录。
  std::string default_model_format_;  ///< 默认模型导出格式。
  std::deque<robot_interfaces::msg::ModelCloud::ConstSharedPtr> model_cloud_cache_;
  ///< 最近建模点云缓存。
  std::size_t model_cache_max_frames_;  ///< 建模点云缓存最大帧数。
  std::size_t model_cache_max_points_;  ///< 建模点云缓存最大点数。
  std::size_t model_cache_point_count_;  ///< 当前缓存累计点数。
  std::size_t model_min_export_points_;  ///< 导出模型所需的最小点数。
  bool model_cache_only_while_mapping_;  ///< 是否只在 mapping_active_ 时缓存建模点云。
  std::size_t state_history_limit_;  ///< 状态历史最大保留条数。
  double model_build_duration_sec_;  ///< 模拟建模流程持续时间，单位秒。
};

}  // namespace system_manager_pkg
