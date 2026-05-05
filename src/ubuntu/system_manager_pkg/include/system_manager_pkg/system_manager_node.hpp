#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_interfaces/action/build_model.hpp"
#include "robot_interfaces/msg/system_state.hpp"
#include "robot_interfaces/srv/reset_system.hpp"
#include "robot_interfaces/srv/save_map.hpp"
#include "robot_interfaces/srv/start_mapping.hpp"
#include "robot_interfaces/srv/stop_mapping.hpp"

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


  rclcpp::Publisher<robot_interfaces::msg::SystemState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::Service<StartMapping>::SharedPtr start_mapping_srv_;
  rclcpp::Service<StopMapping>::SharedPtr stop_mapping_srv_;
  rclcpp::Service<SaveMap>::SharedPtr save_map_srv_;
  rclcpp::Service<ResetSystem>::SharedPtr reset_system_srv_;
  rclcpp_action::Server<BuildModel>::SharedPtr build_model_server_;

  mutable std::mutex state_mutex_;
  std::string state_;
  std::string message_;
  std::string active_map_name_;
  std::vector<std::string> state_history_;
  float progress_;
  bool mapping_active_;
  bool building_model_;
  std::atomic_bool shutdown_requested_;
  std::mutex build_thread_mutex_;
  std::thread build_thread_;

  std::string map_directory_;
  std::string cache_directory_;
  std::string default_map_format_;
  std::size_t state_history_limit_;
  double model_build_duration_sec_;
};

}  // namespace system_manager_pkg
