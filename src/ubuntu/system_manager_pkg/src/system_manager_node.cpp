#include "system_manager_pkg/system_manager_node.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstddef>
#include <ctime>
#include <exception>
#include <filesystem>
#include <functional>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "system_manager_pkg/types.hpp"

namespace system_manager_pkg
{

using namespace std::chrono_literals;

namespace
{

std::string nonEmptyOrDefault(const std::string & value, const std::string & fallback)
{
  return value.empty() ? fallback : value;
}

std::string lowerCopy(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return value;
}

bool supportedMapFormat(const std::string & format)
{
  return format == "pcd" || format == "ply" || format == "txt" ||
         format == "yaml" || format == "map";
}

std::filesystem::path normalizedAbsolutePath(const std::filesystem::path & path)
{
  const auto absolute_path = path.is_absolute() ?
    path :
    std::filesystem::current_path() / path;
  return std::filesystem::weakly_canonical(absolute_path);
}

std::filesystem::path absoluteLexicallyNormalPath(const std::filesystem::path & path)
{
  const auto absolute_path = path.is_absolute() ?
    path :
    std::filesystem::current_path() / path;
  return absolute_path.lexically_normal();
}

bool pathIsStrictChildOf(
  const std::filesystem::path & child,
  const std::filesystem::path & parent)
{
  const auto child_text = child.lexically_normal().generic_string();
  auto parent_text = parent.lexically_normal().generic_string();
  if (parent_text.empty()) {
    return false;
  }
  if (parent_text.back() != '/') {
    parent_text.push_back('/');
  }
  return child_text.rfind(parent_text, 0) == 0;
}

bool validateNoSymlinkComponentUnderRoot(
  const std::filesystem::path & root,
  const std::filesystem::path & child,
  std::string & error_message)
{
  auto relative_path = child.lexically_relative(root);
  if (relative_path.empty()) {
    error_message = "Refusing to clear cache path outside working directory: " + child.string();
    return false;
  }

  std::filesystem::path current = root;
  for (const auto & component : relative_path) {
    if (component.empty() || component == ".") {
      continue;
    }

    current /= component;

    std::error_code status_error;
    const auto status = std::filesystem::symlink_status(current, status_error);
    if (status.type() == std::filesystem::file_type::not_found) {
      break;
    }
    if (status_error) {
      error_message = "Failed to inspect cache path component: " + current.string();
      return false;
    }
    if (std::filesystem::is_symlink(status)) {
      error_message = "Refusing to clear symlinked cache path: " + current.string();
      return false;
    }
  }

  return true;
}

bool validateRemovableCachePath(
  const std::string & configured_path,
  std::filesystem::path & cache_path,
  std::string & error_message)
{
  if (configured_path.empty()) {
    return true;
  }

  cache_path = absoluteLexicallyNormalPath(configured_path);
  const auto allowed_root = normalizedAbsolutePath(std::filesystem::current_path());
  if (allowed_root.root_path() == allowed_root) {
    error_message = "Refusing to clear cache when working directory is filesystem root.";
    return false;
  }

  if (!pathIsStrictChildOf(cache_path, allowed_root)) {
    error_message =
      "Refusing to clear cache outside working directory: " + cache_path.string();
    return false;
  }

  if (cache_path == allowed_root || cache_path.root_path() == cache_path) {
    error_message = "Refusing to clear unsafe cache path: " + cache_path.string();
    return false;
  }

  if (!validateNoSymlinkComponentUnderRoot(allowed_root, cache_path, error_message)) {
    return false;
  }

  const auto resolved_cache_path = normalizedAbsolutePath(cache_path);
  if (!pathIsStrictChildOf(resolved_cache_path, allowed_root)) {
    error_message =
      "Refusing to clear cache resolving outside working directory: " +
      resolved_cache_path.string();
    return false;
  }

  if (resolved_cache_path == allowed_root ||
    resolved_cache_path.root_path() == resolved_cache_path)
  {
    error_message = "Refusing to clear unsafe cache path: " + resolved_cache_path.string();
    return false;
  }

  return true;
}

}  // namespace

SystemManagerNode::SystemManagerNode(const rclcpp::NodeOptions & options)
: Node("system_manager_node", options),
  state_("idle"),
  message_("System is ready."),
  active_map_name_("default_map"),
  progress_(0.0F),
  mapping_active_(false),
  building_model_(false),
  shutdown_requested_(false)
{
  const auto state_topic =
    declare_parameter<std::string>("state_topic", "/system/state");
  const auto start_service =
    declare_parameter<std::string>("start_mapping_service", "/mapping/start");
  const auto stop_service =
    declare_parameter<std::string>("stop_mapping_service", "/mapping/stop");
  const auto save_service =
    declare_parameter<std::string>("save_map_service", "/mapping/save");
  const auto reset_service =
    declare_parameter<std::string>("reset_system_service", "/system/reset");
  const auto build_action =
    declare_parameter<std::string>("build_model_action", "/model/build");
  const auto state_pub_sec =
    declare_parameter<double>("state_publish_period_sec", 1.0);

  map_directory_ = declare_parameter<std::string>("map_directory", "data/maps");
  cache_directory_ = declare_parameter<std::string>("cache_directory", "data/cache");
  default_map_format_ = declare_parameter<std::string>("default_map_format", "pcd");
  model_build_duration_sec_ = declare_parameter<double>("model_build_duration_sec", 5.0);
  state_history_limit_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("state_history_limit", 50)));
  default_map_format_ = normalizeMapFormat(default_map_format_);
  model_build_duration_sec_ = std::max(0.0, model_build_duration_sec_);

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    appendHistoryLocked(state_, message_);
  }

  state_pub_ = create_publisher<robot_interfaces::msg::SystemState>(state_topic, 10);
  state_timer_ = create_wall_timer(
    std::chrono::duration<double>(state_pub_sec),
    std::bind(&SystemManagerNode::publishState, this));

  start_mapping_srv_ = create_service<StartMapping>(
    start_service,
    std::bind(
      &SystemManagerNode::handleStartMapping,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  stop_mapping_srv_ = create_service<StopMapping>(
    stop_service,
    std::bind(
      &SystemManagerNode::handleStopMapping,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  save_map_srv_ = create_service<SaveMap>(
    save_service,
    std::bind(
      &SystemManagerNode::handleSaveMap,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  reset_system_srv_ = create_service<ResetSystem>(
    reset_service,
    std::bind(
      &SystemManagerNode::handleResetSystem,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  build_model_server_ = rclcpp_action::create_server<BuildModel>(
    this,
    build_action,
    std::bind(
      &SystemManagerNode::handleBuildModelGoal,
      this,
      std::placeholders::_1,
      std::placeholders::_2),
    std::bind(
      &SystemManagerNode::handleBuildModelCancel,
      this,
      std::placeholders::_1),
    std::bind(
      &SystemManagerNode::handleBuildAccepted,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "System manager started.");
}

SystemManagerNode::~SystemManagerNode()
{
  shutdown_requested_.store(true);

  std::thread thread_to_join;
  {
    std::lock_guard<std::mutex> lock(build_thread_mutex_);
    if (build_thread_.joinable()) {
      thread_to_join = std::move(build_thread_);
    }
  }

  if (thread_to_join.joinable()) {
    thread_to_join.join();
  }
}

void SystemManagerNode::publishState()
{
  robot_interfaces::msg::SystemState msg;
  msg.header.stamp = get_clock()->now();

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    msg.state = state_;
    msg.message = message_;
    msg.progress = progress_;
  }

  state_pub_->publish(std::move(msg));
}

void SystemManagerNode::setState(
  const std::string & state,
  const std::string & message,
  float progress)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  state_ = state;
  message_ = message;
  progress_ = std::clamp(progress, 0.0F, 1.0F);
  appendHistoryLocked(state_, message_);
}

void SystemManagerNode::handleStartMapping(
  const std::shared_ptr<StartMapping::Request> request,
  std::shared_ptr<StartMapping::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (mapping_active_) {
      response->success = false;
      response->message = "Mapping is already running.";
      return;
    }
    if (building_model_) {
      response->success = false;
      response->message = "Cannot start mapping while model building is running.";
      return;
    }

    active_map_name_ = sanitizeArtifactName(request->map_name, "default_map");
    state_ = "mapping";
    message_ = "Mapping started: " + active_map_name_;
    progress_ = 0.0F;
    mapping_active_ = true;
    appendHistoryLocked(state_, message_);
  }

  response->success = true;
  response->message = "Mapping started.";
  publishState();
}

void SystemManagerNode::handleStopMapping(
  const std::shared_ptr<StopMapping::Request> request,
  std::shared_ptr<StopMapping::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!mapping_active_) {
      response->success = false;
      response->message = "Mapping is not running.";
      return;
    }
  }

  if (request->save_before_stop) {
    std::string error_message;
    const auto path = defaultMapPath("", default_map_format_);
    // 当前节点只负责管理层占位产物，真实点云地图由建图链路生成。
    if (!writeMetadataFile(path, "map", error_message)) {
      setState("error", error_message, 1.0F);
      response->success = false;
      response->message = error_message;
      publishState();
      return;
    }
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_ = "stopped";
    message_ = "Mapping stopped.";
    progress_ = 1.0F;
    mapping_active_ = false;
    appendHistoryLocked(state_, message_);
  }
  response->success = true;
  response->message = "Mapping stopped.";
  publishState();
}

void SystemManagerNode::handleSaveMap(
  const std::shared_ptr<SaveMap::Request> request,
  std::shared_ptr<SaveMap::Response> response)
{
  const auto format = normalizeMapFormat(
    nonEmptyOrDefault(
      request->file_format,
      default_map_format_));
  const auto path = defaultMapPath(request->file_path, format);
  bool was_mapping_active = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    was_mapping_active = mapping_active_;
  }

  setState("saving", "Saving map to " + path, 0.5F);

  std::string error_message;
  if (!writeMetadataFile(path, "map", error_message)) {
    setState("error", error_message, 1.0F);
    response->success = false;
    response->message = error_message;
    publishState();
    return;
  }

  setState(was_mapping_active ? "mapping" : "idle", "Map saved to " + path, 1.0F);
  response->success = true;
  response->message = "Map saved to " + path;
  publishState();
}

void SystemManagerNode::handleResetSystem(
  const std::shared_ptr<ResetSystem::Request> request,
  std::shared_ptr<ResetSystem::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (building_model_) {
      response->success = false;
      response->message = "Cannot reset while model building is running.";
      return;
    }
  }

  if (request->clear_cache) {
    std::string error_message;
    if (!clearCache(error_message)) {
      setState("error", error_message, 1.0F);
      response->success = false;
      response->message = error_message;
      publishState();
      return;
    }
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    active_map_name_ = "default_map";
    state_ = "idle";
    message_ = request->clear_cache ? "System reset and cache cleared." : "System reset.";
    progress_ = 0.0F;
    mapping_active_ = false;
    building_model_ = false;
    appendHistoryLocked(state_, message_);
  }

  response->success = true;
  response->message = "System reset.";
  publishState();
}

rclcpp_action::GoalResponse SystemManagerNode::handleBuildModelGoal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const BuildModel::Goal> goal)
{
  (void)uuid;

  std::lock_guard<std::mutex> lock(state_mutex_);
  if (building_model_) {
    RCLCPP_WARN(get_logger(), "Rejecting build model goal: another build is running.");
    return rclcpp_action::GoalResponse::REJECT;
  }
  building_model_ = true;

  RCLCPP_INFO(
    get_logger(),
    "Accepted build model goal: model='%s', output='%s'",
    goal->model_name.c_str(),
    goal->output_path.c_str());
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SystemManagerNode::handleBuildModelCancel(
  const std::shared_ptr<GoalHandleBuildModel> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SystemManagerNode::handleBuildAccepted(
  const std::shared_ptr<GoalHandleBuildModel> goal_handle)
{
  std::lock_guard<std::mutex> lock(build_thread_mutex_);
  if (build_thread_.joinable()) {
    build_thread_.join();
  }

  // action 执行放到独立线程，避免长时间构建过程阻塞 ROS executor。
  build_thread_ = std::thread(&SystemManagerNode::executeBuildModel, this, goal_handle);
}

void SystemManagerNode::executeBuildModel(
  const std::shared_ptr<GoalHandleBuildModel> goal_handle)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    building_model_ = true;
    state_ = "building_model";
    message_ = "Building model.";
    progress_ = 0.0F;
  }

  const auto goal = goal_handle->get_goal();
  const std::vector<std::string> stages {
    "collecting_clouds",
    "filtering",
    "meshing",
    "optimizing",
    "exporting"
  };

  const auto total_steps = std::max(1, static_cast<int>(model_build_duration_sec_ * 10.0));
  rclcpp::Rate rate(10.0);

  // 这里用阶段化进度模拟建模流程，给上层 UI/调度器提供稳定的 action 行为。
  for (int step = 0; step <= total_steps; ++step) {
    if (shutdown_requested_.load()) {
      auto result = std::make_shared<BuildModel::Result>();
      result->success = false;
      result->message = "Build model interrupted by shutdown.";
      goal_handle->abort(result);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        building_model_ = false;
      }
      return;
    }

    if (goal_handle->is_canceling()) {
      auto result = std::make_shared<BuildModel::Result>();
      result->success = false;
      result->message = "Build model goal canceled.";
      goal_handle->canceled(result);
      setState("idle", result->message, 0.0F);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        building_model_ = false;
      }
      return;
    }

    const auto progress = static_cast<float>(step) / static_cast<float>(total_steps);
    const auto stage_index = std::min<std::size_t>(
      stages.size() - 1U,
      static_cast<std::size_t>(progress * static_cast<float>(stages.size())));

    auto feedback = std::make_shared<BuildModel::Feedback>();
    feedback->progress = progress;
    feedback->current_stage = stages[stage_index];
    goal_handle->publish_feedback(feedback);
    setState("building_model", "Building model: " + feedback->current_stage, progress);

    rate.sleep();
  }

  std::string error_message;
  if (!goal->output_path.empty()) {
    const auto model_name = sanitizeArtifactName(goal->model_name, "model");
    const auto path =
      (std::filesystem::path(goal->output_path) / (model_name + ".model.txt")).string();
    if (!writeMetadataFile(path, "model", error_message)) {
      auto result = std::make_shared<BuildModel::Result>();
      result->success = false;
      result->message = error_message;
      goal_handle->abort(result);
      setState("error", error_message, 1.0F);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        building_model_ = false;
      }
      return;
    }
  }

  auto result = std::make_shared<BuildModel::Result>();
  result->success = true;
  result->message = "Model build finished.";
  goal_handle->succeed(result);

  setState("idle", result->message, 1.0F);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    building_model_ = false;
  }
}

std::string SystemManagerNode::defaultMapPath(
  const std::string & requested_path,
  const std::string & format) const
{
  if (!requested_path.empty()) {
    // 显式路径优先，便于外部调用者把地图保存到指定挂载目录。
    return requested_path;
  }

  std::string map_name;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    map_name = active_map_name_;
  }

  const auto extension = normalizeMapFormat(format.empty() ? default_map_format_ : format);
  return (std::filesystem::path(map_directory_) /
         (sanitizeArtifactName(map_name, "default_map") + "." + extension)).string();
}

bool SystemManagerNode::writeMetadataFile(
  const std::string & path,
  const std::string & artifact_type,
  std::string & error_message) const
{
  try {
    const std::filesystem::path output_path(path);
    if (output_path.has_parent_path()) {
      std::filesystem::create_directories(output_path.parent_path());
    }

    std::ofstream file(output_path);
    if (!file) {
      error_message = "Cannot open output file: " + path;
      return false;
    }

    std::string state_snapshot;
    std::string map_snapshot;
    std::vector<std::string> history_snapshot;
    {
      // 文件 I/O 不持锁，只复制状态快照，避免服务请求阻塞状态发布。
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_snapshot = state_;
      map_snapshot = active_map_name_;
      history_snapshot = state_history_;
    }

    file << "artifact_type: " << artifact_type << '\n';
    file << "map_name: " << map_snapshot << '\n';
    file << "state: " << state_snapshot << '\n';
    file << "created_at: " << currentWallTimeString() << '\n';
    file << "created_by: system_manager_node\n";
    file << "history:\n";
    for (const auto & entry : history_snapshot) {
      file << "  - " << entry << '\n';
    }
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to write " + artifact_type + " metadata: " + ex.what();
    return false;
  }
}

void SystemManagerNode::appendHistoryLocked(
  const std::string & state,
  const std::string & message)
{
  std::ostringstream entry;
  entry << currentWallTimeString() << " | " << state << " | " << message;
  state_history_.push_back(entry.str());
  if (state_history_.size() > state_history_limit_) {
    // 历史记录做有界保留，避免长时间运行后状态消息无限增长到磁盘产物里。
    state_history_.erase(
      state_history_.begin(),
      state_history_.begin() + static_cast<std::ptrdiff_t>(
        state_history_.size() - state_history_limit_));
  }
}

std::string SystemManagerNode::sanitizeArtifactName(
  const std::string & value,
  const std::string & fallback) const
{
  std::string output;
  output.reserve(value.size());

  for (const auto c : value) {
    const auto uc = static_cast<unsigned char>(c);
    if (std::isalnum(uc) || c == '_' || c == '-' || c == '.') {
      output.push_back(c);
    } else if (std::isspace(uc)) {
      output.push_back('_');
    }
  }

  // 避免把隐藏文件名或相对路径片段作为自动生成的产物名。
  while (!output.empty() && output.front() == '.') {
    output.erase(output.begin());
  }
  if (output.empty()) {
    output = fallback;
  }
  if (output.size() > 80U) {
    output.resize(80U);
  }
  return output;
}

std::string SystemManagerNode::normalizeMapFormat(const std::string & format) const
{
  auto normalized = lowerCopy(nonEmptyOrDefault(format, "pcd"));
  while (!normalized.empty() && normalized.front() == '.') {
    normalized.erase(normalized.begin());
  }

  if (supportedMapFormat(normalized)) {
    return normalized;
  }

  const auto default_format = lowerCopy(default_map_format_);
  const auto fallback = supportedMapFormat(default_format) ? default_format : "pcd";
  RCLCPP_WARN(
    get_logger(),
    "Unsupported map format '%s'，已回退为 '%s'。",
    format.c_str(),
    fallback.c_str());
  return fallback;
}

bool SystemManagerNode::clearCache(std::string & error_message) const
{
  try {
    if (cache_directory_.empty()) {
      return true;
    }

    std::filesystem::path cache_path;
    if (!validateRemovableCachePath(cache_directory_, cache_path, error_message)) {
      return false;
    }

    if (std::filesystem::exists(cache_path)) {
      std::filesystem::remove_all(cache_path);
    }
    std::filesystem::create_directories(cache_path);
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to clear cache directory: " + std::string(ex.what());
    return false;
  }
}

std::string SystemManagerNode::currentWallTimeString() const
{
  const auto now = std::chrono::system_clock::now();
  const auto now_time = std::chrono::system_clock::to_time_t(now);
  std::tm local_time {};
#ifdef _WIN32
  localtime_s(&local_time, &now_time);
#else
  localtime_r(&now_time, &local_time);
#endif

  std::ostringstream out;
  out << std::put_time(&local_time, "%Y-%m-%d %H:%M:%S");
  return out.str();
}

}  // namespace system_manager_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<system_manager_pkg::SystemManagerNode>());
  rclcpp::shutdown();
  return 0;
}
