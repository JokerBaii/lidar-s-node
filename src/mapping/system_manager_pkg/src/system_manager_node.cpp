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

#include "system_manager_pkg/model_export_utils.hpp"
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

bool supportedModelFormat(const std::string & format)
{
  return format == "pcd" || format == "ply";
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
  shutdown_requested_(false),
  model_cache_max_frames_(0U),
  model_cache_max_points_(0U),
  model_cache_point_count_(0U),
  model_min_export_points_(0U),
  model_cache_only_while_mapping_(false)
{
  const auto state_topic =
    declare_parameter<std::string>("state_topic", "/system/state");
  model_input_topic_ =
    declare_parameter<std::string>("model_input_topic", "/model/cloud");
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
  model_output_directory_ =
    declare_parameter<std::string>("model_output_directory", "data/models");
  cache_directory_ = declare_parameter<std::string>("cache_directory", "data/cache");
  default_map_format_ = declare_parameter<std::string>("default_map_format", "pcd");
  default_model_format_ = declare_parameter<std::string>("default_model_format", "ply");
  model_build_duration_sec_ = declare_parameter<double>("model_build_duration_sec", 5.0);
  model_cache_max_frames_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("model_cache_max_frames", 120)));
  model_cache_max_points_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("model_cache_max_points", 500000)));
  model_min_export_points_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("model_min_export_points", 1000)));
  model_cache_only_while_mapping_ =
    declare_parameter<bool>("model_cache_only_while_mapping", false);
  state_history_limit_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("state_history_limit", 50)));
  default_map_format_ = normalizeMapFormat(default_map_format_);
  default_model_format_ = lowerCopy(nonEmptyOrDefault(default_model_format_, "ply"));
  if (!supportedModelFormat(default_model_format_)) {
    RCLCPP_WARN(
      get_logger(),
      "Unsupported default model format '%s'，已回退为 'ply'。",
      default_model_format_.c_str());
    default_model_format_ = "ply";
  }
  model_build_duration_sec_ = std::max(0.0, model_build_duration_sec_);

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    appendHistoryLocked(state_, message_);
  }

  state_pub_ = create_publisher<robot_interfaces::msg::SystemState>(state_topic, 10);
  model_cloud_sub_ = create_subscription<robot_interfaces::msg::ModelCloud>(
    model_input_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&SystemManagerNode::modelCloudCallback, this, std::placeholders::_1));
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

  RCLCPP_INFO(
    get_logger(),
    "System manager started: model_input='%s', model_output_dir='%s', model_format='%s'",
    model_input_topic_.c_str(),
    model_output_directory_.c_str(),
    default_model_format_.c_str());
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
  }

  {
    std::lock_guard<std::mutex> cache_lock(model_cache_mutex_);
    clearModelCacheLocked();
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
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
    // 当前节点只写管理层元数据，真实点云地图由建图链路生成。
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

  {
    std::lock_guard<std::mutex> cache_lock(model_cache_mutex_);
    clearModelCacheLocked();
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
  auto steadyStateAfterBuild =
    [this]() {
      std::lock_guard<std::mutex> lock(state_mutex_);
      return mapping_active_ ? std::string("mapping") : std::string("idle");
    };

  auto finishWithResult =
    [this](
    const std::shared_ptr<GoalHandleBuildModel> & handle,
    bool success,
    const std::string & state,
    const std::string & message,
    float progress) {
      auto result = std::make_shared<BuildModel::Result>();
      result->success = success;
      result->message = message;
      if (success) {
        handle->succeed(result);
      } else if (handle->is_canceling()) {
        handle->canceled(result);
      } else {
        handle->abort(result);
      }
      setState(state, message, progress);
      std::lock_guard<std::mutex> lock(state_mutex_);
      building_model_ = false;
    };

  auto publishFeedback =
    [this, &goal_handle](
    float progress,
    const std::string & stage,
    const std::string & message) {
      auto feedback = std::make_shared<BuildModel::Feedback>();
      feedback->progress = progress;
      feedback->current_stage = stage;
      goal_handle->publish_feedback(feedback);
      setState("building_model", message, progress);
    };

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    building_model_ = true;
    state_ = "building_model";
    message_ = "Building model.";
    progress_ = 0.0F;
  }

  const auto goal = goal_handle->get_goal();

  if (shutdown_requested_.load()) {
    finishWithResult(
      goal_handle,
      false,
      steadyStateAfterBuild(),
      "Build model interrupted by shutdown.",
      0.0F);
    return;
  }
  if (goal_handle->is_canceling()) {
    finishWithResult(
      goal_handle,
      false,
      steadyStateAfterBuild(),
      "Build model goal canceled.",
      0.0F);
    return;
  }

  publishFeedback(0.10F, "collecting_clouds", "Building model: collecting cached clouds");

  sensor_msgs::msg::PointCloud2 model_snapshot;
  std::string cloud_type;
  std::string error_message;
  if (!buildModelSnapshot(model_snapshot, cloud_type, error_message)) {
    finishWithResult(goal_handle, false, "error", error_message, 1.0F);
    return;
  }

  if (shutdown_requested_.load()) {
    finishWithResult(
      goal_handle,
      false,
      steadyStateAfterBuild(),
      "Build model interrupted by shutdown.",
      0.0F);
    return;
  }
  if (goal_handle->is_canceling()) {
    finishWithResult(
      goal_handle,
      false,
      steadyStateAfterBuild(),
      "Build model goal canceled.",
      0.0F);
    return;
  }

  const auto model_name = sanitizeArtifactName(goal->model_name, "model");
  const auto output_path = defaultModelPath(goal->output_path, model_name);
  publishFeedback(
    0.55F,
    "exporting",
    "Building model: exporting point cloud to " + output_path);

  if (!exportPointCloudFile(model_snapshot, output_path, error_message)) {
    finishWithResult(goal_handle, false, "error", error_message, 1.0F);
    return;
  }

  if (shutdown_requested_.load()) {
    finishWithResult(
      goal_handle,
      false,
      steadyStateAfterBuild(),
      "Build model interrupted by shutdown.",
      0.0F);
    return;
  }
  if (goal_handle->is_canceling()) {
    finishWithResult(
      goal_handle,
      false,
      steadyStateAfterBuild(),
      "Build model goal canceled.",
      0.0F);
    return;
  }

  publishFeedback(0.85F, "writing_metadata", "Building model: writing metadata");

  const auto output_file = std::filesystem::path(output_path);
  const auto metadata_path =
    (output_file.parent_path() / (output_file.stem().string() + ".model.txt")).string();
  if (!writeMetadataFile(metadata_path, "model", error_message)) {
    finishWithResult(goal_handle, false, "error", error_message, 1.0F);
    return;
  }

  std::ostringstream message;
  message << "Model build finished: " << output_path
          << " (" << pointCount(model_snapshot) << " points";
  if (!cloud_type.empty()) {
    message << ", type=" << cloud_type;
  }
  message << ")";
  finishWithResult(goal_handle, true, steadyStateAfterBuild(), message.str(), 1.0F);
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

std::string SystemManagerNode::defaultModelPath(
  const std::string & requested_path,
  const std::string & model_name) const
{
  const auto safe_model_name = sanitizeArtifactName(model_name, "model");
  const auto fallback_format = supportedModelFormat(default_model_format_) ?
    default_model_format_ :
    "ply";

  if (requested_path.empty()) {
    return (std::filesystem::path(model_output_directory_) /
           (safe_model_name + "." + fallback_format)).string();
  }

  auto requested = std::filesystem::path(requested_path);
  auto extension = lowerCopy(requested.extension().string());
  while (!extension.empty() && extension.front() == '.') {
    extension.erase(extension.begin());
  }

  if (supportedModelFormat(extension)) {
    return requested.string();
  }

  if (requested.has_extension()) {
    requested.replace_extension("." + fallback_format);
    return requested.string();
  }

  return (requested / (safe_model_name + "." + fallback_format)).string();
}

void SystemManagerNode::modelCloudCallback(robot_interfaces::msg::ModelCloud::ConstSharedPtr msg)
{
  if (!msg || pointCount(msg->cloud) == 0U) {
    return;
  }

  if (model_cache_only_while_mapping_) {
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    if (!mapping_active_) {
      return;
    }
  }

  const auto frame_points = pointCount(msg->cloud);
  {
    std::lock_guard<std::mutex> cache_lock(model_cache_mutex_);
    if (!model_cloud_cache_.empty()) {
      std::string error_message;
      const auto & previous = model_cloud_cache_.back()->cloud;
      if (!compatiblePointCloudLayout(previous, msg->cloud, error_message) ||
        previous.header.frame_id != msg->cloud.header.frame_id)
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          5000,
          "Model cache layout changed, clearing cached frames before appending new data.");
        clearModelCacheLocked();
      }
    }

    model_cloud_cache_.push_back(msg);
    model_cache_point_count_ += frame_points;
    trimModelCacheLocked();
  }
}

bool SystemManagerNode::buildModelSnapshot(
  sensor_msgs::msg::PointCloud2 & cloud,
  std::string & cloud_type,
  std::string & error_message) const
{
  std::vector<robot_interfaces::msg::ModelCloud::ConstSharedPtr> snapshot;
  {
    std::lock_guard<std::mutex> cache_lock(model_cache_mutex_);
    snapshot.assign(model_cloud_cache_.begin(), model_cloud_cache_.end());
  }

  if (snapshot.empty()) {
    error_message = "No cached /model/cloud data is available for model export.";
    return false;
  }

  sensor_msgs::msg::PointCloud2 merged;
  for (const auto & item : snapshot) {
    if (!appendPointCloud(item->cloud, merged, error_message)) {
      return false;
    }
  }

  if (pointCount(merged) < model_min_export_points_) {
    std::ostringstream message;
    message << "Model cache has only " << pointCount(merged)
            << " points, below export threshold " << model_min_export_points_ << '.';
    error_message = message.str();
    return false;
  }

  merged.header = snapshot.back()->cloud.header;
  cloud = std::move(merged);
  cloud_type = snapshot.back()->cloud_type;
  return true;
}

void SystemManagerNode::clearModelCacheLocked()
{
  model_cloud_cache_.clear();
  model_cache_point_count_ = 0U;
}

void SystemManagerNode::trimModelCacheLocked()
{
  while (model_cloud_cache_.size() > model_cache_max_frames_) {
    model_cache_point_count_ -= pointCount(model_cloud_cache_.front()->cloud);
    model_cloud_cache_.pop_front();
  }

  while (model_cloud_cache_.size() > 1U && model_cache_point_count_ > model_cache_max_points_) {
    model_cache_point_count_ -= pointCount(model_cloud_cache_.front()->cloud);
    model_cloud_cache_.pop_front();
  }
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
