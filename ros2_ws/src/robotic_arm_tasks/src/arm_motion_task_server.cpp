#include <cmath>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <robotic_arm_motion/moveit_motion_executor.hpp>
#include <robotic_arm_interfaces/action/execute_motion.hpp>
#include <robotic_arm_interfaces/msg/motion_status.hpp>
#include <robotic_arm_interfaces/srv/list_motion_presets.hpp>
#include <robotic_arm_interfaces/srv/set_joint_target.hpp>
#include <robotic_arm_interfaces/srv/set_pose_target.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace
{
using ExecuteMotion = robotic_arm_interfaces::action::ExecuteMotion;
using GoalHandleExecuteMotion = rclcpp_action::ServerGoalHandle<ExecuteMotion>;
using ListMotionPresets = robotic_arm_interfaces::srv::ListMotionPresets;
using MotionStatus = robotic_arm_interfaces::msg::MotionStatus;
using SetJointTarget = robotic_arm_interfaces::srv::SetJointTarget;
using SetPoseTarget = robotic_arm_interfaces::srv::SetPoseTarget;

constexpr auto kStatusTopic = "/arm/status";
constexpr auto kExecuteMotionAction = "/arm/execute_motion";
constexpr auto kSetJointTargetService = "/arm/set_joint_target";
constexpr auto kSetPoseTargetService = "/arm/set_pose_target";
constexpr auto kListMotionPresetsService = "/arm/list_motion_presets";
constexpr auto kHomeService = "/arm/home";
constexpr auto kStopService = "/arm/stop";

struct PresetMotion
{
  std::vector<double> joint_positions;
  double speed_scale{0.0};
};

}  // namespace

class ArmMotionTaskServer
{
public:
  explicit ArmMotionTaskServer(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    planning_group_ = node_->declare_parameter<std::string>("planning_group", "arm");
    home_state_name_ = node_->declare_parameter<std::string>("home_state_name", "home");
    expected_joint_count_ = static_cast<size_t>(
      node_->declare_parameter<int>("expected_joint_count", 6));
    default_velocity_scale_ = node_->declare_parameter<double>("default_velocity_scale", 0.1);
    default_acceleration_scale_ =
      node_->declare_parameter<double>("default_acceleration_scale", 0.1);
    cartesian_step_ = node_->declare_parameter<double>("cartesian_step", 0.01);
    cartesian_jump_threshold_ = node_->declare_parameter<double>("cartesian_jump_threshold", 0.0);
    min_cartesian_fraction_ = node_->declare_parameter<double>("min_cartesian_fraction", 0.9);
    load_preset_motions();

    status_pub_ = node_->create_publisher<MotionStatus>(
      kStatusTopic, rclcpp::QoS(
        10).transient_local());

    action_server_ = rclcpp_action::create_server<ExecuteMotion>(
      node_,
      kExecuteMotionAction,
      std::bind(
        &ArmMotionTaskServer::handle_goal, this, std::placeholders::_1,
        std::placeholders::_2),
      std::bind(&ArmMotionTaskServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&ArmMotionTaskServer::handle_accepted, this, std::placeholders::_1));

    set_joint_service_ = node_->create_service<SetJointTarget>(
      kSetJointTargetService,
      std::bind(
        &ArmMotionTaskServer::handle_set_joint_target,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    set_pose_service_ = node_->create_service<SetPoseTarget>(
      kSetPoseTargetService,
      std::bind(
        &ArmMotionTaskServer::handle_set_pose_target,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    list_presets_service_ = node_->create_service<ListMotionPresets>(
      kListMotionPresetsService,
      std::bind(
        &ArmMotionTaskServer::handle_list_motion_presets,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    home_service_ = node_->create_service<std_srvs::srv::Trigger>(
      kHomeService,
      std::bind(
        &ArmMotionTaskServer::handle_home, this, std::placeholders::_1,
        std::placeholders::_2));

    stop_service_ = node_->create_service<std_srvs::srv::Trigger>(
      kStopService,
      std::bind(
        &ArmMotionTaskServer::handle_stop, this, std::placeholders::_1,
        std::placeholders::_2));

    publish_status("IDLE", "", 0.0, false, false, "task server ready");
    RCLCPP_INFO(
      node_->get_logger(),
      "Arm motion task server ready: action=%s, planning_group=%s, motion executor will initialize on first request",
      kExecuteMotionAction,
      planning_group_.c_str());
  }

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const ExecuteMotion::Goal> goal)
  {
    const bool has_joint_target = !goal->joint_positions.empty();
    const bool has_pose_target = !goal->target_poses.empty();
    const bool has_preset_target = is_preset_motion(goal->task_name);

    if ((has_joint_target && has_pose_target) ||
      (!has_joint_target && !has_pose_target && !has_preset_target))
    {
      RCLCPP_WARN(
        node_->get_logger(),
        "Rejecting goal '%s': provide joint_positions, target_poses, or a known preset task_name",
        goal->task_name.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (has_joint_target && goal->joint_positions.size() != expected_joint_count_) {
      RCLCPP_WARN(
        node_->get_logger(),
        "Rejecting goal '%s': expected %zu joint values, got %zu",
        goal->task_name.c_str(),
        expected_joint_count_,
        goal->joint_positions.size());
      return rclcpp_action::GoalResponse::REJECT;
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleExecuteMotion>)
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);
    if (!ensure_motion_executor()) {
      return rclcpp_action::CancelResponse::REJECT;
    }
    motion_executor_->stop();
    publish_status("CANCELING", active_task_, 0.0, false, false, "cancel requested");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleExecuteMotion> goal_handle)
  {
    std::thread{std::bind(&ArmMotionTaskServer::execute_goal, this, goal_handle)}.detach();
  }

  void execute_goal(const std::shared_ptr<GoalHandleExecuteMotion> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    const std::string task_name = goal->task_name.empty() ? "execute_motion" : goal->task_name;
    auto result = std::make_shared<ExecuteMotion::Result>();

    if (goal_handle->is_canceling()) {
      result->success = false;
      result->message = "goal canceled before execution";
      goal_handle->canceled(result);
      return;
    }

    publish_action_feedback(goal_handle, 0.05, "PLANNING");
    publish_status("PLANNING", task_name, 0.05, true, false, "planning motion");

    bool success = false;
    std::string message;
    const auto * preset_motion = preset_for_task(task_name);
    {
      std::lock_guard<std::mutex> lock(moveit_mutex_);
      if (!ensure_motion_executor()) {
        success = false;
        message = "motion executor initialization failed";
      } else {
        active_task_ = task_name;

        if (!goal->joint_positions.empty()) {
          motion_executor_->configure_speed(goal->speed_scale);
          success = motion_executor_->execute_joint_target(goal->joint_positions, message);
        } else if (preset_motion != nullptr) {
          motion_executor_->configure_speed(
            resolve_speed_scale(goal->speed_scale, preset_motion->speed_scale));
          success = motion_executor_->execute_joint_target(preset_motion->joint_positions, message);
        } else if (goal->use_cartesian) {
          motion_executor_->configure_speed(goal->speed_scale);
          success = motion_executor_->execute_cartesian_path(goal->target_poses, message);
        } else {
          motion_executor_->configure_speed(goal->speed_scale);
          success = motion_executor_->execute_pose_target(goal->target_poses.back(), message);
        }
      }
    }

    if (goal_handle->is_canceling()) {
      result->success = false;
      result->message = "goal canceled";
      publish_status("IDLE", task_name, 0.0, false, false, result->message);
      goal_handle->canceled(result);
      return;
    }

    result->success = success;
    result->message = message;
    if (success) {
      publish_action_feedback(goal_handle, 1.0, "SUCCEEDED");
      publish_status("IDLE", task_name, 1.0, false, false, message);
      goal_handle->succeed(result);
    } else {
      publish_status("ERROR", task_name, 0.0, false, true, message);
      goal_handle->abort(result);
    }
  }

  void handle_set_joint_target(
    const std::shared_ptr<SetJointTarget::Request> request,
    const std::shared_ptr<SetJointTarget::Response> response)
  {
    if (request->joint_positions.size() != expected_joint_count_) {
      response->success = false;
      response->message = "joint_positions size does not match planning group";
      publish_status("ERROR", "set_joint_target", 0.0, false, true, response->message);
      return;
    }

    std::lock_guard<std::mutex> lock(moveit_mutex_);
    if (!ensure_motion_executor()) {
      response->success = false;
      response->message = "motion executor initialization failed";
      publish_status("ERROR", "set_joint_target", 0.0, false, true, response->message);
      return;
    }
    active_task_ = "set_joint_target";
    motion_executor_->configure_speed(request->speed_scale);
    publish_status("PLANNING", "set_joint_target", 0.05, true, false, "planning joint target");
    response->success = motion_executor_->execute_joint_target(
      request->joint_positions,
      response->message);
    publish_status(
      response->success ? "IDLE" : "ERROR",
      "set_joint_target",
      response->success ? 1.0 : 0.0,
      false,
      !response->success,
      response->message);
  }

  void handle_set_pose_target(
    const std::shared_ptr<SetPoseTarget::Request> request,
    const std::shared_ptr<SetPoseTarget::Response> response)
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);
    if (!ensure_motion_executor()) {
      response->success = false;
      response->message = "motion executor initialization failed";
      publish_status("ERROR", "set_pose_target", 0.0, false, true, response->message);
      return;
    }
    active_task_ = "set_pose_target";
    motion_executor_->configure_speed(request->speed_scale);
    publish_status("PLANNING", "set_pose_target", 0.05, true, false, "planning pose target");

    if (request->use_cartesian) {
      response->success = motion_executor_->execute_cartesian_path(
        {request->target_pose},
        response->message);
    } else {
      response->success = motion_executor_->execute_pose_target(
        request->target_pose,
        response->message);
    }

    publish_status(
      response->success ? "IDLE" : "ERROR",
      "set_pose_target",
      response->success ? 1.0 : 0.0,
      false,
      !response->success,
      response->message);
  }

  void handle_list_motion_presets(
    const std::shared_ptr<ListMotionPresets::Request>,
    const std::shared_ptr<ListMotionPresets::Response> response)
  {
    response->success = true;
    response->message = "ok";
    response->names.reserve(preset_order_.size());
    response->speed_scales.reserve(preset_order_.size());
    for (const auto & name : preset_order_) {
      const auto preset = preset_motions_.find(name);
      if (preset == preset_motions_.end()) {
        continue;
      }
      response->names.push_back(name);
      response->speed_scales.push_back(preset->second.speed_scale);
    }
  }

  void handle_home(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);
    if (!ensure_motion_executor()) {
      response->success = false;
      response->message = "motion executor initialization failed";
      publish_status("ERROR", "home", 0.0, false, true, response->message);
      return;
    }
    active_task_ = "home";
    motion_executor_->configure_speed(default_velocity_scale_);
    response->success = motion_executor_->execute_home(response->message);
    publish_status(
      response->success ? "IDLE" : "ERROR",
      "home",
      response->success ? 1.0 : 0.0,
      false,
      !response->success,
      response->message);
  }

  void handle_stop(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);
    if (!ensure_motion_executor()) {
      response->success = false;
      response->message = "motion executor initialization failed";
      publish_status("ERROR", "stop", 0.0, false, true, response->message);
      return;
    }
    motion_executor_->stop();
    response->success = true;
    response->message = "motion stopped";
    publish_status("IDLE", "stop", 0.0, false, false, response->message);
  }

  bool ensure_motion_executor()
  {
    if (motion_executor_) {
      return true;
    }

    publish_status(
      "INITIALIZING", active_task_, 0.0, false, false,
      "initializing MoveIt motion executor");

    robotic_arm_motion::MotionExecutorOptions motion_options;
    motion_options.planning_group = planning_group_;
    motion_options.home_state_name = home_state_name_;
    motion_options.default_velocity_scale = default_velocity_scale_;
    motion_options.default_acceleration_scale = default_acceleration_scale_;
    motion_options.cartesian_step = cartesian_step_;
    motion_options.cartesian_jump_threshold = cartesian_jump_threshold_;
    motion_options.min_cartesian_fraction = min_cartesian_fraction_;

    try {
      motion_executor_ = std::make_unique<robotic_arm_motion::MoveItMotionExecutor>(
        node_,
        motion_options);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node_->get_logger(), "Failed to initialize motion executor: %s", error.what());
      return false;
    }

    motion_executor_->set_execution_callback(
      [this](const std::string & message) {
        publish_status("EXECUTING", active_task_, 0.6, true, false, message);
      });
    RCLCPP_INFO(node_->get_logger(), "MoveIt motion executor initialized");
    return true;
  }

  void load_preset_motions()
  {
    const auto preset_names = node_->declare_parameter<std::vector<std::string>>(
      "preset_names",
      std::vector<std::string>{});

    for (const auto & name : preset_names) {
      const auto joint_parameter = "presets." + name + ".joint_positions";
      const auto speed_parameter = "presets." + name + ".speed_scale";
      auto joint_positions = node_->declare_parameter<std::vector<double>>(
        joint_parameter,
        std::vector<double>{});
      const auto speed_scale = node_->declare_parameter<double>(speed_parameter, 0.0);

      if (joint_positions.size() != expected_joint_count_) {
        RCLCPP_WARN(
          node_->get_logger(),
          "Ignoring preset '%s': expected %zu joint values, got %zu",
          name.c_str(),
          expected_joint_count_,
          joint_positions.size());
        continue;
      }

      preset_motions_[name] = PresetMotion{joint_positions, speed_scale};
      preset_order_.push_back(name);
    }

    RCLCPP_INFO(
      node_->get_logger(),
      "Loaded %zu preset motion(s)",
      preset_motions_.size());
  }

  bool is_preset_motion(const std::string & task_name) const
  {
    return preset_motions_.find(task_name) != preset_motions_.end();
  }

  const PresetMotion * preset_for_task(const std::string & task_name) const
  {
    const auto preset = preset_motions_.find(task_name);
    if (preset == preset_motions_.end()) {
      return nullptr;
    }
    return &preset->second;
  }

  double resolve_speed_scale(double requested, double preset) const
  {
    if (std::isfinite(requested) && requested > 0.0) {
      return requested;
    }
    return preset;
  }

  void publish_action_feedback(
    const std::shared_ptr<GoalHandleExecuteMotion> & goal_handle,
    double progress,
    const std::string & state)
  {
    auto feedback = std::make_shared<ExecuteMotion::Feedback>();
    feedback->progress = progress;
    feedback->current_state = state;
    goal_handle->publish_feedback(feedback);
  }

  void publish_status(
    const std::string & state,
    const std::string & task,
    double progress,
    bool is_moving,
    bool has_error,
    const std::string & message)
  {
    MotionStatus status;
    status.header.stamp = node_->now();
    status.header.frame_id = "world";
    status.state = state;
    status.current_task = task;
    status.progress = progress;
    status.is_moving = is_moving;
    status.has_error = has_error;
    status.message = message;
    status_pub_->publish(status);
  }

  rclcpp::Node::SharedPtr node_;
  std::string planning_group_;
  std::string home_state_name_;
  std::string active_task_;
  size_t expected_joint_count_;
  double default_velocity_scale_;
  double default_acceleration_scale_;
  double cartesian_step_;
  double cartesian_jump_threshold_;
  double min_cartesian_fraction_;
  std::mutex moveit_mutex_;
  std::unordered_map<std::string, PresetMotion> preset_motions_;
  std::vector<std::string> preset_order_;

  std::unique_ptr<robotic_arm_motion::MoveItMotionExecutor> motion_executor_;
  rclcpp::Publisher<MotionStatus>::SharedPtr status_pub_;
  rclcpp_action::Server<ExecuteMotion>::SharedPtr action_server_;
  rclcpp::Service<SetJointTarget>::SharedPtr set_joint_service_;
  rclcpp::Service<SetPoseTarget>::SharedPtr set_pose_service_;
  rclcpp::Service<ListMotionPresets>::SharedPtr list_presets_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr home_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("arm_motion_task_server");

  auto task_server = std::make_shared<ArmMotionTaskServer>(node);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  task_server.reset();
  rclcpp::shutdown();
  return 0;
}
