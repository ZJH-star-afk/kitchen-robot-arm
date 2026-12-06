#include <robotic_arm_motion/moveit_motion_executor.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

#include <moveit_msgs/msg/robot_trajectory.hpp>

namespace robotic_arm_motion
{
namespace
{

std::string moveit_error_message(
  const moveit::core::MoveItErrorCode & result,
  const std::string & context)
{
  return context + " failed with MoveIt error code " + std::to_string(result.val);
}

}  // namespace

MoveItMotionExecutor::MoveItMotionExecutor(
  const rclcpp::Node::SharedPtr & node,
  const MotionExecutorOptions & options)
: node_(node),
  options_(options)
{
  move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
    node_,
    options_.planning_group);
  move_group_->setMaxVelocityScalingFactor(options_.default_velocity_scale);
  move_group_->setMaxAccelerationScalingFactor(options_.default_acceleration_scale);
}

size_t MoveItMotionExecutor::joint_count() const
{
  return static_cast<size_t>(move_group_->getVariableCount());
}

const std::string & MoveItMotionExecutor::planning_group() const
{
  return options_.planning_group;
}

void MoveItMotionExecutor::set_execution_callback(ExecutionCallback callback)
{
  execution_callback_ = std::move(callback);
}

void MoveItMotionExecutor::configure_speed(double speed_scale)
{
  const double scale = clamp_scale(speed_scale, options_.default_velocity_scale);
  move_group_->setMaxVelocityScalingFactor(scale);
  move_group_->setMaxAccelerationScalingFactor(
    clamp_scale(speed_scale, options_.default_acceleration_scale));
}

void MoveItMotionExecutor::stop()
{
  move_group_->stop();
}

bool MoveItMotionExecutor::execute_joint_target(
  const std::vector<double> & joint_positions,
  std::string & message)
{
  if (joint_positions.size() != joint_count()) {
    message = "joint target size mismatch: expected " + std::to_string(joint_count()) +
      ", got " + std::to_string(joint_positions.size());
    return false;
  }

  move_group_->setJointValueTarget(joint_positions);
  return plan_and_execute_current_target(message);
}

bool MoveItMotionExecutor::execute_pose_target(
  const geometry_msgs::msg::Pose & target_pose,
  std::string & message)
{
  move_group_->setPoseTarget(target_pose);
  return plan_and_execute_current_target(message);
}

bool MoveItMotionExecutor::execute_cartesian_path(
  const std::vector<geometry_msgs::msg::Pose> & waypoints,
  std::string & message)
{
  if (waypoints.empty()) {
    message = "cartesian path requires at least one waypoint";
    return false;
  }

  moveit_msgs::msg::RobotTrajectory trajectory;
  const double fraction = move_group_->computeCartesianPath(
    waypoints,
    options_.cartesian_step,
    options_.cartesian_jump_threshold,
    trajectory);

  if (fraction < options_.min_cartesian_fraction) {
    message = "cartesian path fraction below threshold: " + std::to_string(fraction);
    return false;
  }

  notify_executing("executing cartesian motion");
  const auto execute_result = move_group_->execute(trajectory);
  if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
    message = moveit_error_message(execute_result, "cartesian trajectory execution");
    return false;
  }

  message = "cartesian motion executed";
  return true;
}

bool MoveItMotionExecutor::execute_home(std::string & message)
{
  move_group_->setNamedTarget(options_.home_state_name);
  return plan_and_execute_current_target(message);
}

bool MoveItMotionExecutor::plan_and_execute_current_target(std::string & message)
{
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const auto plan_result = move_group_->plan(plan);
  if (plan_result != moveit::core::MoveItErrorCode::SUCCESS) {
    message = moveit_error_message(plan_result, "planning");
    move_group_->clearPoseTargets();
    return false;
  }

  notify_executing("executing planned motion");
  const auto execute_result = move_group_->execute(plan);
  move_group_->clearPoseTargets();
  if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
    message = moveit_error_message(execute_result, "trajectory execution");
    return false;
  }

  message = "motion executed";
  return true;
}

double MoveItMotionExecutor::clamp_scale(double value, double fallback) const
{
  if (!std::isfinite(value) || value <= 0.0) {
    return fallback;
  }
  return std::clamp(value, 0.01, 1.0);
}

void MoveItMotionExecutor::notify_executing(const std::string & message) const
{
  if (execution_callback_) {
    execution_callback_(message);
  }
}

}  // namespace robotic_arm_motion
