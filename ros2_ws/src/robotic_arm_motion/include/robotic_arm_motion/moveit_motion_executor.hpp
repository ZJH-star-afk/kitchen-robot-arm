#ifndef ROBOTIC_ARM_MOTION__MOVEIT_MOTION_EXECUTOR_HPP_
#define ROBOTIC_ARM_MOTION__MOVEIT_MOTION_EXECUTOR_HPP_

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>

namespace robotic_arm_motion
{

struct MotionExecutorOptions
{
  std::string planning_group{"arm"};
  std::string home_state_name{"home"};
  double default_velocity_scale{0.1};
  double default_acceleration_scale{0.1};
  double cartesian_step{0.01};
  double cartesian_jump_threshold{0.0};
  double min_cartesian_fraction{0.9};
};

class MoveItMotionExecutor
{
public:
  using ExecutionCallback = std::function<void (const std::string &)>;

  MoveItMotionExecutor(
    const rclcpp::Node::SharedPtr & node,
    const MotionExecutorOptions & options);

  size_t joint_count() const;
  const std::string & planning_group() const;

  void set_execution_callback(ExecutionCallback callback);
  void configure_speed(double speed_scale);
  void stop();

  bool execute_joint_target(
    const std::vector<double> & joint_positions,
    std::string & message);

  bool execute_pose_target(
    const geometry_msgs::msg::Pose & target_pose,
    std::string & message);

  bool execute_cartesian_path(
    const std::vector<geometry_msgs::msg::Pose> & waypoints,
    std::string & message);

  bool execute_home(std::string & message);

private:
  bool plan_and_execute_current_target(std::string & message);
  double clamp_scale(double value, double fallback) const;
  void notify_executing(const std::string & message) const;

  rclcpp::Node::SharedPtr node_;
  MotionExecutorOptions options_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  ExecutionCallback execution_callback_;
};

}  // namespace robotic_arm_motion

#endif  // ROBOTIC_ARM_MOTION__MOVEIT_MOTION_EXECUTOR_HPP_
