#ifndef ROBOTIC_ARM_HARDWARE__ROBOTIC_ARM_HARDWARE_HPP_
#define ROBOTIC_ARM_HARDWARE__ROBOTIC_ARM_HARDWARE_HPP_

#include <cstddef>
#include <chrono>
#include <mutex>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <motor_driver/motor_driver.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <robotic_arm_interfaces/srv/get_gravity_compensation.hpp>
#include <robotic_arm_interfaces/srv/get_motor_gains.hpp>
#include <robotic_arm_interfaces/msg/can_bus_status.hpp>
#include <robotic_arm_interfaces/msg/control_loop_stats.hpp>
#include <robotic_arm_interfaces/srv/set_gravity_compensation.hpp>
#include <robotic_arm_interfaces/srv/set_motor_gains.hpp>
#include <robotic_arm_motion/pinocchio_motion_model.hpp>

namespace robotic_arm_hardware
{

class RoboticArmHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RoboticArmHardware)

  ~RoboticArmHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  struct JointTransform
  {
    double position_scale{1.0};
    double position_offset{0.0};
    double velocity_scale{1.0};
  };

  struct JointLimit
  {
    double min_position{0.0};
    double max_position{0.0};
    bool has_position_limit{false};
  };

  struct GravityCompensationConfig
  {
    bool enabled{false};
    double scale{0.0};
    double max_effort{0.0};
    std::vector<bool> joint_enabled;
    std::vector<double> joint_scale;
    std::vector<double> joint_sign;
  };

  struct CanBusMotorMonitor
  {
    std::string joint_name;
    uint8_t can_id{0};
    std::string control_mode;
    uint32_t tx_count{0};
    uint32_t rx_count{0};
    uint32_t write_fail_count{0};
    uint32_t consecutive_write_failures{0};
    uint32_t last_tx_count{0};
    uint32_t last_rx_count{0};
    uint32_t last_write_fail_count{0};
    bool has_rx{false};
    std::chrono::steady_clock::time_point last_rx_time;
  };

  struct CanBusCommandMonitor
  {
    std::string command_type;
    uint32_t tx_count{0};
    uint32_t fail_count{0};
    uint32_t last_tx_count{0};
    uint32_t last_fail_count{0};
  };

  struct ControlLoopProfiler
  {
    bool enabled{false};
    double expected_period_ms{2.0};
    double deadline_tolerance{1.5};
    uint32_t window_size{200};
    double publish_rate{10.0};
    uint32_t total_cycles{0};
    uint32_t missed_deadlines{0};
    bool first_cycle{true};
    std::chrono::steady_clock::time_point last_read_start;
    std::vector<double> period_samples_ms;
    std::vector<double> read_samples_ms;
    std::vector<double> write_samples_ms;
    std::vector<double> cycle_samples_ms;
  };

  bool is_mock_hardware() const;
  bool configure_motor_bus(std::string & message);
  bool configure_gravity_compensation(std::string & message);
  void configure_control_loop_profiler();
  void initialize_can_bus_monitor();
  void start_service_node();
  void stop_service_node();
  void handle_set_motor_gains(
    const std::shared_ptr<robotic_arm_interfaces::srv::SetMotorGains::Request> request,
    std::shared_ptr<robotic_arm_interfaces::srv::SetMotorGains::Response> response);
  void handle_get_motor_gains(
    const std::shared_ptr<robotic_arm_interfaces::srv::GetMotorGains::Request> request,
    std::shared_ptr<robotic_arm_interfaces::srv::GetMotorGains::Response> response);
  void handle_set_gravity_compensation(
    const std::shared_ptr<robotic_arm_interfaces::srv::SetGravityCompensation::Request> request,
    std::shared_ptr<robotic_arm_interfaces::srv::SetGravityCompensation::Response> response);
  void handle_get_gravity_compensation(
    const std::shared_ptr<robotic_arm_interfaces::srv::GetGravityCompensation::Request> request,
    std::shared_ptr<robotic_arm_interfaces::srv::GetGravityCompensation::Response> response);
  size_t joint_index_by_name(const std::string & joint_name) const;
  bool read_joint_state(size_t index, std::string & message);
  void record_can_bus_tx(size_t index, bool success);
  void record_can_bus_rx(size_t index, uint64_t rx_count);
  void publish_can_bus_status();
  void record_control_loop_timing(
    std::chrono::steady_clock::time_point read_start,
    std::chrono::steady_clock::time_point read_end,
    std::chrono::steady_clock::time_point write_start,
    std::chrono::steady_clock::time_point write_end);
  void publish_control_loop_stats();
  size_t command_monitor_index(const std::string & command_type);
  double initial_position_for_joint(const hardware_interface::ComponentInfo & joint) const;
  static double command_or_state(double command, double state);
  static double clamp(double value, double lower, double upper);
  JointLimit position_limit_for_joint(const hardware_interface::ComponentInfo & joint) const;
  double apply_position_safety(size_t index, double target_position, double period_seconds);
  double to_joint_position(size_t index, double raw_position) const;
  double to_joint_velocity(size_t index, double raw_velocity) const;
  double to_raw_position(size_t index, double joint_position) const;
  double to_raw_velocity(size_t index, double joint_velocity) const;
  std::vector<double> compute_gravity_compensation(double output_scale);
  double gravity_compensation_ramp_scale(const rclcpp::Time & time);

  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_efforts_;
  std::vector<double> position_commands_;
  std::vector<double> velocity_commands_;
  std::vector<double> effort_commands_;
  std::vector<double> safe_position_commands_;
  std::vector<JointTransform> joint_transforms_;
  std::vector<JointLimit> joint_limits_;
  motor_driver::MotorBusOptions motor_bus_options_;
  std::vector<motor_driver::MotorJointConfig> motor_joint_configs_;
  std::unique_ptr<motor_driver::MotorBus> motor_bus_;
  std::unique_ptr<robotic_arm_motion::PinocchioMotionModel> motion_model_;
  GravityCompensationConfig gravity_compensation_;
  double gravity_compensation_ramp_seconds_{2.0};
  bool gravity_compensation_ramp_started_{false};
  rclcpp::Time gravity_compensation_ramp_start_time_;
  double max_command_step_{0.02};
  double max_command_velocity_{0.8};
  bool require_startup_feedback_{true};
  double can_bus_monitor_publish_rate_{2.0};
  uint32_t consecutive_write_failures_{0};
  std::vector<CanBusMotorMonitor> can_bus_motor_monitors_;
  std::vector<CanBusCommandMonitor> can_bus_command_monitors_;
  std::chrono::steady_clock::time_point can_bus_last_publish_time_;
  std::mutex can_bus_monitor_mutex_;
  double min_gain_kp_{0.0};
  double max_gain_kp_{80.0};
  double min_gain_kd_{0.0};
  double max_gain_kd_{5.0};
  std::mutex gains_mutex_;
  std::mutex gravity_compensation_mutex_;
  rclcpp::Node::SharedPtr service_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr service_executor_;
  rclcpp::Service<robotic_arm_interfaces::srv::SetMotorGains>::SharedPtr set_gains_service_;
  rclcpp::Service<robotic_arm_interfaces::srv::GetMotorGains>::SharedPtr get_gains_service_;
  rclcpp::Service<robotic_arm_interfaces::srv::SetGravityCompensation>::SharedPtr
    set_gravity_compensation_service_;
  rclcpp::Service<robotic_arm_interfaces::srv::GetGravityCompensation>::SharedPtr
    get_gravity_compensation_service_;
  rclcpp::Publisher<robotic_arm_interfaces::msg::CanBusStatus>::SharedPtr
    can_bus_status_pub_;
  rclcpp::TimerBase::SharedPtr can_bus_status_timer_;
  ControlLoopProfiler profiler_;
  std::chrono::steady_clock::time_point profiler_read_start_;
  std::chrono::steady_clock::time_point profiler_read_end_;
  std::chrono::steady_clock::time_point profiler_write_start_;
  std::chrono::steady_clock::time_point profiler_write_end_;
  std::mutex profiler_mutex_;
  rclcpp::Publisher<robotic_arm_interfaces::msg::ControlLoopStats>::SharedPtr
    control_loop_stats_pub_;
  rclcpp::TimerBase::SharedPtr control_loop_stats_timer_;
  std::thread service_thread_;
  size_t debug_write_counter_{0};
};

}  // namespace robotic_arm_hardware

#endif  // ROBOTIC_ARM_HARDWARE__ROBOTIC_ARM_HARDWARE_HPP_
