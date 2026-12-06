#include <robotic_arm_hardware/robotic_arm_hardware.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace robotic_arm_hardware
{

RoboticArmHardware::~RoboticArmHardware()
{
  stop_service_node();
}

hardware_interface::CallbackReturn RoboticArmHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto joint_count = info_.joints.size();
  hw_positions_.assign(joint_count, 0.0);
  hw_velocities_.assign(joint_count, 0.0);
  hw_efforts_.assign(joint_count, 0.0);
  position_commands_.assign(joint_count, std::numeric_limits<double>::quiet_NaN());
  velocity_commands_.assign(joint_count, std::numeric_limits<double>::quiet_NaN());
  effort_commands_.assign(joint_count, std::numeric_limits<double>::quiet_NaN());
  safe_position_commands_.assign(joint_count, 0.0);
  joint_transforms_.assign(joint_count, JointTransform{});
  joint_limits_.assign(joint_count, JointLimit{});

  for (size_t i = 0; i < joint_count; ++i) {
    hw_positions_[i] = initial_position_for_joint(info_.joints[i]);
    position_commands_[i] = hw_positions_[i];
    safe_position_commands_[i] = hw_positions_[i];
    joint_limits_[i] = position_limit_for_joint(info_.joints[i]);
  }

  std::string message;
  if (!configure_motor_bus(message)) {
    RCLCPP_ERROR(rclcpp::get_logger("RoboticArmHardware"), "%s", message.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!configure_gravity_compensation(message)) {
    RCLCPP_ERROR(rclcpp::get_logger("RoboticArmHardware"), "%s", message.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  configure_control_loop_profiler();
  initialize_can_bus_monitor();

  start_service_node();

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RoboticArmHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    for (const auto & interface : info_.joints[i].state_interfaces) {
      if (interface.name == hardware_interface::HW_IF_POSITION) {
        state_interfaces.emplace_back(info_.joints[i].name, interface.name, &hw_positions_[i]);
      } else if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        state_interfaces.emplace_back(info_.joints[i].name, interface.name, &hw_velocities_[i]);
      } else if (interface.name == hardware_interface::HW_IF_EFFORT) {
        state_interfaces.emplace_back(info_.joints[i].name, interface.name, &hw_efforts_[i]);
      }
    }
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RoboticArmHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    for (const auto & interface : info_.joints[i].command_interfaces) {
      if (interface.name == hardware_interface::HW_IF_POSITION) {
        command_interfaces.emplace_back(
          info_.joints[i].name, interface.name,
          &position_commands_[i]);
      } else if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        command_interfaces.emplace_back(
          info_.joints[i].name, interface.name,
          &velocity_commands_[i]);
      } else if (interface.name == hardware_interface::HW_IF_EFFORT) {
        command_interfaces.emplace_back(info_.joints[i].name, interface.name, &effort_commands_[i]);
      }
    }
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn RoboticArmHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::string message;
  if (!motor_bus_->open(message)) {
    RCLCPP_ERROR(rclcpp::get_logger("RoboticArmHardware"), "%s", message.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!motor_bus_->activate(message)) {
    RCLCPP_ERROR(rclcpp::get_logger("RoboticArmHardware"), "%s", message.c_str());
    motor_bus_->close();
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (is_mock_hardware()) {
    for (size_t i = 0; i < motor_joint_configs_.size(); ++i) {
      motor_driver::MotorCommand command;
      command.position = hw_positions_[i];
      command.kp = motor_joint_configs_[i].kp;
      command.kd = motor_joint_configs_[i].kd;
      motor_bus_->write_command(motor_joint_configs_[i].can_id, command, message);
    }
  }

  bool has_missing_startup_feedback = false;
  for (size_t i = 0; i < hw_positions_.size(); ++i) {
    if (!read_joint_state(i, message) && !is_mock_hardware()) {
      has_missing_startup_feedback = true;
      RCLCPP_ERROR(
        rclcpp::get_logger("RoboticArmHardware"),
        "joint %s has no startup feedback during activate: %s",
        info_.joints[i].name.c_str(),
        message.c_str());
    }
  }
  if (has_missing_startup_feedback && require_startup_feedback_) {
    RCLCPP_ERROR(
      rclcpp::get_logger("RoboticArmHardware"),
      "startup feedback check failed; refusing to activate real hardware");
    motor_bus_->deactivate(message);
    motor_bus_->close();
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (size_t i = 0; i < hw_positions_.size(); ++i) {
    position_commands_[i] = hw_positions_[i];
    safe_position_commands_[i] = hw_positions_[i];
    velocity_commands_[i] = 0.0;
    effort_commands_[i] = 0.0;
  }
  gravity_compensation_ramp_started_ = false;
  consecutive_write_failures_ = 0;

  // Reset profiler state on activate so measurements are clean
  if (profiler_.enabled) {
    std::lock_guard<std::mutex> lock(profiler_mutex_);
    profiler_.total_cycles = 0;
    profiler_.missed_deadlines = 0;
    profiler_.first_cycle = true;
    profiler_.period_samples_ms.clear();
    profiler_.read_samples_ms.clear();
    profiler_.write_samples_ms.clear();
    profiler_.cycle_samples_ms.clear();
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RoboticArmHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  std::string message;
  if (motor_bus_ != nullptr) {
    motor_bus_->deactivate(message);
    motor_bus_->close();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type RoboticArmHardware::read(
  const rclcpp::Time &,
  const rclcpp::Duration & period)
{
  if (profiler_.enabled) {
    profiler_read_start_ = std::chrono::steady_clock::now();
  }

  const double seconds = period.seconds();
  std::string message;

  for (size_t i = 0; i < hw_positions_.size(); ++i) {
    const double previous_position = hw_positions_[i];
    if (read_joint_state(i, message)) {
      if (!std::isfinite(hw_velocities_[i]) && seconds > 0.0) {
        hw_velocities_[i] = (hw_positions_[i] - previous_position) / seconds;
      }
      continue;
    }

    if (is_mock_hardware()) {
      hw_positions_[i] = command_or_state(position_commands_[i], hw_positions_[i]);
      hw_efforts_[i] = command_or_state(effort_commands_[i], hw_efforts_[i]);
      if (std::isfinite(velocity_commands_[i]) && std::fabs(velocity_commands_[i]) > 0.0) {
        hw_velocities_[i] = velocity_commands_[i];
      } else if (seconds > 0.0) {
        hw_velocities_[i] = (hw_positions_[i] - previous_position) / seconds;
      }
    } else {
      RCLCPP_WARN(
        rclcpp::get_logger("RoboticArmHardware"),
        "joint %s read failed: %s",
        info_.joints[i].name.c_str(),
        message.c_str());
    }
  }

  if (profiler_.enabled) {
    profiler_read_end_ = std::chrono::steady_clock::now();
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RoboticArmHardware::write(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  if (profiler_.enabled) {
    profiler_write_start_ = std::chrono::steady_clock::now();
  }

  std::string message;
  ++debug_write_counter_;
  const std::vector<double> gravity_efforts =
    compute_gravity_compensation(gravity_compensation_ramp_scale(time));
  for (size_t i = 0; i < motor_joint_configs_.size(); ++i) {
    motor_driver::MotorCommand command;
    const double joint_position_target = command_or_state(position_commands_[i], hw_positions_[i]);
    const double joint_position_command =
      apply_position_safety(i, joint_position_target, period.seconds());
    const double joint_velocity_command =
      std::isfinite(velocity_commands_[i]) ? velocity_commands_[i] : 0.0;
    const double joint_effort_command =
      std::isfinite(effort_commands_[i]) ? effort_commands_[i] : 0.0;
    const double joint_gravity_effort =
      i < gravity_efforts.size() && std::isfinite(gravity_efforts[i]) ? gravity_efforts[i] : 0.0;
    const double joint_total_effort = joint_effort_command + joint_gravity_effort;

    command.position = to_raw_position(i, joint_position_command);
    command.velocity = to_raw_velocity(i, joint_velocity_command);
    command.effort = joint_total_effort;
    {
      std::lock_guard<std::mutex> lock(gains_mutex_);
      command.kp = motor_joint_configs_[i].kp;
      command.kd = motor_joint_configs_[i].kd;
    }

    // if (!is_mock_hardware() && debug_write_counter_ % 100 == 0 && i == 0) {
    //   RCLCPP_INFO(
    //     rclcpp::get_logger(
    //       "RoboticArmHardware"),
    //     "write joint=%s joint_cmd(pos=%.4f vel=%.4f eff=%.4f grav=%.4f) raw_cmd(pos=%.4f vel=%.4f eff=%.4f) state(pos=%.4f vel=%.4f eff=%.4f)",
    //     info_.joints[i].name.c_str(),
    //     joint_position_command,
    //     joint_velocity_command,
    //     joint_effort_command,
    //     joint_gravity_effort,
    //     command.position,
    //     command.velocity,
    //     command.effort,
    //     hw_positions_[i],
    //     hw_velocities_[i],
    //     hw_efforts_[i]);
    // }

    const bool command_sent =
      motor_bus_->write_command(motor_joint_configs_[i].can_id, command, message);
    record_can_bus_tx(i, command_sent);
    if (!command_sent) {
      RCLCPP_WARN(
        rclcpp::get_logger("RoboticArmHardware"),
        "joint %s write failed: %s",
        info_.joints[i].name.c_str(),
        message.c_str());
    }
  }

  if (profiler_.enabled) {
    profiler_write_end_ = std::chrono::steady_clock::now();
    record_control_loop_timing(
      profiler_read_start_, profiler_read_end_,
      profiler_write_start_, profiler_write_end_);
  }

  return hardware_interface::return_type::OK;
}

bool RoboticArmHardware::is_mock_hardware() const
{
  const auto mock_parameter = info_.hardware_parameters.find("mock_hardware");
  if (mock_parameter == info_.hardware_parameters.end()) {
    return true;
  }
  return mock_parameter->second != "false" && mock_parameter->second != "False";
}

void RoboticArmHardware::configure_control_loop_profiler()
{
  const auto & params = info_.hardware_parameters;
  if (const auto it = params.find("timing/enabled"); it != params.end()) {
    profiler_.enabled = it->second == "true" || it->second == "True" || it->second == "1";
  }
  if (!profiler_.enabled) {
    return;
  }
  if (const auto it = params.find("timing/expected_period_ms"); it != params.end()) {
    profiler_.expected_period_ms = std::stod(it->second);
  }
  if (const auto it = params.find("timing/deadline_tolerance"); it != params.end()) {
    profiler_.deadline_tolerance = std::stod(it->second);
  }
  if (const auto it = params.find("timing/window_size"); it != params.end()) {
    profiler_.window_size = static_cast<uint32_t>(std::stoul(it->second));
  }
  if (const auto it = params.find("timing/publish_rate"); it != params.end()) {
    profiler_.publish_rate = std::stod(it->second);
  }

  RCLCPP_INFO(
    rclcpp::get_logger("RoboticArmHardware"),
    "control loop profiler enabled: expected_period=%.1fms deadline_tolerance=%.1f "
    "window=%u publish_rate=%.1fHz",
    profiler_.expected_period_ms,
    profiler_.deadline_tolerance,
    profiler_.window_size,
    profiler_.publish_rate);
}

void RoboticArmHardware::record_control_loop_timing(
  std::chrono::steady_clock::time_point read_start,
  std::chrono::steady_clock::time_point read_end,
  std::chrono::steady_clock::time_point write_start,
  std::chrono::steady_clock::time_point write_end)
{
  std::lock_guard<std::mutex> lock(profiler_mutex_);

  const double read_ms = std::chrono::duration<double, std::milli>(read_end - read_start).count();
  const double write_ms =
    std::chrono::duration<double, std::milli>(write_end - write_start).count();
  const double cycle_ms = std::chrono::duration<double, std::milli>(write_end - read_start).count();

  if (profiler_.first_cycle) {
    profiler_.last_read_start = read_start;
    profiler_.first_cycle = false;
  }

  const double period_ms =
    std::chrono::duration<double, std::milli>(read_start - profiler_.last_read_start).count();
  profiler_.last_read_start = read_start;
  ++profiler_.total_cycles;

  const double deadline_threshold_ms = profiler_.expected_period_ms * profiler_.deadline_tolerance;
  if (period_ms > deadline_threshold_ms) {
    ++profiler_.missed_deadlines;
  }

  profiler_.period_samples_ms.push_back(period_ms);
  profiler_.read_samples_ms.push_back(read_ms);
  profiler_.write_samples_ms.push_back(write_ms);
  profiler_.cycle_samples_ms.push_back(cycle_ms);

  if (profiler_.period_samples_ms.size() > profiler_.window_size) {
    profiler_.period_samples_ms.erase(profiler_.period_samples_ms.begin());
    profiler_.read_samples_ms.erase(profiler_.read_samples_ms.begin());
    profiler_.write_samples_ms.erase(profiler_.write_samples_ms.begin());
    profiler_.cycle_samples_ms.erase(profiler_.cycle_samples_ms.begin());
  }
}

void RoboticArmHardware::publish_control_loop_stats()
{
  if (control_loop_stats_pub_ == nullptr || service_node_ == nullptr) {
    return;
  }

  std::lock_guard<std::mutex> lock(profiler_mutex_);
  if (profiler_.period_samples_ms.empty()) {
    return;
  }

  auto compute_stats = [](const std::vector<double> & samples)
    -> std::tuple<double, double, double, double>
    {
      if (samples.empty()) {
        return {0.0, 0.0, 0.0, 0.0};
      }
      double sum = std::accumulate(samples.begin(), samples.end(), 0.0);
      double mean = sum / static_cast<double>(samples.size());
      double min_val = *std::min_element(samples.begin(), samples.end());
      double max_val = *std::max_element(samples.begin(), samples.end());
      double sq_sum = 0.0;
      for (double v : samples) {
        sq_sum += (v - mean) * (v - mean);
      }
      double std_val = std::sqrt(sq_sum / static_cast<double>(samples.size()));
      return {mean, min_val, max_val, std_val};
    };

  robotic_arm_interfaces::msg::ControlLoopStats msg;
  msg.header.stamp = service_node_->now();
  msg.header.frame_id = "control_loop";
  msg.expected_period_ms = profiler_.expected_period_ms;
  msg.deadline_threshold_ms = profiler_.expected_period_ms * profiler_.deadline_tolerance;
  msg.window_cycles = static_cast<uint32_t>(profiler_.period_samples_ms.size());
  msg.total_cycles = profiler_.total_cycles;
  msg.missed_deadlines = profiler_.missed_deadlines;

  auto [p_mean, p_min, p_max, p_std] = compute_stats(profiler_.period_samples_ms);
  msg.period_mean_ms = p_mean;
  msg.period_min_ms = p_min;
  msg.period_max_ms = p_max;
  msg.period_std_ms = p_std;

  auto [r_mean, r_min, r_max, r_std] = compute_stats(profiler_.read_samples_ms);
  msg.read_mean_ms = r_mean;
  msg.read_min_ms = r_min;
  msg.read_max_ms = r_max;

  auto [w_mean, w_min, w_max, w_std] = compute_stats(profiler_.write_samples_ms);
  msg.write_mean_ms = w_mean;
  msg.write_min_ms = w_min;
  msg.write_max_ms = w_max;

  auto [c_mean, c_min, c_max, c_std] = compute_stats(profiler_.cycle_samples_ms);
  msg.cycle_mean_ms = c_mean;
  msg.cycle_min_ms = c_min;
  msg.cycle_max_ms = c_max;

  const double period_mean = (p_mean > 0.0) ? p_mean : 1.0;
  msg.io_utilization_percent = (r_mean + w_mean) / period_mean * 100.0;
  msg.cycle_utilization_percent = c_mean / period_mean * 100.0;

  control_loop_stats_pub_->publish(msg);
}

bool RoboticArmHardware::configure_motor_bus(std::string & message)
{
  motor_joint_configs_.clear();
  motor_joint_configs_.reserve(info_.joints.size());
  joint_transforms_.clear();
  joint_transforms_.reserve(info_.joints.size());

  const auto hardware_parameters = info_.hardware_parameters;
  const auto dev_sn = hardware_parameters.find("canfd/dev_sn");
  if (dev_sn != hardware_parameters.end()) {
    motor_bus_options_.device_serial_number = dev_sn->second;
  }
  const auto nom_baud = hardware_parameters.find("canfd/nom_baud");
  if (nom_baud != hardware_parameters.end()) {
    motor_bus_options_.nominal_baud_rate = std::stoul(nom_baud->second);
  }
  const auto dat_baud = hardware_parameters.find("canfd/dat_baud");
  if (dat_baud != hardware_parameters.end()) {
    motor_bus_options_.data_baud_rate = std::stoul(dat_baud->second);
  }
  if (const auto it = hardware_parameters.find("safety/max_command_step");
    it != hardware_parameters.end())
  {
    max_command_step_ = std::stod(it->second);
  }
  if (const auto it = hardware_parameters.find("safety/max_command_velocity");
    it != hardware_parameters.end())
  {
    max_command_velocity_ = std::stod(it->second);
  }
  if (const auto it = hardware_parameters.find("safety/require_startup_feedback");
    it != hardware_parameters.end())
  {
    require_startup_feedback_ = it->second == "true" || it->second == "True" ||
      it->second == "1";
  }
  if (const auto it = hardware_parameters.find("canfd/monitor_publish_rate");
    it != hardware_parameters.end())
  {
    can_bus_monitor_publish_rate_ = std::stod(it->second);
  }
  if (const auto it = hardware_parameters.find("gains/min_kp"); it != hardware_parameters.end()) {
    min_gain_kp_ = std::stod(it->second);
  }
  if (const auto it = hardware_parameters.find("gains/max_kp"); it != hardware_parameters.end()) {
    max_gain_kp_ = std::stod(it->second);
  }
  if (const auto it = hardware_parameters.find("gains/min_kd"); it != hardware_parameters.end()) {
    min_gain_kd_ = std::stod(it->second);
  }
  if (const auto it = hardware_parameters.find("gains/max_kd"); it != hardware_parameters.end()) {
    max_gain_kd_ = std::stod(it->second);
  }

  for (const auto & joint : info_.joints) {
    const auto & parameters = joint.parameters;
    motor_driver::MotorJointConfig config;
    config.joint_name = joint.name;

    try {
      config.can_id = static_cast<uint8_t>(std::stoul(parameters.at("can_id"), nullptr, 0));
      config.master_id = static_cast<uint8_t>(std::stoul(parameters.at("mst_id"), nullptr, 0));
      config.motor_type = static_cast<uint8_t>(std::stoul(parameters.at("motor_type"), nullptr, 0));
      config.control_mode = parameters.at("motor_mode");
      config.kp = std::stod(parameters.at("kp"));
      config.kd = std::stod(parameters.at("kd"));
      if (const auto it = parameters.find("default_velocity"); it != parameters.end()) {
        config.default_velocity = std::stod(it->second);
      }
      if (const auto it = parameters.find("default_effort"); it != parameters.end()) {
        config.default_effort = std::stod(it->second);
      }
    } catch (const std::out_of_range &) {
      message = "missing motor parameter for joint " + joint.name;
      return false;
    } catch (const std::exception & exception) {
      message = "invalid motor parameter for joint " + joint.name + ": " + exception.what();
      return false;
    }

    motor_joint_configs_.push_back(config);

    JointTransform transform;
    if (const auto it = parameters.find("position_scale"); it != parameters.end()) {
      transform.position_scale = std::stod(it->second);
    }
    if (const auto it = parameters.find("position_offset"); it != parameters.end()) {
      transform.position_offset = std::stod(it->second);
    }
    if (const auto it = parameters.find("velocity_scale"); it != parameters.end()) {
      transform.velocity_scale = std::stod(it->second);
    } else {
      transform.velocity_scale = transform.position_scale;
    }
    joint_transforms_.push_back(transform);
  }

  if (is_mock_hardware()) {
    motor_bus_ = motor_driver::make_mock_motor_bus(info_.joints.size());
  } else {
    if (!motor_driver::has_u2canfd_support()) {
      message = "u2canfd backend is not available in this build";
      return false;
    }
    motor_bus_ = motor_driver::make_u2canfd_motor_bus();
  }

  if (motor_bus_ == nullptr) {
    message = "failed to create motor bus";
    return false;
  }

  return motor_bus_->configure(motor_bus_options_, motor_joint_configs_, message);
}

bool RoboticArmHardware::configure_gravity_compensation(std::string & message)
{
  gravity_compensation_.joint_enabled.assign(info_.joints.size(), true);
  gravity_compensation_.joint_scale.assign(info_.joints.size(), 1.0);
  gravity_compensation_.joint_sign.assign(info_.joints.size(), 1.0);

  const auto hardware_parameters = info_.hardware_parameters;
  if (const auto it = hardware_parameters.find("gravity_compensation/enabled");
    it != hardware_parameters.end())
  {
    gravity_compensation_.enabled = it->second == "true" || it->second == "True" ||
      it->second == "1";
  }
  if (const auto it = hardware_parameters.find("gravity_compensation/scale");
    it != hardware_parameters.end())
  {
    gravity_compensation_.scale = std::stod(it->second);
  }
  if (const auto it = hardware_parameters.find("gravity_compensation/max_effort");
    it != hardware_parameters.end())
  {
    gravity_compensation_.max_effort = std::stod(it->second);
  }
  if (const auto it = hardware_parameters.find("gravity_compensation/ramp_seconds");
    it != hardware_parameters.end())
  {
    gravity_compensation_ramp_seconds_ = std::max(0.0, std::stod(it->second));
  }

  const auto urdf_path = hardware_parameters.find("gravity_compensation/urdf_path");
  if (urdf_path == hardware_parameters.end() || urdf_path->second.empty()) {
    if (gravity_compensation_.enabled) {
      message = "gravity_compensation/urdf_path is required when gravity compensation is enabled";
      return false;
    }
    return true;
  }

  try {
    motion_model_ = std::make_unique<robotic_arm_motion::PinocchioMotionModel>(urdf_path->second);
  } catch (const std::exception & exception) {
    message = "failed to load Pinocchio model: " + std::string(exception.what());
    return false;
  }

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & parameters = info_.joints[i].parameters;
    if (const auto it = parameters.find("gravity_compensation_enabled"); it != parameters.end()) {
      gravity_compensation_.joint_enabled[i] = it->second == "true" || it->second == "True" ||
        it->second == "1";
    }
    if (const auto it = parameters.find("gravity_compensation_scale"); it != parameters.end()) {
      gravity_compensation_.joint_scale[i] = std::stod(it->second);
    }
    if (const auto it = parameters.find("gravity_compensation_sign"); it != parameters.end()) {
      gravity_compensation_.joint_sign[i] = std::stod(it->second) < 0.0 ? -1.0 : 1.0;
    }
  }

  RCLCPP_INFO(
    rclcpp::get_logger("RoboticArmHardware"),
    "gravity compensation configured: enabled=%s scale=%.3f max_effort=%.3f ramp_seconds=%.3f",
    gravity_compensation_.enabled ? "true" : "false",
    gravity_compensation_.scale,
    gravity_compensation_.max_effort,
    gravity_compensation_ramp_seconds_);
  return true;
}

void RoboticArmHardware::initialize_can_bus_monitor()
{
  std::lock_guard<std::mutex> lock(can_bus_monitor_mutex_);
  can_bus_motor_monitors_.clear();
  can_bus_motor_monitors_.reserve(motor_joint_configs_.size());
  can_bus_command_monitors_.clear();
  consecutive_write_failures_ = 0;
  can_bus_last_publish_time_ = std::chrono::steady_clock::now();

  for (const auto & config : motor_joint_configs_) {
    CanBusMotorMonitor monitor;
    monitor.joint_name = config.joint_name;
    monitor.can_id = config.can_id;
    monitor.control_mode = config.control_mode;
    can_bus_motor_monitors_.push_back(monitor);

    std::string command_type = config.control_mode;
    if (config.control_mode == "mit" || config.control_mode == "position") {
      command_type = "control_mit";
    } else if (config.control_mode == "position_force") {
      command_type = "control_pos_force";
    }
    command_monitor_index(command_type);
  }
  command_monitor_index("read_state");
}

void RoboticArmHardware::start_service_node()
{
  if (service_node_ != nullptr) {
    return;
  }

  service_node_ = std::make_shared<rclcpp::Node>("robotic_arm_hardware_services");
  set_gains_service_ =
    service_node_->create_service<robotic_arm_interfaces::srv::SetMotorGains>(
    "/arm_hardware/set_motor_gains",
    [this](
      const std::shared_ptr<robotic_arm_interfaces::srv::SetMotorGains::Request> request,
      std::shared_ptr<robotic_arm_interfaces::srv::SetMotorGains::Response> response)
    {
      handle_set_motor_gains(request, response);
    });
  get_gains_service_ =
    service_node_->create_service<robotic_arm_interfaces::srv::GetMotorGains>(
    "/arm_hardware/get_motor_gains",
    [this](
      const std::shared_ptr<robotic_arm_interfaces::srv::GetMotorGains::Request> request,
      std::shared_ptr<robotic_arm_interfaces::srv::GetMotorGains::Response> response)
    {
      handle_get_motor_gains(request, response);
    });
  set_gravity_compensation_service_ =
    service_node_->create_service<robotic_arm_interfaces::srv::SetGravityCompensation>(
    "/arm_hardware/set_gravity_compensation",
    [this](
      const std::shared_ptr<robotic_arm_interfaces::srv::SetGravityCompensation::Request> request,
      std::shared_ptr<robotic_arm_interfaces::srv::SetGravityCompensation::Response> response)
    {
      handle_set_gravity_compensation(request, response);
    });
  get_gravity_compensation_service_ =
    service_node_->create_service<robotic_arm_interfaces::srv::GetGravityCompensation>(
    "/arm_hardware/get_gravity_compensation",
    [this](
      const std::shared_ptr<robotic_arm_interfaces::srv::GetGravityCompensation::Request> request,
      std::shared_ptr<robotic_arm_interfaces::srv::GetGravityCompensation::Response> response)
    {
      handle_get_gravity_compensation(request, response);
    });
  can_bus_status_pub_ =
    service_node_->create_publisher<robotic_arm_interfaces::msg::CanBusStatus>(
    "/arm_hardware/canfd_bus_status",
    rclcpp::QoS(10));
  if (can_bus_monitor_publish_rate_ > 0.0) {
    const auto period = std::chrono::duration<double>(1.0 / can_bus_monitor_publish_rate_);
    can_bus_status_timer_ = service_node_->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      [this]() {publish_can_bus_status();});
  }

  if (profiler_.enabled) {
    control_loop_stats_pub_ =
      service_node_->create_publisher<robotic_arm_interfaces::msg::ControlLoopStats>(
      "/arm_hardware/control_loop_stats",
      rclcpp::QoS(10));
    if (profiler_.publish_rate > 0.0) {
      const auto profiler_period = std::chrono::duration<double>(1.0 / profiler_.publish_rate);
      control_loop_stats_timer_ = service_node_->create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(profiler_period),
        [this]() {publish_control_loop_stats();});
    }
  }

  service_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  service_executor_->add_node(service_node_);
  service_thread_ = std::thread([this]() {service_executor_->spin();});
}

void RoboticArmHardware::stop_service_node()
{
  if (service_executor_ != nullptr) {
    service_executor_->cancel();
  }
  if (service_thread_.joinable()) {
    service_thread_.join();
  }
  if (service_executor_ != nullptr && service_node_ != nullptr) {
    service_executor_->remove_node(service_node_);
  }
  set_gains_service_.reset();
  get_gains_service_.reset();
  set_gravity_compensation_service_.reset();
  get_gravity_compensation_service_.reset();
  control_loop_stats_timer_.reset();
  control_loop_stats_pub_.reset();
  can_bus_status_timer_.reset();
  can_bus_status_pub_.reset();
  service_executor_.reset();
  service_node_.reset();
}

void RoboticArmHardware::handle_set_motor_gains(
  const std::shared_ptr<robotic_arm_interfaces::srv::SetMotorGains::Request> request,
  std::shared_ptr<robotic_arm_interfaces::srv::SetMotorGains::Response> response)
{
  const double kp = request->kp;
  const double kd = request->kd;
  if (!std::isfinite(kp) || !std::isfinite(kd)) {
    response->success = false;
    response->message = "kp and kd must be finite";
    return;
  }
  if (kp < min_gain_kp_ || kp > max_gain_kp_ || kd < min_gain_kd_ || kd > max_gain_kd_) {
    response->success = false;
    response->message = "kp or kd is outside allowed range";
    return;
  }

  std::lock_guard<std::mutex> lock(gains_mutex_);
  const size_t index = joint_index_by_name(request->joint_name);
  if (index >= motor_joint_configs_.size()) {
    response->success = false;
    response->message = "unknown joint: " + request->joint_name;
    return;
  }

  // kp/kd 会在下一次 write() 中进入 MIT command。这里仅更新内存参数，
  // 不修改 yaml 文件，避免调试过程中的临时参数覆盖工程配置。
  motor_joint_configs_[index].kp = kp;
  motor_joint_configs_[index].kd = kd;
  response->success = true;
  response->message = "motor gains updated";
  response->applied_kp = kp;
  response->applied_kd = kd;
}

void RoboticArmHardware::handle_get_motor_gains(
  const std::shared_ptr<robotic_arm_interfaces::srv::GetMotorGains::Request> request,
  std::shared_ptr<robotic_arm_interfaces::srv::GetMotorGains::Response> response)
{
  std::lock_guard<std::mutex> lock(gains_mutex_);
  const auto append_joint = [&](size_t index) {
      response->joint_names.push_back(motor_joint_configs_[index].joint_name);
      response->kp.push_back(motor_joint_configs_[index].kp);
      response->kd.push_back(motor_joint_configs_[index].kd);
    };

  if (request->joint_name.empty()) {
    for (size_t i = 0; i < motor_joint_configs_.size(); ++i) {
      append_joint(i);
    }
  } else {
    const size_t index = joint_index_by_name(request->joint_name);
    if (index >= motor_joint_configs_.size()) {
      response->success = false;
      response->message = "unknown joint: " + request->joint_name;
      return;
    }
    append_joint(index);
  }

  response->success = true;
  response->message = "ok";
  response->min_kp = min_gain_kp_;
  response->max_kp = max_gain_kp_;
  response->min_kd = min_gain_kd_;
  response->max_kd = max_gain_kd_;
}

void RoboticArmHardware::handle_set_gravity_compensation(
  const std::shared_ptr<robotic_arm_interfaces::srv::SetGravityCompensation::Request> request,
  std::shared_ptr<robotic_arm_interfaces::srv::SetGravityCompensation::Response> response)
{
  if (!std::isfinite(request->scale) || !std::isfinite(request->max_effort) ||
    !std::isfinite(request->joint_scale) || !std::isfinite(request->joint_sign))
  {
    response->success = false;
    response->message = "gravity compensation values must be finite";
    return;
  }
  if (request->scale < 0.0 || request->scale > 1.5) {
    response->success = false;
    response->message = "scale must be within 0.0~1.5";
    return;
  }
  if (request->max_effort < 0.0 || request->max_effort > 8.0) {
    response->success = false;
    response->message = "max_effort must be within 0.0~8.0";
    return;
  }
  if (request->joint_scale < 0.0 || request->joint_scale > 2.0) {
    response->success = false;
    response->message = "joint_scale must be within 0.0~2.0";
    return;
  }

  const size_t index = request->joint_name.empty() ?
    motor_joint_configs_.size() : joint_index_by_name(request->joint_name);
  if (!request->joint_name.empty() && index >= motor_joint_configs_.size()) {
    response->success = false;
    response->message = "unknown joint: " + request->joint_name;
    return;
  }

  std::lock_guard<std::mutex> lock(gravity_compensation_mutex_);
  gravity_compensation_.enabled = request->enabled;
  gravity_compensation_.scale = request->scale;
  gravity_compensation_.max_effort = request->max_effort;
  if (index < motor_joint_configs_.size()) {
    gravity_compensation_.joint_enabled[index] = request->joint_enabled;
    gravity_compensation_.joint_scale[index] = request->joint_scale;
    gravity_compensation_.joint_sign[index] = request->joint_sign < 0.0 ? -1.0 : 1.0;
    response->applied_joint_enabled = gravity_compensation_.joint_enabled[index];
    response->applied_joint_scale = gravity_compensation_.joint_scale[index];
    response->applied_joint_sign = gravity_compensation_.joint_sign[index];
  }

  response->success = true;
  response->message = "gravity compensation updated";
  response->applied_enabled = gravity_compensation_.enabled;
  response->applied_scale = gravity_compensation_.scale;
  response->applied_max_effort = gravity_compensation_.max_effort;
}

void RoboticArmHardware::handle_get_gravity_compensation(
  const std::shared_ptr<robotic_arm_interfaces::srv::GetGravityCompensation::Request> request,
  std::shared_ptr<robotic_arm_interfaces::srv::GetGravityCompensation::Response> response)
{
  std::lock_guard<std::mutex> lock(gravity_compensation_mutex_);
  const auto append_joint = [&](size_t index) {
      response->joint_names.push_back(motor_joint_configs_[index].joint_name);
      response->joint_enabled.push_back(gravity_compensation_.joint_enabled[index]);
      response->joint_scale.push_back(gravity_compensation_.joint_scale[index]);
      response->joint_sign.push_back(gravity_compensation_.joint_sign[index]);
    };

  if (request->joint_name.empty()) {
    for (size_t i = 0; i < motor_joint_configs_.size(); ++i) {
      append_joint(i);
    }
  } else {
    const size_t index = joint_index_by_name(request->joint_name);
    if (index >= motor_joint_configs_.size()) {
      response->success = false;
      response->message = "unknown joint: " + request->joint_name;
      return;
    }
    append_joint(index);
  }

  response->success = true;
  response->message = "ok";
  response->enabled = gravity_compensation_.enabled;
  response->scale = gravity_compensation_.scale;
  response->max_effort = gravity_compensation_.max_effort;
}

size_t RoboticArmHardware::joint_index_by_name(const std::string & joint_name) const
{
  for (size_t i = 0; i < motor_joint_configs_.size(); ++i) {
    if (motor_joint_configs_[i].joint_name == joint_name) {
      return i;
    }
  }
  return motor_joint_configs_.size();
}

bool RoboticArmHardware::read_joint_state(size_t index, std::string & message)
{
  motor_driver::MotorState state;
  if (!motor_bus_->read_state(motor_joint_configs_[index].can_id, state, message)) {
    return false;
  }

  hw_positions_[index] = to_joint_position(index, state.position);
  hw_velocities_[index] = to_joint_velocity(index, state.velocity);
  hw_efforts_[index] = state.effort;
  record_can_bus_rx(index, state.rx_count);
  return true;
}

void RoboticArmHardware::record_can_bus_tx(size_t index, bool success)
{
  if (index >= motor_joint_configs_.size()) {
    return;
  }

  std::lock_guard<std::mutex> lock(can_bus_monitor_mutex_);
  if (index < can_bus_motor_monitors_.size()) {
    ++can_bus_motor_monitors_[index].tx_count;
    if (!success) {
      ++can_bus_motor_monitors_[index].write_fail_count;
      ++can_bus_motor_monitors_[index].consecutive_write_failures;
    } else {
      can_bus_motor_monitors_[index].consecutive_write_failures = 0;
    }
  }
  if (success) {
    consecutive_write_failures_ = 0;
  } else {
    ++consecutive_write_failures_;
  }

  const auto & mode = motor_joint_configs_[index].control_mode;
  std::string command_type = mode;
  if (mode == "mit" || mode == "position") {
    command_type = "control_mit";
  } else if (mode == "position_force") {
    command_type = "control_pos_force";
  }
  auto & command_monitor = can_bus_command_monitors_[command_monitor_index(command_type)];
  ++command_monitor.tx_count;
  if (!success) {
    ++command_monitor.fail_count;
  }
}

void RoboticArmHardware::record_can_bus_rx(size_t index, uint64_t rx_count)
{
  std::lock_guard<std::mutex> lock(can_bus_monitor_mutex_);
  if (index >= can_bus_motor_monitors_.size()) {
    return;
  }
  auto & monitor = can_bus_motor_monitors_[index];
  const uint64_t previous_rx_count = monitor.rx_count;
  if (rx_count <= monitor.rx_count) {
    return;
  }
  monitor.rx_count = rx_count;
  monitor.has_rx = true;
  monitor.last_rx_time = std::chrono::steady_clock::now();

  auto & command_monitor = can_bus_command_monitors_[command_monitor_index("read_state")];
  command_monitor.tx_count += static_cast<uint32_t>(rx_count - previous_rx_count);
}

void RoboticArmHardware::publish_can_bus_status()
{
  if (can_bus_status_pub_ == nullptr || service_node_ == nullptr) {
    return;
  }

  robotic_arm_interfaces::msg::CanBusStatus status;
  const auto now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(can_bus_monitor_mutex_);
    const double window_seconds =
      std::chrono::duration<double>(now - can_bus_last_publish_time_).count();
    const double safe_window = window_seconds > 1e-6 ? window_seconds : 1.0;
    can_bus_last_publish_time_ = now;

    status.header.stamp = service_node_->now();
    status.header.frame_id = "u2canfd";
    status.window_seconds = window_seconds;
    status.consecutive_write_failures = consecutive_write_failures_;

    uint32_t total_tx_delta = 0;
    uint32_t total_rx_delta = 0;
    uint32_t total_fail_delta = 0;

    status.motors.reserve(can_bus_motor_monitors_.size());
    for (auto & monitor : can_bus_motor_monitors_) {
      const uint32_t tx_delta = monitor.tx_count - monitor.last_tx_count;
      const uint32_t rx_delta = monitor.rx_count - monitor.last_rx_count;
      const uint32_t fail_delta = monitor.write_fail_count - monitor.last_write_fail_count;
      monitor.last_tx_count = monitor.tx_count;
      monitor.last_rx_count = monitor.rx_count;
      monitor.last_write_fail_count = monitor.write_fail_count;
      total_tx_delta += tx_delta;
      total_rx_delta += rx_delta;
      total_fail_delta += fail_delta;

      robotic_arm_interfaces::msg::CanBusMotorStat motor;
      motor.joint_name = monitor.joint_name;
      motor.can_id = monitor.can_id;
      motor.control_mode = monitor.control_mode;
      motor.tx_count = monitor.tx_count;
      motor.tx_hz = static_cast<double>(tx_delta) / safe_window;
      motor.rx_count = monitor.rx_count;
      motor.rx_hz = static_cast<double>(rx_delta) / safe_window;
      motor.write_fail_count = monitor.write_fail_count;
      motor.write_fail_hz = static_cast<double>(fail_delta) / safe_window;
      motor.consecutive_write_failures = monitor.consecutive_write_failures;
      motor.last_rx_age_ms = monitor.has_rx ?
        std::chrono::duration<double, std::milli>(now - monitor.last_rx_time).count() : -1.0;
      status.motors.push_back(motor);
    }

    status.commands.reserve(can_bus_command_monitors_.size());
    for (auto & monitor : can_bus_command_monitors_) {
      const uint32_t tx_delta = monitor.tx_count - monitor.last_tx_count;
      const uint32_t fail_delta = monitor.fail_count - monitor.last_fail_count;
      monitor.last_tx_count = monitor.tx_count;
      monitor.last_fail_count = monitor.fail_count;

      robotic_arm_interfaces::msg::CanBusCommandStat command;
      command.command_type = monitor.command_type;
      command.tx_count = monitor.tx_count;
      command.tx_hz = static_cast<double>(tx_delta) / safe_window;
      command.fail_count = monitor.fail_count;
      command.fail_hz = static_cast<double>(fail_delta) / safe_window;
      status.commands.push_back(command);
    }

    status.total_tx_count = 0;
    status.total_rx_count = 0;
    status.total_write_fail_count = 0;
    for (const auto & monitor : can_bus_motor_monitors_) {
      status.total_tx_count += monitor.tx_count;
      status.total_rx_count += monitor.rx_count;
      status.total_write_fail_count += monitor.write_fail_count;
    }
    status.total_tx_hz = static_cast<double>(total_tx_delta) / safe_window;
    status.total_rx_hz = static_cast<double>(total_rx_delta) / safe_window;
    status.total_write_fail_hz = static_cast<double>(total_fail_delta) / safe_window;
  }

  can_bus_status_pub_->publish(status);
}

size_t RoboticArmHardware::command_monitor_index(const std::string & command_type)
{
  for (size_t i = 0; i < can_bus_command_monitors_.size(); ++i) {
    if (can_bus_command_monitors_[i].command_type == command_type) {
      return i;
    }
  }
  CanBusCommandMonitor monitor;
  monitor.command_type = command_type;
  can_bus_command_monitors_.push_back(monitor);
  return can_bus_command_monitors_.size() - 1;
}

double RoboticArmHardware::initial_position_for_joint(
  const hardware_interface::ComponentInfo & joint) const
{
  for (const auto & interface : joint.state_interfaces) {
    if (interface.name == hardware_interface::HW_IF_POSITION &&
      !interface.initial_value.empty())
    {
      return std::stod(interface.initial_value);
    }
  }

  return 0.0;
}

double RoboticArmHardware::command_or_state(double command, double state)
{
  if (std::isfinite(command)) {
    return command;
  }
  return state;
}

double RoboticArmHardware::clamp(double value, double lower, double upper)
{
  return std::min(std::max(value, lower), upper);
}

RoboticArmHardware::JointLimit RoboticArmHardware::position_limit_for_joint(
  const hardware_interface::ComponentInfo & joint) const
{
  JointLimit limit;
  for (const auto & interface : joint.command_interfaces) {
    if (interface.name != hardware_interface::HW_IF_POSITION) {
      continue;
    }
    if (interface.min.empty() || interface.max.empty()) {
      return limit;
    }
    limit.min_position = std::stod(interface.min);
    limit.max_position = std::stod(interface.max);
    limit.has_position_limit = true;
    return limit;
  }
  return limit;
}

double RoboticArmHardware::apply_position_safety(
  size_t index, double target_position, double period_seconds)
{
  double safe_target = target_position;
  const auto & limit = joint_limits_[index];
  if (limit.has_position_limit) {
    safe_target = clamp(safe_target, limit.min_position, limit.max_position);
  }

  if (!std::isfinite(safe_position_commands_[index])) {
    safe_position_commands_[index] = hw_positions_[index];
  }

  // 真机启动后，command 会先等于当前反馈值。这里继续限制每个周期的最大变化，
  // 防止上层目标突然跳变时，把过大的 MIT position command 直接发给电机。
  double max_step = max_command_step_;
  if (period_seconds > 0.0 && max_command_velocity_ > 0.0) {
    max_step = std::min(max_step, max_command_velocity_ * period_seconds);
  }
  if (max_step <= 0.0) {
    safe_position_commands_[index] = safe_target;
    return safe_target;
  }

  const double previous = safe_position_commands_[index];
  safe_position_commands_[index] =
    previous + clamp(safe_target - previous, -max_step, max_step);
  return safe_position_commands_[index];
}

double RoboticArmHardware::to_joint_position(size_t index, double raw_position) const
{
  const auto & transform = joint_transforms_[index];
  return raw_position * transform.position_scale + transform.position_offset;
}

double RoboticArmHardware::to_joint_velocity(size_t index, double raw_velocity) const
{
  return raw_velocity * joint_transforms_[index].velocity_scale;
}

double RoboticArmHardware::to_raw_position(size_t index, double joint_position) const
{
  const auto & transform = joint_transforms_[index];
  if (std::fabs(transform.position_scale) < 1e-9) {
    return joint_position;
  }
  return (joint_position - transform.position_offset) / transform.position_scale;
}

double RoboticArmHardware::to_raw_velocity(size_t index, double joint_velocity) const
{
  const auto scale = joint_transforms_[index].velocity_scale;
  if (std::fabs(scale) < 1e-9) {
    return joint_velocity;
  }
  return joint_velocity / scale;
}

std::vector<double> RoboticArmHardware::compute_gravity_compensation(double output_scale)
{
  std::vector<double> efforts(info_.joints.size(), 0.0);
  GravityCompensationConfig config;
  {
    std::lock_guard<std::mutex> lock(gravity_compensation_mutex_);
    config = gravity_compensation_;
  }

  if (!config.enabled || motion_model_ == nullptr || config.scale == 0.0 || output_scale == 0.0) {
    return efforts;
  }

  std::vector<std::string> joint_names;
  std::vector<double> joint_positions;
  joint_names.reserve(info_.joints.size());
  joint_positions.reserve(info_.joints.size());
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    joint_names.push_back(info_.joints[i].name);
    joint_positions.push_back(hw_positions_[i]);
  }

  std::vector<double> model_efforts;
  try {
    model_efforts = motion_model_->gravity_torques_by_name(joint_names, joint_positions);
  } catch (const std::exception & exception) {
    if (debug_write_counter_ % 500 == 0) {
      RCLCPP_WARN(
        rclcpp::get_logger("RoboticArmHardware"),
        "gravity compensation failed: %s",
        exception.what());
    }
    return efforts;
  }

  for (size_t i = 0; i < efforts.size() && i < model_efforts.size(); ++i) {
    if (!config.joint_enabled[i]) {
      continue;
    }
    double effort = model_efforts[i] * config.scale * output_scale *
      config.joint_scale[i] * config.joint_sign[i];
    if (config.max_effort > 0.0) {
      effort = clamp(effort, -config.max_effort, config.max_effort);
    }
    efforts[i] = effort;
  }

  return efforts;
}

double RoboticArmHardware::gravity_compensation_ramp_scale(const rclcpp::Time & time)
{
  if (is_mock_hardware() || gravity_compensation_ramp_seconds_ <= 0.0) {
    return 1.0;
  }
  if (!gravity_compensation_ramp_started_) {
    gravity_compensation_ramp_start_time_ = time;
    gravity_compensation_ramp_started_ = true;
    return 0.0;
  }

  const double elapsed =
    (time - gravity_compensation_ramp_start_time_).seconds();
  if (!std::isfinite(elapsed) || elapsed <= 0.0) {
    return 0.0;
  }
  return clamp(elapsed / gravity_compensation_ramp_seconds_, 0.0, 1.0);
}

}  // namespace robotic_arm_hardware

PLUGINLIB_EXPORT_CLASS(
  robotic_arm_hardware::RoboticArmHardware,
  hardware_interface::SystemInterface)
