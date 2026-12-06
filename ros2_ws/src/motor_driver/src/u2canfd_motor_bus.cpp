#include <motor_driver/motor_driver.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <usb_canfd_driver/damiao.h>

namespace motor_driver
{
namespace
{

using namespace std::chrono_literals;

constexpr auto kCommandPause = 2ms;
constexpr auto kRefreshPause = 10ms;

std::optional<damiao::Control_Mode> parse_control_mode(const std::string & mode)
{
  if (mode == "mit" || mode == "position") {
    return damiao::MIT_MODE;
  }
  if (mode == "position_velocity") {
    return damiao::POS_VEL_MODE;
  }
  if (mode == "velocity") {
    return damiao::VEL_MODE;
  }
  if (mode == "position_force") {
    return damiao::POS_FORCE_MODE;
  }
  return std::nullopt;
}

std::optional<damiao::Control_Mode_Code> parse_control_mode_code(const std::string & mode)
{
  if (mode == "mit" || mode == "position") {
    return damiao::MIT;
  }
  if (mode == "position_velocity") {
    return damiao::POS_VEL;
  }
  if (mode == "velocity") {
    return damiao::VEL;
  }
  if (mode == "position_force") {
    return damiao::POS_FORCE;
  }
  return std::nullopt;
}

std::optional<damiao::DM_Motor_Type> parse_motor_type(uint8_t motor_type)
{
  if (motor_type >= static_cast<uint8_t>(damiao::Num_Of_Motor)) {
    return std::nullopt;
  }
  return static_cast<damiao::DM_Motor_Type>(motor_type);
}

class U2CanFdMotorBus : public MotorBus
{
public:
  bool configure(
    const MotorBusOptions & options,
    const std::vector<MotorJointConfig> & joints,
    std::string & message) override
  {
    if (joints.empty()) {
      message = "no motor joints configured";
      return false;
    }

    options_ = options;
    const auto resolved_serial = resolve_u2canfd_serial(options.device_serial_number, message);
    if (!resolved_serial.has_value()) {
      return false;
    }
    options_.device_serial_number = resolved_serial.value();

    joints_ = joints;
    damiao_actuators_.clear();
    defaults_.clear();
    feedback_id_to_can_id_.clear();

    for (const auto & joint : joints_) {
      const auto motor_type = parse_motor_type(joint.motor_type);
      if (!motor_type.has_value()) {
        message = "unsupported motor type for joint " + joint.joint_name;
        return false;
      }

      const auto control_mode = parse_control_mode(joint.control_mode);
      if (!control_mode.has_value()) {
        message = "unsupported control mode for joint " + joint.joint_name;
        return false;
      }

      damiao_actuators_.push_back(damiao::DmActData{
        motor_type.value(),
        control_mode.value(),
        joint.can_id,
        joint.master_id});

      defaults_.emplace(
        joint.can_id,
        MotorCommand{0.0, joint.default_velocity, joint.default_effort, joint.kp, joint.kd});
      feedback_id_to_can_id_.emplace(joint.can_id, joint.can_id);
      feedback_id_to_can_id_.emplace(joint.master_id, joint.can_id);
    }

    message = "u2canfd motor bus configured";
    return true;
  }

  bool open(std::string & message) override
  {
    control_ = std::make_unique<damiao::Motor_Control>(
      options_.nominal_baud_rate,
      options_.data_baud_rate,
      options_.device_serial_number,
      &damiao_actuators_);

    if (control_ == nullptr || control_->getUSBHw() == nullptr ||
      control_->getUSBHw()->getDeviceHandle() == nullptr)
    {
      control_.reset();
      message = "u2canfd open failed";
      return false;
    }
    control_->getUSBHw()->setFrameCallback(
      [this](can_value_type & value) {
        this->handle_can_frame(value);
      });

    opened_ = true;
    message = "u2canfd motor bus opened";
    return true;
  }

  bool activate(std::string & message) override
  {
    if (!opened_ || control_ == nullptr) {
      message = "u2canfd motor bus is not open";
      return false;
    }

    for (const auto & joint : joints_) {
      auto motor = control_->getMotor(joint.can_id);
      if (motor == nullptr) {
        message = "motor not registered for joint " + joint.joint_name;
        return false;
      }

      const auto desired_mode = parse_control_mode(joint.control_mode);
      const auto desired_mode_code = parse_control_mode_code(joint.control_mode);
      if (!desired_mode.has_value() || !desired_mode_code.has_value()) {
        message = "unsupported control mode for joint " + joint.joint_name;
        return false;
      }

      control_->switchControlMode(*motor, desired_mode_code.value());
      std::this_thread::sleep_for(kRefreshPause);
      control_->read_motor_param(*motor, 10);
      std::this_thread::sleep_for(kRefreshPause);

      if (motor->GetMotorMode() != desired_mode.value()) {
        message =
          "motor mode mismatch for joint " + joint.joint_name +
          ", expected=" + joint.control_mode;
        return false;
      }
    }

    refresh_all_states();
    std::this_thread::sleep_for(kRefreshPause);
    control_->enable_all();
    std::this_thread::sleep_for(kRefreshPause);
    refresh_all_states();
    std::this_thread::sleep_for(kRefreshPause);

    message = "u2canfd motor bus activated";
    return true;
  }

  bool deactivate(std::string & message) override
  {
    if (!opened_ || control_ == nullptr) {
      message = "u2canfd motor bus is not open";
      return false;
    }

    std::lock_guard<std::mutex> lock(control_mutex_);
    control_->disable_all();
    message = "u2canfd motor bus deactivated";
    return true;
  }

  void close() override
  {
    opened_ = false;
    control_.reset();
  }

  bool read_state(uint8_t can_id, MotorState & state, std::string & message) override
  {
    if (!opened_ || control_ == nullptr) {
      message = "u2canfd motor bus is not open";
      return false;
    }

    auto motor = control_->getMotor(can_id);
    if (motor == nullptr) {
      message = "invalid motor id";
      return false;
    }

    const auto cached_it = cached_states_.find(can_id);
    if (cached_it == cached_states_.end()) {
      message = "state has not been received yet";
      return false;
    }

    state = cached_it->second.state;
    message = "state read";
    return true;
  }

  bool write_command(
    uint8_t can_id,
    const MotorCommand & command,
    std::string & message) override
  {
    if (!opened_ || control_ == nullptr) {
      message = "u2canfd motor bus is not open";
      return false;
    }

    const auto joint_it = std::find_if(
      joints_.begin(),
      joints_.end(),
      [can_id](const MotorJointConfig & joint) {
        return joint.can_id == can_id;
      });
    if (joint_it == joints_.end()) {
      message = "invalid motor id";
      return false;
    }

    auto motor = control_->getMotor(can_id);
    if (motor == nullptr) {
      message = "motor not registered";
      return false;
    }

    MotorCommand merged = command;
    const auto defaults_it = defaults_.find(can_id);
    if (defaults_it != defaults_.end()) {
      if (merged.kp == 0.0) {
        merged.kp = defaults_it->second.kp;
      }
      if (merged.kd == 0.0) {
        merged.kd = defaults_it->second.kd;
      }
    }

    std::lock_guard<std::mutex> lock(control_mutex_);

    if (joint_it->control_mode == "mit" || joint_it->control_mode == "position") {
      control_->control_mit(
        *motor,
        static_cast<float>(merged.kp),
        static_cast<float>(merged.kd),
        static_cast<float>(merged.position),
        static_cast<float>(merged.velocity),
        static_cast<float>(merged.effort));
      cached_states_[can_id] = read_cached_motor_state(*motor);
      message = "mit command sent";
      return true;
    }

    if (joint_it->control_mode == "position_velocity") {
      control_->control_pos_vel(
        *motor,
        static_cast<float>(merged.position),
        static_cast<float>(merged.velocity));
      cached_states_[can_id] = read_cached_motor_state(*motor);
      message = "position_velocity command sent";
      return true;
    }

    if (joint_it->control_mode == "velocity") {
      control_->control_vel(*motor, static_cast<float>(merged.velocity));
      cached_states_[can_id] = read_cached_motor_state(*motor);
      message = "velocity command sent";
      return true;
    }

    if (joint_it->control_mode == "position_force") {
      if (merged.velocity == 0.0 && defaults_it != defaults_.end()) {
        merged.velocity = defaults_it->second.velocity;
      }
      if (merged.effort == 0.0 && defaults_it != defaults_.end()) {
        merged.effort = defaults_it->second.effort;
      }
      const auto velocity = static_cast<uint16_t>(std::clamp(
        merged.velocity, 0.0, static_cast<double>(std::numeric_limits<uint16_t>::max())));
      const auto effort = static_cast<uint16_t>(std::clamp(
        merged.effort, 0.0, static_cast<double>(std::numeric_limits<uint16_t>::max())));
      control_->control_pos_force(
        *motor,
        static_cast<float>(merged.position),
        velocity,
        effort);
      cached_states_[can_id] = read_cached_motor_state(*motor);
      message = "position_force command sent";
      return true;
    }

    message = "unsupported control mode";
    return false;
  }

private:
  struct CachedMotorState
  {
    MotorState state;
    std::chrono::steady_clock::time_point stamp;
  };

  CachedMotorState read_cached_motor_state(const damiao::Motor & motor)
  {
    CachedMotorState cached;
    cached.state.position = motor.Get_Position();
    cached.state.velocity = motor.Get_Velocity();
    cached.state.effort = motor.Get_tau();
    {
      std::lock_guard<std::mutex> lock(rx_mutex_);
      const auto rx_it = rx_counts_.find(motor.GetCanId());
      if (rx_it != rx_counts_.end()) {
        cached.state.rx_count = rx_it->second;
      }
    }
    cached.state.online = true;
    cached.stamp = std::chrono::steady_clock::now();
    return cached;
  }

  void handle_can_frame(can_value_type & value)
  {
    if (control_ == nullptr) {
      return;
    }

    control_->canframeCallback(value);
    const auto feedback_it = feedback_id_to_can_id_.find(value.head.id);
    if (feedback_it == feedback_id_to_can_id_.end()) {
      return;
    }
    std::lock_guard<std::mutex> lock(rx_mutex_);
    ++rx_counts_[feedback_it->second];
  }

  void refresh_all_states()
  {
    if (control_ == nullptr) {
      return;
    }

    for (const auto & joint : joints_) {
      auto motor = control_->getMotor(joint.can_id);
      if (motor == nullptr) {
        continue;
      }
      std::lock_guard<std::mutex> lock(control_mutex_);
      control_->refresh_motor_status(*motor);
      cached_states_[joint.can_id] = read_cached_motor_state(*motor);
      std::this_thread::sleep_for(kCommandPause);
    }
  }

  MotorBusOptions options_;
  std::vector<MotorJointConfig> joints_;
  std::vector<damiao::DmActData> damiao_actuators_;
  std::unordered_map<uint8_t, MotorCommand> defaults_;
  std::unordered_map<uint8_t, CachedMotorState> cached_states_;
  std::unordered_map<uint16_t, uint8_t> feedback_id_to_can_id_;
  std::map<uint16_t, uint64_t> rx_counts_;
  std::unique_ptr<damiao::Motor_Control> control_;
  std::mutex control_mutex_;
  std::mutex rx_mutex_;
  bool opened_{false};
};

}  // namespace

bool has_u2canfd_support()
{
  return true;
}

std::unique_ptr<MotorBus> make_u2canfd_motor_bus()
{
  return std::make_unique<U2CanFdMotorBus>();
}

}  // namespace motor_driver
