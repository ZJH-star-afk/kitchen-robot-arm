#include <motor_driver/motor_driver.hpp>

namespace motor_driver
{

MockMotorBus::MockMotorBus(size_t motor_count)
: states_(motor_count)
{
}

bool MockMotorBus::configure(
  const MotorBusOptions &,
  const std::vector<MotorJointConfig> & joints,
  std::string & message)
{
  if (!joints.empty()) {
    states_.assign(joints.size(), MotorState{});
  }
  message = "mock motor bus configured";
  return true;
}

bool MockMotorBus::open(std::string & message)
{
  opened_ = true;
  for (auto & state : states_) {
    state.online = true;
  }
  message = "mock motor bus opened";
  return true;
}

bool MockMotorBus::activate(std::string & message)
{
  if (!opened_) {
    message = "mock motor bus is not open";
    return false;
  }

  message = "mock motor bus activated";
  return true;
}

bool MockMotorBus::deactivate(std::string & message)
{
  if (!opened_) {
    message = "mock motor bus is not open";
    return false;
  }

  message = "mock motor bus deactivated";
  return true;
}

void MockMotorBus::close()
{
  opened_ = false;
  for (auto & state : states_) {
    state.online = false;
  }
}

bool MockMotorBus::read_state(uint8_t can_id, MotorState & state, std::string & message)
{
  if (!opened_) {
    message = "mock motor bus is not open";
    return false;
  }
  if (!is_valid_id(can_id)) {
    message = "invalid motor id";
    return false;
  }

  state = states_[can_id - 1];
  message = "state read";
  return true;
}

bool MockMotorBus::write_command(
  uint8_t can_id,
  const MotorCommand & command,
  std::string & message)
{
  if (!opened_) {
    message = "mock motor bus is not open";
    return false;
  }
  if (!is_valid_id(can_id)) {
    message = "invalid motor id";
    return false;
  }

  auto & state = states_[can_id - 1];
  state.position = command.position;
  state.velocity = command.velocity;
  state.effort = command.effort;
  state.online = true;
  message = "command written";
  return true;
}

bool MockMotorBus::is_valid_id(uint8_t can_id) const
{
  return can_id > 0 && can_id <= states_.size();
}

std::unique_ptr<MotorBus> make_mock_motor_bus(size_t motor_count)
{
  return std::make_unique<MockMotorBus>(motor_count);
}

#ifndef MOTOR_DRIVER_HAS_U2CANFD
bool has_u2canfd_support()
{
  return false;
}

std::unique_ptr<MotorBus> make_u2canfd_motor_bus()
{
  return nullptr;
}
#endif

}  // namespace motor_driver
