#include <motor_driver/damiao_protocol.hpp>

#include <algorithm>
#include <cstring>
#include <limits>

namespace motor_driver
{
namespace
{

constexpr std::array<DamiaoLimit, 15> kDamiaoLimits{{
  {12.566F, 50.0F, 5.0F},
  {12.5F, 30.0F, 10.0F},
  {12.5F, 50.0F, 10.0F},
  {12.5F, 10.0F, 28.0F},
  {12.5F, 20.0F, 28.0F},
  {12.5F, 45.0F, 12.0F},
  {12.566F, 20.0F, 120.0F},
  {12.5F, 45.0F, 20.0F},
  {12.5F, 45.0F, 54.0F},
  {12.5F, 25.0F, 200.0F},
  {12.5F, 20.0F, 200.0F},
  {12.5F, 280.0F, 1.0F},
  {12.5F, 45.0F, 10.0F},
  {12.5F, 2000.0F, 2.0F},
  {12.5F, 45.0F, 10.0F},
}};

CanFrame pack_control_command(uint16_t can_id, DamiaoControlMode mode, uint8_t command)
{
  return CanFrame{
    static_cast<uint32_t>(can_id + static_cast<uint16_t>(mode)),
    {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, command}};
}

}  // namespace

DamiaoLimit DamiaoProtocol::limit_for(DamiaoMotorType motor_type)
{
  const auto index = static_cast<size_t>(motor_type);
  if (index >= kDamiaoLimits.size()) {
    return kDamiaoLimits[static_cast<size_t>(DamiaoMotorType::kDm4310)];
  }
  return kDamiaoLimits[index];
}

CanFrame DamiaoProtocol::pack_enable(uint16_t can_id, DamiaoControlMode mode)
{
  return pack_control_command(can_id, mode, 0xfc);
}

CanFrame DamiaoProtocol::pack_disable(uint16_t can_id, DamiaoControlMode mode)
{
  return pack_control_command(can_id, mode, 0xfd);
}

CanFrame DamiaoProtocol::pack_set_zero(uint16_t can_id, DamiaoControlMode mode)
{
  return pack_control_command(can_id, mode, 0xfe);
}

CanFrame DamiaoProtocol::pack_refresh_status(uint16_t can_id)
{
  return CanFrame{0x7ff, {
      static_cast<uint8_t>(can_id & 0xff),
      static_cast<uint8_t>((can_id >> 8) & 0xff),
      0xcc,
      0x00}};
}

CanFrame DamiaoProtocol::pack_read_register(uint16_t can_id, DamiaoRegister reg)
{
  return CanFrame{0x7ff, {
      static_cast<uint8_t>(can_id & 0xff),
      static_cast<uint8_t>((can_id >> 8) & 0xff),
      0x33,
      static_cast<uint8_t>(reg),
      0x00,
      0x00,
      0x00,
      0x00}};
}

CanFrame DamiaoProtocol::pack_write_register_u32(
  uint16_t can_id,
  DamiaoRegister reg,
  uint32_t value)
{
  return CanFrame{0x7ff, {
      static_cast<uint8_t>(can_id & 0xff),
      static_cast<uint8_t>((can_id >> 8) & 0xff),
      0x55,
      static_cast<uint8_t>(reg),
      static_cast<uint8_t>(value & 0xff),
      static_cast<uint8_t>((value >> 8) & 0xff),
      static_cast<uint8_t>((value >> 16) & 0xff),
      static_cast<uint8_t>((value >> 24) & 0xff)}};
}

CanFrame DamiaoProtocol::pack_mit_command(
  const DamiaoMotorConfig & motor,
  const MotorCommand & command)
{
  const auto limit = limit_for(motor.motor_type);
  const auto kp = float_to_uint(static_cast<float>(command.kp), 0.0F, 500.0F, 12);
  const auto kd = float_to_uint(static_cast<float>(command.kd), 0.0F, 5.0F, 12);
  const auto position = float_to_uint(
    static_cast<float>(command.position), -limit.position_max, limit.position_max, 16);
  const auto velocity = float_to_uint(
    static_cast<float>(command.velocity), -limit.velocity_max, limit.velocity_max, 12);
  const auto effort = float_to_uint(
    static_cast<float>(command.effort), -limit.effort_max, limit.effort_max, 12);

  return CanFrame{command_id(motor.can_id, DamiaoControlMode::kMit), {
      static_cast<uint8_t>((position >> 8) & 0xff),
      static_cast<uint8_t>(position & 0xff),
      static_cast<uint8_t>((velocity >> 4) & 0xff),
      static_cast<uint8_t>(((velocity & 0x0f) << 4) | ((kp >> 8) & 0x0f)),
      static_cast<uint8_t>(kp & 0xff),
      static_cast<uint8_t>((kd >> 4) & 0xff),
      static_cast<uint8_t>(((kd & 0x0f) << 4) | ((effort >> 8) & 0x0f)),
      static_cast<uint8_t>(effort & 0xff)}};
}

CanFrame DamiaoProtocol::pack_position_velocity_command(
  const DamiaoMotorConfig & motor,
  const MotorCommand & command)
{
  const auto position = float_to_little_endian(static_cast<float>(command.position));
  const auto velocity = float_to_little_endian(static_cast<float>(command.velocity));

  return CanFrame{command_id(motor.can_id, DamiaoControlMode::kPositionVelocity), {
      position[0], position[1], position[2], position[3],
      velocity[0], velocity[1], velocity[2], velocity[3]}};
}

CanFrame DamiaoProtocol::pack_velocity_command(
  const DamiaoMotorConfig & motor,
  const MotorCommand & command)
{
  const auto velocity = float_to_little_endian(static_cast<float>(command.velocity));

  return CanFrame{command_id(motor.can_id, DamiaoControlMode::kVelocity), {
      velocity[0], velocity[1], velocity[2], velocity[3]}};
}

CanFrame DamiaoProtocol::pack_position_force_command(
  const DamiaoMotorConfig & motor,
  const MotorCommand & command)
{
  const auto position = float_to_little_endian(static_cast<float>(command.position));
  const auto velocity = static_cast<uint16_t>(
    std::clamp(command.velocity, 0.0, static_cast<double>(std::numeric_limits<uint16_t>::max())));
  const auto effort = static_cast<uint16_t>(
    std::clamp(command.effort, 0.0, static_cast<double>(std::numeric_limits<uint16_t>::max())));

  return CanFrame{command_id(motor.can_id, DamiaoControlMode::kPositionForce), {
      position[0],
      position[1],
      position[2],
      position[3],
      static_cast<uint8_t>(velocity & 0xff),
      static_cast<uint8_t>((velocity >> 8) & 0xff),
      static_cast<uint8_t>(effort & 0xff),
      static_cast<uint8_t>((effort >> 8) & 0xff)}};
}

std::optional<MotorState> DamiaoProtocol::unpack_feedback(
  const DamiaoMotorConfig & motor,
  const CanFrame & frame)
{
  if (frame.id != motor.master_id || frame.data.size() < 6) {
    return std::nullopt;
  }

  const uint16_t position =
    (static_cast<uint16_t>(frame.data[1]) << 8) | frame.data[2];
  const uint16_t velocity =
    (static_cast<uint16_t>(frame.data[3]) << 4) | (frame.data[4] >> 4);
  const uint16_t effort =
    (static_cast<uint16_t>(frame.data[4] & 0x0f) << 8) | frame.data[5];
  const auto limit = limit_for(motor.motor_type);

  return MotorState{
    uint_to_float(position, -limit.position_max, limit.position_max, 16),
    uint_to_float(velocity, -limit.velocity_max, limit.velocity_max, 12),
    uint_to_float(effort, -limit.effort_max, limit.effort_max, 12),
    true};
}

uint16_t DamiaoProtocol::float_to_uint(float value, float min, float max, uint8_t bits)
{
  const float clamped = std::clamp(value, min, max);
  const float span = max - min;
  const float normalized = (clamped - min) / span;
  const auto max_int = static_cast<uint32_t>((1U << bits) - 1U);
  return static_cast<uint16_t>(normalized * static_cast<float>(max_int));
}

float DamiaoProtocol::uint_to_float(uint16_t value, float min, float max, uint8_t bits)
{
  const float span = max - min;
  const auto max_int = static_cast<uint32_t>((1U << bits) - 1U);
  return static_cast<float>(value) * span / static_cast<float>(max_int) + min;
}

std::array<uint8_t, 4> DamiaoProtocol::float_to_little_endian(float value)
{
  std::array<uint8_t, 4> bytes{};
  std::memcpy(bytes.data(), &value, sizeof(value));
  return bytes;
}

uint16_t DamiaoProtocol::command_id(uint16_t can_id, DamiaoControlMode mode)
{
  return static_cast<uint16_t>(can_id + static_cast<uint16_t>(mode));
}

}  // namespace motor_driver
