#ifndef MOTOR_DRIVER__DAMIAO_PROTOCOL_HPP_
#define MOTOR_DRIVER__DAMIAO_PROTOCOL_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <motor_driver/motor_driver.hpp>

namespace motor_driver
{

enum class DamiaoMotorType : uint8_t
{
  kDm3507 = 0,
  kDm4310 = 1,
  kDm4310_48v = 2,
  kDm4340 = 3,
  kDm4340_48v = 4,
  kDm6006 = 5,
  kDm6248p = 6,
  kDm8006 = 7,
  kDm8009 = 8,
  kDm10010l = 9,
  kDm10010 = 10,
  kDmh3510 = 11,
  kDmh6215 = 12,
  kDms3519 = 13,
  kDmg6220 = 14,
};

enum class DamiaoControlMode : uint16_t
{
  kMit = 0x000,
  kPositionVelocity = 0x100,
  kVelocity = 0x200,
  kPositionForce = 0x300,
};

enum class DamiaoControlModeCode : uint8_t
{
  kMit = 1,
  kPositionVelocity = 2,
  kVelocity = 3,
  kPositionForce = 4,
};

enum class DamiaoRegister : uint8_t
{
  kControlMode = 10,
};

struct DamiaoLimit
{
  float position_max;
  float velocity_max;
  float effort_max;
};

struct DamiaoMotorConfig
{
  DamiaoMotorType motor_type{DamiaoMotorType::kDm4310};
  DamiaoControlMode control_mode{DamiaoControlMode::kMit};
  uint16_t can_id{0};
  uint16_t master_id{0};
};

struct CanFrame
{
  uint32_t id{0};
  std::vector<uint8_t> data;
};

class CanFrameTransport
{
public:
  virtual ~CanFrameTransport() = default;

  virtual bool open(std::string & message) = 0;
  virtual void close() = 0;
  virtual bool send(const CanFrame & frame, std::string & message) = 0;
};

class DamiaoProtocol
{
public:
  static DamiaoLimit limit_for(DamiaoMotorType motor_type);

  static CanFrame pack_enable(uint16_t can_id, DamiaoControlMode mode);
  static CanFrame pack_disable(uint16_t can_id, DamiaoControlMode mode);
  static CanFrame pack_set_zero(uint16_t can_id, DamiaoControlMode mode);
  static CanFrame pack_refresh_status(uint16_t can_id);
  static CanFrame pack_read_register(uint16_t can_id, DamiaoRegister reg);
  static CanFrame pack_write_register_u32(
    uint16_t can_id,
    DamiaoRegister reg,
    uint32_t value);

  static CanFrame pack_mit_command(
    const DamiaoMotorConfig & motor,
    const MotorCommand & command);

  static CanFrame pack_position_velocity_command(
    const DamiaoMotorConfig & motor,
    const MotorCommand & command);

  static CanFrame pack_velocity_command(
    const DamiaoMotorConfig & motor,
    const MotorCommand & command);

  static CanFrame pack_position_force_command(
    const DamiaoMotorConfig & motor,
    const MotorCommand & command);

  static std::optional<MotorState> unpack_feedback(
    const DamiaoMotorConfig & motor,
    const CanFrame & frame);

private:
  static uint16_t float_to_uint(float value, float min, float max, uint8_t bits);
  static float uint_to_float(uint16_t value, float min, float max, uint8_t bits);
  static std::array<uint8_t, 4> float_to_little_endian(float value);
  static uint16_t command_id(uint16_t can_id, DamiaoControlMode mode);
};

}  // namespace motor_driver

#endif  // MOTOR_DRIVER__DAMIAO_PROTOCOL_HPP_
