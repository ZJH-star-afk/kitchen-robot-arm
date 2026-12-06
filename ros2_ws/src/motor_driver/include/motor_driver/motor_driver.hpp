#ifndef MOTOR_DRIVER__MOTOR_DRIVER_HPP_
#define MOTOR_DRIVER__MOTOR_DRIVER_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace motor_driver
{

struct MotorState
{
  double position{0.0};
  double velocity{0.0};
  double effort{0.0};
  bool online{false};
  uint64_t rx_count{0};
};

struct MotorCommand
{
  double position{0.0};
  double velocity{0.0};
  double effort{0.0};
  double kp{0.0};
  double kd{0.0};
};

struct MotorBusOptions
{
  std::string device_serial_number;
  uint32_t nominal_baud_rate{1000000};
  uint32_t data_baud_rate{5000000};
};

struct U2CanFdDeviceInfo
{
  uint16_t vendor_id{0};
  uint16_t product_id{0};
  uint8_t bus_number{0};
  uint8_t device_address{0};
  std::string serial_number;
};

struct MotorJointConfig
{
  std::string joint_name;
  uint8_t can_id{0};
  uint8_t master_id{0};
  uint8_t motor_type{0};
  std::string control_mode{"position"};
  double kp{0.0};
  double kd{0.0};
  double default_velocity{0.0};
  double default_effort{0.0};
};

class MotorBus
{
public:
  virtual ~MotorBus() = default;

  virtual bool configure(
    const MotorBusOptions & options,
    const std::vector<MotorJointConfig> & joints,
    std::string & message) = 0;
  virtual bool open(std::string & message) = 0;
  virtual bool activate(std::string & message) = 0;
  virtual bool deactivate(std::string & message) = 0;
  virtual void close() = 0;
  virtual bool read_state(uint8_t can_id, MotorState & state, std::string & message) = 0;
  virtual bool write_command(
    uint8_t can_id,
    const MotorCommand & command,
    std::string & message) = 0;
};

class MockMotorBus : public MotorBus
{
public:
  explicit MockMotorBus(size_t motor_count = 0);

  bool configure(
    const MotorBusOptions & options,
    const std::vector<MotorJointConfig> & joints,
    std::string & message) override;
  bool open(std::string & message) override;
  bool activate(std::string & message) override;
  bool deactivate(std::string & message) override;
  void close() override;
  bool read_state(uint8_t can_id, MotorState & state, std::string & message) override;
  bool write_command(
    uint8_t can_id,
    const MotorCommand & command,
    std::string & message) override;

private:
  bool is_valid_id(uint8_t can_id) const;

  bool opened_{false};
  std::vector<MotorState> states_;
};

bool has_u2canfd_support();
std::vector<U2CanFdDeviceInfo> list_u2canfd_devices(std::string & message);
std::optional<std::string> resolve_u2canfd_serial(
  const std::string & requested_serial,
  std::string & message);
std::unique_ptr<MotorBus> make_mock_motor_bus(size_t motor_count = 0);
std::unique_ptr<MotorBus> make_u2canfd_motor_bus();

}  // namespace motor_driver

#endif  // MOTOR_DRIVER__MOTOR_DRIVER_HPP_
