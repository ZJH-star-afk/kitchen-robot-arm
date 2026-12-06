#include <gtest/gtest.h>

#include <motor_driver/damiao_protocol.hpp>

namespace
{

motor_driver::DamiaoMotorConfig dm4340_motor()
{
  return motor_driver::DamiaoMotorConfig{
    motor_driver::DamiaoMotorType::kDm4340,
    motor_driver::DamiaoControlMode::kMit,
    0x03,
    0x13};
}

}  // namespace

TEST(DamiaoProtocol, PacksMitCommandLikeDmVerify)
{
  motor_driver::MotorCommand command;
  command.position = 0.0;
  command.velocity = 0.0;
  command.effort = 0.0;
  command.kp = 0.0;
  command.kd = 0.0;

  const auto frame = motor_driver::DamiaoProtocol::pack_mit_command(
    dm4340_motor(),
    command);

  EXPECT_EQ(frame.id, 0x03U);
  ASSERT_EQ(frame.data.size(), 8U);
  EXPECT_EQ(frame.data[0], 0x7f);
  EXPECT_EQ(frame.data[1], 0xff);
  EXPECT_EQ(frame.data[2], 0x7f);
  EXPECT_EQ(frame.data[3], 0xf0);
  EXPECT_EQ(frame.data[4], 0x00);
  EXPECT_EQ(frame.data[5], 0x00);
  EXPECT_EQ(frame.data[6], 0x07);
  EXPECT_EQ(frame.data[7], 0xff);
}

TEST(DamiaoProtocol, PacksPositionVelocityCommand)
{
  motor_driver::MotorCommand command;
  command.position = 1.0;
  command.velocity = 0.5;

  const auto frame = motor_driver::DamiaoProtocol::pack_position_velocity_command(
    dm4340_motor(),
    command);

  EXPECT_EQ(frame.id, 0x103U);
  ASSERT_EQ(frame.data.size(), 8U);
  EXPECT_EQ(frame.data[0], 0x00);
  EXPECT_EQ(frame.data[1], 0x00);
  EXPECT_EQ(frame.data[2], 0x80);
  EXPECT_EQ(frame.data[3], 0x3f);
  EXPECT_EQ(frame.data[4], 0x00);
  EXPECT_EQ(frame.data[5], 0x00);
  EXPECT_EQ(frame.data[6], 0x00);
  EXPECT_EQ(frame.data[7], 0x3f);
}

TEST(DamiaoProtocol, PacksRegisterCommands)
{
  const auto read = motor_driver::DamiaoProtocol::pack_read_register(
    0x03,
    motor_driver::DamiaoRegister::kControlMode);
  const auto write = motor_driver::DamiaoProtocol::pack_write_register_u32(
    0x03,
    motor_driver::DamiaoRegister::kControlMode,
    static_cast<uint32_t>(motor_driver::DamiaoControlModeCode::kPositionVelocity));

  EXPECT_EQ(read.id, 0x7ffU);
  EXPECT_EQ(read.data, std::vector<uint8_t>({0x03, 0x00, 0x33, 0x0a, 0x00, 0x00, 0x00, 0x00}));
  EXPECT_EQ(write.id, 0x7ffU);
  EXPECT_EQ(write.data, std::vector<uint8_t>({0x03, 0x00, 0x55, 0x0a, 0x02, 0x00, 0x00, 0x00}));
}

TEST(DamiaoProtocol, UnpacksFeedback)
{
  const auto motor = dm4340_motor();
  const auto command = motor_driver::MotorCommand{};
  const auto command_frame = motor_driver::DamiaoProtocol::pack_mit_command(motor, command);
  const motor_driver::CanFrame feedback{
    0x13,
    {0x00, command_frame.data[0], command_frame.data[1], command_frame.data[2],
      command_frame.data[3], command_frame.data[7]}};

  const auto state = motor_driver::DamiaoProtocol::unpack_feedback(motor, feedback);

  ASSERT_TRUE(state.has_value());
  EXPECT_TRUE(state->online);
  EXPECT_NEAR(state->position, 0.0, 0.001);
  EXPECT_NEAR(state->velocity, 0.0, 0.01);
}
