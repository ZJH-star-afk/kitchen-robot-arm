#include <gtest/gtest.h>

#include <motor_driver/motor_driver.hpp>

TEST(MockMotorBus, MirrorsCommandsIntoReadableState)
{
  motor_driver::MockMotorBus bus(2);
  std::string message;

  EXPECT_TRUE(bus.configure(motor_driver::MotorBusOptions{}, {}, message));
  EXPECT_TRUE(bus.open(message));
  EXPECT_TRUE(bus.activate(message));

  motor_driver::MotorCommand command;
  command.position = 0.5;
  command.velocity = 0.1;
  command.effort = 0.2;

  EXPECT_TRUE(bus.write_command(1, command, message));

  motor_driver::MotorState state;
  EXPECT_TRUE(bus.read_state(1, state, message));
  EXPECT_TRUE(state.online);
  EXPECT_DOUBLE_EQ(state.position, command.position);
  EXPECT_DOUBLE_EQ(state.velocity, command.velocity);
  EXPECT_DOUBLE_EQ(state.effort, command.effort);
}

TEST(MockMotorBus, RejectsInvalidMotorIds)
{
  motor_driver::MockMotorBus bus(1);
  std::string message;
  motor_driver::MotorState state;

  EXPECT_TRUE(bus.configure(motor_driver::MotorBusOptions{}, {}, message));
  EXPECT_TRUE(bus.open(message));
  EXPECT_FALSE(bus.read_state(2, state, message));
  EXPECT_EQ(message, "invalid motor id");
}
