#include "chrono"
#include <rclcpp/rclcpp.hpp>
#include "usb_canfd_driver/damiao.h"

using namespace std::chrono_literals;

class controlDemo : public rclcpp::Node {
public:
    controlDemo(const std::string& node_name) : rclcpp::Node(node_name) {
        dm_act_.emplace_back(damiao::DmActData{damiao::DM4340, damiao::MIT_MODE, 0x03, 0x13});
        motor_control_ = std::make_shared<damiao::Motor_Control>(NOMBAUD, DATBAUD, std::string(DEVSN), &dm_act_);
        // motor_control_->control_mit(*motor_control_->getMotor(dm_act_[0].can_id), 35, 0.5, 0.0, 0.0, 0.0);
        // motor_control_->switchControlMode(*motor_control_->getMotor(dm_act_[0].can_id), damiao::POS_VEL);
        // motor_control_->control_pos_vel(*motor_control_->getMotor(dm_act_[0].can_id), 1.0, 0.1);

        damiao::Control_Mode motor_mode = motor_control_->getMotor(dm_act_[0].can_id)->GetMotorMode();
        RCLCPP_INFO(this->get_logger(), "电机切换前模式为:%d", motor_mode);
        motor_control_->switchControlMode(*motor_control_->getMotor(dm_act_[0].can_id), damiao::POS_VEL);
        // bool switch_ok = motor_control_->switchControlMode(*motor_control_->getMotor(dm_act_[0].can_id), damiao::POS_VEL);
        // motor_mode = motor_control_->getMotor(dm_act_[0].can_id)->GetMotorMode();
        // RCLCPP_INFO(this->get_logger(), "电机切换后模式为:%d, 切换是否成功:%d", motor_mode, switch_ok);
        // switch_ok = motor_control_->switchControlMode(*motor_control_->getMotor(dm_act_[0].can_id), damiao::MIT);
        // motor_mode = motor_control_->getMotor(dm_act_[0].can_id)->GetMotorMode();
        // RCLCPP_INFO(this->get_logger(), "电机切换后模式为:%d, 切换是否成功:%d", motor_mode, switch_ok);
        motor_control_->enable_all();
        motor_control_->control_pos_vel(*motor_control_->getMotor(dm_act_[0].can_id), 0.0, 0.1);
        // motor_control_->control_mit(*motor_control_->getMotor(dm_act_[0].can_id), 65, 1.5, 1.0, 0.0, 0.0);

        timer_ = this->create_wall_timer(10ms, [this]() {
            motor_control_->refresh_motor_status(*motor_control_->getMotor(dm_act_[0].can_id));
            // motor_control_->control_mit(*motor_control_->getMotor(dm_act_[0].can_id), 35, 0.5, 0.123456, 0.0, 0.0);
            float pos = motor_control_->getMotor(dm_act_[0].can_id)->Get_Position();
            float vel = motor_control_->getMotor(dm_act_[0].can_id)->Get_Velocity();
            float tau = motor_control_->getMotor(dm_act_[0].can_id)->Get_tau();
            RCLCPP_INFO(this->get_logger(), "pos:%.2f    vel:%.2f    tau:%.2f", pos, vel, tau);
        });
    }
    ~controlDemo() override{
        motor_control_->disable_all();
    };


private:
    static constexpr uint32_t NOMBAUD = 1000000;
    static constexpr uint32_t DATBAUD = 5000000;
    static constexpr std::string_view DEVSN = "1A0D9F10AD6ED40CDA9A812869BEAECB";

    std::shared_ptr<rclcpp::TimerBase> timer_;

    std::vector<damiao::DmActData> dm_act_;
    std::shared_ptr<damiao::Motor_Control> motor_control_;
};

int main(int argc, char const* argv[]) {
    rclcpp::init(argc, argv);

    rclcpp::executors::MultiThreadedExecutor executor;
    auto node = std::make_shared<controlDemo>("control_demo");

    executor.add_node(node);

    executor.spin();
    rclcpp::shutdown();
    return 0;
}
