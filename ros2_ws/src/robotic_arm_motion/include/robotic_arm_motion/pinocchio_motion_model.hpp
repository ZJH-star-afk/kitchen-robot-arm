#ifndef ROBOTIC_ARM_MOTION__PINOCCHIO_MOTION_MODEL_HPP_
#define ROBOTIC_ARM_MOTION__PINOCCHIO_MOTION_MODEL_HPP_

#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace robotic_arm_motion
{

struct FramePose
{
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

class PinocchioMotionModel
{
public:
  explicit PinocchioMotionModel(const std::string & urdf_path);

  const pinocchio::Model & model() const;
  std::size_t joint_count() const;
  bool has_frame(const std::string & frame_name) const;

  FramePose frame_pose(
    const std::string & frame_name,
    const std::vector<double> & joint_positions);

  std::vector<double> gravity_torques(
    const std::vector<double> & joint_positions);

  std::vector<double> gravity_torques_by_name(
    const std::vector<std::string> & joint_names,
    const std::vector<double> & joint_positions);

private:
  Eigen::VectorXd to_configuration_vector(
    const std::vector<double> & joint_positions) const;

  Eigen::VectorXd to_configuration_vector(
    const std::vector<std::string> & joint_names,
    const std::vector<double> & joint_positions) const;

  pinocchio::Model model_;
  pinocchio::Data data_;
};

}  // namespace robotic_arm_motion

#endif  // ROBOTIC_ARM_MOTION__PINOCCHIO_MOTION_MODEL_HPP_
