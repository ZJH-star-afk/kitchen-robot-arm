#include <robotic_arm_motion/pinocchio_motion_model.hpp>

#include <stdexcept>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace robotic_arm_motion
{

PinocchioMotionModel::PinocchioMotionModel(const std::string & urdf_path)
{
  pinocchio::urdf::buildModel(urdf_path, model_);
  data_ = pinocchio::Data(model_);
}

const pinocchio::Model & PinocchioMotionModel::model() const
{
  return model_;
}

std::size_t PinocchioMotionModel::joint_count() const
{
  return static_cast<std::size_t>(model_.nq);
}

bool PinocchioMotionModel::has_frame(const std::string & frame_name) const
{
  return model_.existFrame(frame_name);
}

FramePose PinocchioMotionModel::frame_pose(
  const std::string & frame_name,
  const std::vector<double> & joint_positions)
{
  if (!has_frame(frame_name)) {
    throw std::invalid_argument("unknown frame: " + frame_name);
  }

  const Eigen::VectorXd q = to_configuration_vector(joint_positions);
  pinocchio::forwardKinematics(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);

  const auto frame_id = model_.getFrameId(frame_name);
  const auto & placement = data_.oMf[frame_id];

  FramePose pose;
  pose.translation = placement.translation();
  pose.rotation = Eigen::Quaterniond(placement.rotation());
  return pose;
}

std::vector<double> PinocchioMotionModel::gravity_torques(
  const std::vector<double> & joint_positions)
{
  const Eigen::VectorXd q = to_configuration_vector(joint_positions);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  const Eigen::VectorXd a = Eigen::VectorXd::Zero(model_.nv);

  // gravity_torques 用 RNEA 在 v=0、a=0 时计算，结果可以作为重力补偿前馈力矩。
  const Eigen::VectorXd tau = pinocchio::rnea(model_, data_, q, v, a);
  return std::vector<double>(tau.data(), tau.data() + tau.size());
}

std::vector<double> PinocchioMotionModel::gravity_torques_by_name(
  const std::vector<std::string> & joint_names,
  const std::vector<double> & joint_positions)
{
  if (joint_names.size() != joint_positions.size()) {
    throw std::invalid_argument(
            "joint name and position size mismatch: names " + std::to_string(joint_names.size()) +
            ", positions " + std::to_string(joint_positions.size()));
  }

  const Eigen::VectorXd q = to_configuration_vector(joint_names, joint_positions);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  const Eigen::VectorXd a = Eigen::VectorXd::Zero(model_.nv);
  const Eigen::VectorXd tau = pinocchio::rnea(model_, data_, q, v, a);

  std::vector<double> result(joint_names.size(), 0.0);
  for (std::size_t i = 0; i < joint_names.size(); ++i) {
    if (!model_.existJointName(joint_names[i])) {
      continue;
    }
    const auto joint_id = model_.getJointId(joint_names[i]);
    if (joint_id >= model_.idx_vs.size() || model_.nvs[joint_id] != 1) {
      continue;
    }
    result[i] = tau[model_.idx_vs[joint_id]];
  }
  return result;
}

Eigen::VectorXd PinocchioMotionModel::to_configuration_vector(
  const std::vector<double> & joint_positions) const
{
  if (joint_positions.size() != static_cast<std::size_t>(model_.nq)) {
    throw std::invalid_argument(
            "joint position size mismatch: expected " + std::to_string(model_.nq) +
            ", got " + std::to_string(joint_positions.size()));
  }

  Eigen::VectorXd q(model_.nq);
  for (std::size_t i = 0; i < joint_positions.size(); ++i) {
    q[static_cast<Eigen::Index>(i)] = joint_positions[i];
  }
  return q;
}

Eigen::VectorXd PinocchioMotionModel::to_configuration_vector(
  const std::vector<std::string> & joint_names,
  const std::vector<double> & joint_positions) const
{
  Eigen::VectorXd q = pinocchio::neutral(model_);

  for (std::size_t i = 0; i < joint_names.size(); ++i) {
    if (!model_.existJointName(joint_names[i])) {
      continue;
    }

    const auto joint_id = model_.getJointId(joint_names[i]);
    if (joint_id >= model_.idx_qs.size() || model_.nqs[joint_id] != 1) {
      continue;
    }
    q[model_.idx_qs[joint_id]] = joint_positions[i];
  }

  return q;
}

}  // namespace robotic_arm_motion
