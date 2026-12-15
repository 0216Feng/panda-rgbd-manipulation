#include "panda_manipulation_cpp/conditioning_chain.hpp"

#include <Eigen/Eigenvalues>
#include <moveit/robot_model/joint_model_group.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>

namespace panda_manipulation_cpp
{
std::optional<ConditioningChain> ConditioningChain::make(
  const moveit::core::JointModelGroup * group, const moveit::core::LinkModel * tip)
{
  namespace mc = moveit::core;
  if (!group || !tip || !group->isChain() || group->getVariableCount() != 7 ||
    group->getActiveJointModels().size() != 7)
  {
    return std::nullopt;
  }
  ConditioningChain chain;
  chain.tool_.setZero();
  const auto * link = tip;
  while (link && link->getParentJointModel() &&
    link->getParentJointModel()->getType() == mc::JointModel::FIXED)
  {
    chain.tool_ = link->getJointOriginTransform() * chain.tool_;
    link = link->getParentJointModel()->getParentLinkModel();
  }
  for (int i = 6; i >= 0; --i) {
    const auto * joint = group->getActiveJointModels()[i];
    const auto * revolute = dynamic_cast<const mc::RevoluteJointModel *>(joint);
    if (!link || joint != link->getParentJointModel() || !revolute ||
      joint->getMimic() || joint->getVariableCount() != 1 ||
      group->getVariableNames()[i] != joint->getVariableNames()[0] ||
      revolute->getAxis() != Eigen::Vector3d::UnitZ())
    {
      return std::nullopt;
    }
    const auto & bounds = joint->getVariableBounds()[0];
    const double span = bounds.max_position_ - bounds.min_position_;
    if (!bounds.position_bounded_ || !(span > 0) || !std::isfinite(span)) {
      return std::nullopt;
    }
    chain.frames_[i] = link->getJointOriginTransform();
    chain.lower_[i] = bounds.min_position_;
    chain.upper_[i] = bounds.max_position_;
    link = joint->getParentLinkModel();
  }
  return chain;
}

std::optional<double> ConditioningChain::density(
  const Joints & q, const ConditioningPolicy & policy) const
{
  if (policy.hard_constraints) {return std::nullopt;}
  double margin = 0.5;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  Eigen::Matrix<double, 3, 7> origins, axes;
  for (int i = 0; i < 7; ++i) {
    if (!std::isfinite(q[i]) || q[i] < lower_[i] || q[i] > upper_[i]) {
      return std::nullopt;
    }
    margin = std::min(margin, std::min(q[i] - lower_[i], upper_[i] - q[i]) /
        (upper_[i] - lower_[i]));
    pose = pose * frames_[i];
    origins.col(i) = pose.translation();
    axes.col(i) = pose.linear().col(2);
    const double c = std::cos(q[i]), s = std::sin(q[i]);
    const Eigen::Vector3d x = pose.linear().col(0), y = pose.linear().col(1);
    pose.linear().col(0) = c * x + s * y;
    pose.linear().col(1) = c * y - s * x;
  }
  // Translational singular values are invariant to rotation of the base frame.
  const Eigen::Vector3d tip = pose * tool_;
  Eigen::Matrix3d gram = Eigen::Matrix3d::Zero();
  for (int i = 0; i < 7; ++i) {
    const Eigen::Vector3d column = axes.col(i).cross(tip - origins.col(i));
    gram.noalias() += column * column.transpose();
  }
  if (!gram.allFinite()) {return std::nullopt;}
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(gram, Eigen::EigenvaluesOnly);
  if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite()) {
    return std::nullopt;
  }
  // Forming J J^T squares the condition number. Use SVD near rank loss.
  const auto & values = eig.eigenvalues();
  if (values[0] <= std::max(1e-14, 1e-6 * values[2])) {return std::nullopt;}
  const double value = conditioning_density(std::sqrt(values[0]), margin, policy);
  return std::isfinite(value) ? std::optional<double>(value) : std::nullopt;
}
}  // namespace panda_manipulation_cpp
