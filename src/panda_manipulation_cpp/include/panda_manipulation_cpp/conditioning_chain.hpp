#pragma once

#include "panda_manipulation_cpp/conditioning_policy.hpp"
#include <Eigen/Geometry>
#include <array>
#include <optional>

namespace moveit::core
{
class JointModelGroup;
class LinkModel;
}

namespace panda_manipulation_cpp
{
// Fast soft cost for seven bounded, serial, local-Z revolute joints and a fixed tool.
// No shared scratch state. Unsupported chains and uncertain spectra take the reference path.
class ConditioningChain
{
public:
  using Joints = std::array<double, 7>;

  static std::optional<ConditioningChain> make(
    const moveit::core::JointModelGroup * group, const moveit::core::LinkModel * tip);

  std::optional<double> density(const Joints & q, const ConditioningPolicy & policy) const;

private:
  ConditioningChain() = default;
  std::array<Eigen::Isometry3d, 7> frames_;
  Eigen::Vector3d tool_;
  Joints lower_, upper_;
};
}  // namespace panda_manipulation_cpp
