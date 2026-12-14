#include "panda_manipulation_cpp/analytical_ik.hpp"
#include "franka_ik_He.hpp"
#include <algorithm>
#include <stdexcept>

namespace panda_manipulation_cpp
{
std::array<std::array<double, 7>, 4> hand_solutions(
  const std::array<double, 7> & pose, double q7, const std::array<double, 7> & seed)
{
  const auto finite = [](double value) {return std::isfinite(value);};
  if (!std::all_of(pose.begin(), pose.end(), finite) || !std::isfinite(q7) ||
      !std::all_of(seed.begin(), seed.end(), finite)) {
    throw std::invalid_argument("nonfinite IK input");
  }
  Eigen::Quaterniond rotation(pose[6], pose[3], pose[4], pose[5]);
  if (std::abs(rotation.norm() - 1.) > 1e-6) {
    throw std::invalid_argument("expected a unit hand quaternion");
  }
  std::array<double, 16> storage;
  Eigen::Map<Eigen::Matrix4d> ee(storage.data());
  ee.setIdentity();
  ee.topLeftCorner<3,3>() = rotation.normalized().toRotationMatrix();
  // The upstream EE lies beyond panda_hand along the hand's local Z axis.
  ee.topRightCorner<3,1>() = Eigen::Vector3d(pose[0], pose[1], pose[2]) +
    (0.2104 - 0.107) * ee.block<3,1>(0,2);
  return franka_IK_EE(storage, q7, seed);
}

static std::vector<BranchProposal> propose_grid(
  const std::array<double, 7> & pose, const std::array<double, 7> & low,
  const std::array<double, 7> & high, bool midpoints)
{
  for (size_t j = 0; j < low.size(); ++j) {
    if (!std::isfinite(low[j]) || !std::isfinite(high[j]) || low[j] >= high[j]) {
      throw std::invalid_argument("invalid Panda model joint bounds");
    }
  }
  std::vector<BranchProposal> proposals;
  const double width = high[6] - low[6];
  const double first = low[6] + 0.1 * width, last = high[6] - 0.1 * width;
  for (int i = 0; i < (midpoints ? 8 : 9); ++i) {
    const double wrist = midpoints ? low[6] + (.15 + .10 * i) * width :
      (i == 8 ? last : first + i * ((last - first) / 8.));
    const auto slots = hand_solutions(pose, wrist, {0., -.785, 0., -2.356, 0., 1.571, wrist});
    for (int branch = 0; branch < 4; ++branch) {
      const auto & q = slots[branch];
      bool in_bounds = true;
      for (size_t j = 0; j < q.size(); ++j) {
        in_bounds &= std::isfinite(q[j]) && q[j] >= low[j] && q[j] <= high[j];
      }
      if (in_bounds) {proposals.push_back({midpoints ? 9+i : i, branch, q});}
    }
  }
  return proposals;
}

std::vector<BranchProposal> propose_hand_branches(const std::array<double,7> & pose,
  const std::array<double,7> & low, const std::array<double,7> & high)
{return propose_grid(pose,low,high,false);}

std::vector<BranchProposal> propose_release_midpoints(const std::array<double,7> & pose,
  const std::array<double,7> & low, const std::array<double,7> & high)
{return propose_grid(pose,low,high,true);}
}
