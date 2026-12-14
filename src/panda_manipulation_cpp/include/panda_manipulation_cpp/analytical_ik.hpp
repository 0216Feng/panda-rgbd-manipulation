#pragma once

#include <array>
#include <vector>

namespace panda_manipulation_cpp
{
// Pose of panda_hand in panda_link0: x, y, z, qx, qy, qz, qw.
// Branch indices are stable; non-solutions are NaN. No scene or collision checks.
std::array<std::array<double, 7>, 4> hand_solutions(
  const std::array<double, 7> & pose, double q7, const std::array<double, 7> & seed);

struct BranchProposal
{
  int wrist_index;
  int branch;
  std::array<double, 7> joints;
};

// Nine interior wrist samples; actual URDF limits, not solver defaults, govern admission.
std::vector<BranchProposal> propose_hand_branches(
  const std::array<double, 7> & pose, const std::array<double, 7> & low,
  const std::array<double, 7> & high);
std::vector<BranchProposal> propose_release_midpoints(
  const std::array<double, 7> & pose, const std::array<double, 7> & low,
  const std::array<double, 7> & high);
}
