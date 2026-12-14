#ifndef PANDA_MANIPULATION_CPP__SHARED_GRASP_CANDIDATES_HPP_
#define PANDA_MANIPULATION_CPP__SHARED_GRASP_CANDIDATES_HPP_

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
inline std::vector<geometry_msgs::msg::PoseStamped> shared_grasp_candidates(
  const std::vector<std::string> & ids, const std::vector<double> & values)
{
  if (ids.size() != 24 || values.size() != 7 * ids.size() ||
    std::set<std::string>(ids.begin(), ids.end()).size() != ids.size())
  {
    throw std::invalid_argument("shared grasp requires 24 unique seven-value poses");
  }
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  for (std::size_t index = 0; index < ids.size(); ++index) {
    if (ids[index].empty() || ids[index].size() > 80) {
      throw std::invalid_argument("invalid shared grasp identity");
    }
    const auto offset = index * 7;
    for (std::size_t value = offset; value < offset + 7; ++value) {
      if (!std::isfinite(values[value])) {
        throw std::invalid_argument("nonfinite shared grasp pose");
      }
    }
    const double radius2 = values[offset] * values[offset] +
      values[offset + 1] * values[offset + 1] + values[offset + 2] * values[offset + 2];
    double norm2 = 0.0;
    for (std::size_t value = offset + 3; value < offset + 7; ++value) {
      norm2 += values[value] * values[value];
    }
    if (std::abs(radius2 - 0.115 * 0.115) > 1e-10 ||
      values[offset + 2] < 0.10 || values[offset + 2] > 0.115000001 ||
      std::abs(norm2 - 1.0) > 1e-9)
    {
      throw std::invalid_argument("invalid shared palm offset or quaternion");
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "target_cube";
    pose.pose.position.x = values[offset];
    pose.pose.position.y = values[offset + 1];
    pose.pose.position.z = values[offset + 2];
    pose.pose.orientation.x = values[offset + 3];
    pose.pose.orientation.y = values[offset + 4];
    pose.pose.orientation.z = values[offset + 5];
    pose.pose.orientation.w = values[offset + 6];
    poses.push_back(pose);
  }
  return poses;
}
}  // namespace panda_manipulation_cpp

#endif  // PANDA_MANIPULATION_CPP__SHARED_GRASP_CANDIDATES_HPP_
