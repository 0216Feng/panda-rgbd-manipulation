#pragma once

#include <moveit/collision_detection/collision_matrix.hpp>

namespace panda_manipulation_cpp
{
inline bool transfer_support_contact_forbidden(const collision_detection::AllowedCollisionMatrix& matrix)
{
  auto permission = collision_detection::AllowedCollision::NEVER;
  // MoveIt omits entries equal to the default; an absent effective allowance is still a denial.
  return !matrix.getAllowedCollision("table", "target_cube", permission) ||
         permission == collision_detection::AllowedCollision::NEVER;
}
}
