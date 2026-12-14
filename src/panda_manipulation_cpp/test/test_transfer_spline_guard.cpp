#include "panda_manipulation_cpp/transfer_spline_guard.hpp"

#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

using namespace panda_manipulation_cpp;

namespace
{
auto fixture()
{
  trajectory_msgs::msg::JointTrajectory path;
  for (int i = 1; i <= 7; ++i) {path.joint_names.push_back("panda_joint" + std::to_string(i));}
  trajectory_msgs::msg::JointTrajectoryPoint a, b;
  a.positions.assign(7, 0.); a.velocities.assign(7, 0.); a.accelerations.assign(7, 0.);
  b = a; b.positions[1] = 1.; b.time_from_start.sec = 1;
  path.points = {a, b};
  std::array<TransferSplineLimits, 7> limits;
  limits.fill({-2., 2., 2., 6., 61.});
  return std::make_pair(path, limits);
}
}  // namespace

TEST(TransferSplineGuard, TightensHullAndAcceptsAQuinticInsideEveryLimit)
{
  auto [path, limits] = fixture();
  std::size_t checks = 0;
  EXPECT_NO_THROW(verify_transfer_spline(path, limits, [&] {++checks;}));
  EXPECT_EQ(checks, 1u);
  const auto midpoint = transfer_spline_midpoint(path.points[0], path.points[1]);
  EXPECT_DOUBLE_EQ(midpoint[1], .5);
  EXPECT_DOUBLE_EQ(midpoint[0], 0.);
}

TEST(TransferSplineGuard, RejectsInteriorAccelerationDespiteZeroAtBothKnots)
{
  auto [path, limits] = fixture();
  limits[1].max_acceleration = 4.;
  try {
    verify_transfer_spline(path, limits, [] {});
    FAIL() << "accepted interior acceleration overshoot";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("acceleration bound not proved"), std::string::npos);
  }
}

TEST(TransferSplineGuard, RejectsInteriorVelocityAndUnboundedJerk)
{
  auto [path, limits] = fixture();
  limits[1].max_velocity = 1.8;
  EXPECT_THROW(verify_transfer_spline(path, limits, [] {}), std::runtime_error);
  limits[1].max_velocity = 2.; limits[1].max_jerk = 59.;
  EXPECT_THROW(verify_transfer_spline(path, limits, [] {}), std::runtime_error);
}

TEST(TransferSplineGuard, RejectsPositionOvershootBetweenEqualBoundedKnots)
{
  auto [path, limits] = fixture();
  path.points[1].positions[1] = 0.;
  path.points[0].accelerations[1] = 1.;
  limits[1].max_position = .001;
  try {
    verify_transfer_spline(path, limits, [] {});
    FAIL() << "accepted interior position overshoot";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("position bound not proved"), std::string::npos);
  }
}

TEST(TransferSplineGuard, RejectsMalformedDerivativesBoundsAndTime)
{
  auto [path, limits] = fixture();
  path.points[0].velocities[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(verify_transfer_spline(path, limits, [] {}), std::invalid_argument);
  path.points[0].velocities[0] = 0.;
  path.points[1].time_from_start.sec = 0;
  EXPECT_THROW(verify_transfer_spline(path, limits, [] {}), std::invalid_argument);
  path.points[1].time_from_start.sec = 41;
  EXPECT_THROW(verify_transfer_spline(path, limits, [] {}), std::invalid_argument);
  path.points[1].time_from_start.sec = 1;
  limits[0].max_jerk = 0.;
  EXPECT_THROW(verify_transfer_spline(path, limits, [] {}), std::invalid_argument);
}

TEST(TransferSplineGuard, RequiresCanonicalJointsAndAnActiveDeadline)
{
  auto [path, limits] = fixture();
  EXPECT_THROW(verify_transfer_spline(path, limits, [] {throw std::runtime_error("deadline");}), std::runtime_error);
  std::swap(path.joint_names[0], path.joint_names[1]);
  EXPECT_THROW(verify_transfer_spline(path, limits, [] {}), std::invalid_argument);
}
