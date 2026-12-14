#include "panda_manipulation_cpp/transfer_spline_guard.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace panda_manipulation_cpp
{
namespace
{
using Point = trajectory_msgs::msg::JointTrajectoryPoint;
using Quintic = std::array<double, 6>;
constexpr std::int64_t nanoseconds_per_second = 1000000000LL;
constexpr std::int64_t maximum_transfer_time_ns = 40LL * nanoseconds_per_second;
constexpr std::size_t maximum_points = 2048;  // Knots and midpoints must fit the existing 4096-state audit.
constexpr int hull_depth = 6;

void verify_point(const Point & point)
{
  if (!point.effort.empty()) {throw std::invalid_argument("transfer spline does not accept effort");}
  for (const auto * values : {&point.positions, &point.velocities, &point.accelerations}) {
    if (values->size() != 7 || !std::all_of(values->begin(), values->end(), [](double v) {return std::isfinite(v);})) {
      throw std::invalid_argument("transfer spline requires finite position, velocity and acceleration for seven joints");
    }
  }
}

double duration(const Point & start, const Point & end)
{
  const auto ns = transfer_spline_time_ns(end) - transfer_spline_time_ns(start);
  if (ns <= 0) {throw std::invalid_argument("transfer spline times must be strictly increasing");}
  return static_cast<double>(ns) / nanoseconds_per_second;
}

Quintic controls(const Point & start, const Point & end, std::size_t joint, double dt)
{
  // Keep the control polygon relative to the segment start to avoid cancellation in derivatives.
  const double delta = end.positions[joint] - start.positions[joint];
  const double v0 = start.velocities[joint] * dt, v1 = end.velocities[joint] * dt;
  const double a0 = start.accelerations[joint] * dt * dt, a1 = end.accelerations[joint] * dt * dt;
  return {0., v0 / 5., 2. * v0 / 5. + a0 / 20., delta - 2. * v1 / 5. + a1 / 20.,
    delta - v1 / 5., delta};
}

template<std::size_t N>
std::array<double, N - 1> derivative(const std::array<double, N> & curve, double dt)
{
  std::array<double, N - 1> values{};
  for (std::size_t i = 0; i + 1 < N; ++i) {
    values[i] = static_cast<double>(N - 1) * (curve[i + 1] - curve[i]) / dt;
  }
  return values;
}

template<std::size_t N>
bool within_hull(std::array<double, N> curve, double lower, double upper, int depth)
{
  if (!std::all_of(curve.begin(), curve.end(), [](double value) {return std::isfinite(value);})) {return false;}
  if (curve.front() < lower || curve.front() > upper || curve.back() < lower || curve.back() > upper) {return false;}
  const auto extremes = std::minmax_element(curve.begin(), curve.end());
  if (*extremes.first >= lower && *extremes.second <= upper) {return true;}
  if (depth == 0) {return false;}
  // Midpoint subdivision tightens the convex-hull bound without missing interior peaks.
  std::array<double, N> left{}, right{};
  left.front() = curve.front(); right.back() = curve.back();
  for (std::size_t step = 1; step < N; ++step) {
    for (std::size_t i = 0; i + step < N; ++i) {curve[i] = .5 * curve[i] + .5 * curve[i + 1];}
    left[step] = curve[0]; right[N - 1 - step] = curve[N - 1 - step];
  }
  return within_hull(left, lower, upper, depth - 1) && within_hull(right, lower, upper, depth - 1);
}
}  // namespace

std::int64_t transfer_spline_time_ns(const Point & point)
{
  const auto & stamp = point.time_from_start;
  if (stamp.sec < 0 || stamp.nanosec >= nanoseconds_per_second) {throw std::invalid_argument("invalid spline time");}
  return stamp.sec * nanoseconds_per_second + stamp.nanosec;
}

void verify_transfer_spline(const trajectory_msgs::msg::JointTrajectory & trajectory,
  const std::array<TransferSplineLimits, 7> & limits, const std::function<void()> & check_deadline)
{
  const auto & points = trajectory.points;
  if (trajectory.joint_names.size() != limits.size() || points.size() < 2 || points.size() > maximum_points ||
      transfer_spline_time_ns(points.front()) != 0 || transfer_spline_time_ns(points.back()) > maximum_transfer_time_ns) {
    throw std::invalid_argument("transfer spline dimensions or duration outside guard envelope");
  }
  for (std::size_t j = 0; j < limits.size(); ++j) {
    const auto & limit = limits[j];
    if (trajectory.joint_names[j] != "panda_joint" + std::to_string(j + 1) ||
        !std::isfinite(limit.min_position) || !std::isfinite(limit.max_position) ||
        limit.min_position >= limit.max_position || !std::isfinite(limit.max_velocity) || limit.max_velocity <= 0. ||
        !std::isfinite(limit.max_acceleration) || limit.max_acceleration <= 0. ||
        !std::isfinite(limit.max_jerk) || limit.max_jerk <= 0.) {
      throw std::invalid_argument("transfer spline joint order or limits invalid");
    }
  }
  verify_point(points.front());
  verify_point(points.back());
  for (std::size_t j = 0; j < limits.size(); ++j) {
    if (std::abs(points.front().velocities[j]) > 1e-4 || std::abs(points.back().velocities[j]) > 1e-8) {
      throw std::invalid_argument("transfer spline requires stationary boundaries");
    }
  }
  for (std::size_t i = 1; i < points.size(); ++i) {
    check_deadline();
    const auto & a = points[i - 1];
    const auto & b = points[i];
    verify_point(b);
    const double dt = duration(a, b);
    for (std::size_t j = 0; j < limits.size(); ++j) {
      const auto & limit = limits[j];
      const auto p = controls(a, b, j, dt);
      const auto v = derivative(p, dt);
      const auto acceleration = derivative(v, dt);
      const auto jerk = derivative(acceleration, dt);
      auto require = [&](bool proved, const char * name) {
        if (!proved) {
          throw std::runtime_error(std::string("transfer spline ") + name + " bound not proved at segment " +
            std::to_string(i) + " joint " + trajectory.joint_names[j]);
        }
      };
      require(within_hull(p, limit.min_position - a.positions[j], limit.max_position - a.positions[j], hull_depth), "position");
      require(within_hull(v, -limit.max_velocity, limit.max_velocity, hull_depth), "velocity");
      require(within_hull(acceleration, -limit.max_acceleration, limit.max_acceleration, hull_depth), "acceleration");
      require(within_hull(jerk, -limit.max_jerk, limit.max_jerk, hull_depth), "jerk");
    }
  }
}

TransferSplinePosition transfer_spline_midpoint(const Point & start, const Point & end)
{
  verify_point(start);
  verify_point(end);
  const auto dt = duration(start, end);
  TransferSplinePosition midpoint{};
  for (std::size_t j = 0; j < midpoint.size(); ++j) {
    const auto p = controls(start, end, j, dt);
    midpoint[j] = start.positions[j] + (p[0] + 5. * p[1] + 10. * p[2] + 10. * p[3] + 5. * p[4] + p[5]) / 32.;
  }
  return midpoint;
}
}  // namespace panda_manipulation_cpp
