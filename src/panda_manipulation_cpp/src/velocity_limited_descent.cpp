#include "panda_manipulation_cpp/velocity_limited_descent.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace panda_manipulation_cpp
{
namespace
{
using Svd = Eigen::JacobiSVD<DescentJacobian>;
enum class StepRefusal {none, joint_step, pose, invalid};
constexpr double clearance_lookahead_m = .012;
constexpr double clearance_improvement_m = .0001;

Svd decompose(const DescentJacobian & jacobian)
{
  if (!jacobian.allFinite()) {throw std::invalid_argument("nonfinite descent Jacobian");}
  Svd result(jacobian, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const auto & singular = result.singularValues();
  if (result.info() != Eigen::Success || singular[5] <= 1e-4 || singular[5] <= singular[0] * 1e-4) {
    throw std::runtime_error("velocity-limited descent Jacobian is singular or poorly conditioned");
  }
  return result;
}

DescentJoints particular(const Svd & svd, const DescentTwist & twist)
{
  return svd.matrixV().leftCols<6>() *
    (svd.matrixU().transpose() * twist).cwiseQuotient(svd.singularValues());
}

DescentTwist pose_delta(const Eigen::Isometry3d & from, const Eigen::Isometry3d & to)
{
  const Eigen::AngleAxisd delta(to.rotation() * from.rotation().transpose());
  DescentTwist result;
  result << to.translation() - from.translation(), delta.axis() * delta.angle();
  return result;
}

Eigen::Isometry3d pose_at(const Eigen::Isometry3d & start, const Eigen::Isometry3d & target, double fraction)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = start.translation() + fraction * (target.translation() - start.translation());
  pose.linear() = Eigen::Quaterniond(start.rotation()).slerp(fraction,
    Eigen::Quaterniond(target.rotation())).toRotationMatrix();
  return pose;
}

DescentJacobian in_model_frame(const moveit::core::RobotState & state,
  const moveit::core::JointModelGroup * group, const moveit::core::LinkModel * hand,
  const moveit::core::LinkModel * base)
{
  Eigen::MatrixXd local;
  if (!state.getJacobian(group, hand, Eigen::Vector3d::Zero(), local) ||
      local.rows() != 6 || local.cols() != 7) {
    throw std::runtime_error("Panda hand Jacobian unavailable");
  }
  // MoveIt returns both Jacobian blocks in the planning group's root-link frame.
  const auto rotation = state.getGlobalLinkTransform(base).rotation();
  DescentJacobian result;
  result.topRows<3>() = rotation * local.topRows<3>();
  result.bottomRows<3>() = rotation * local.bottomRows<3>();
  return result;
}
}  // namespace

DescentJoints velocity_minimax(const DescentJacobian & jacobian, const DescentJoints & caps,
  const DescentTwist & twist)
{
  if (!caps.allFinite() || (caps.array() <= 0.).any() || !twist.allFinite()) {
    throw std::invalid_argument("invalid descent velocity bounds or twist");
  }
  const auto svd = decompose(jacobian);
  const DescentJoints offset = particular(svd, twist);
  const DescentJoints direction = svd.matrixV().col(6);
  const DescentJoints b = offset.cwiseQuotient(caps);
  const DescentJoints m = direction.cwiseQuotient(caps);
  if (!b.allFinite() || !m.allFinite()) {throw std::invalid_argument("descent normalization overflow");}
  double best = b.cwiseAbs().maxCoeff();
  double alpha = 0.;
  // The one-dimensional convex envelope attains a minimum at a signed-line intersection (or at zero).
  for (int i = 0; i < 14; ++i) {
    const double si = i < 7 ? 1. : -1.;
    for (int j = i + 1; j < 14; ++j) {
      const double sj = j < 7 ? 1. : -1.;
      const double slope = si * m[i % 7] - sj * m[j % 7];
      if (slope == 0.) {continue;}
      const double candidate = (sj * b[j % 7] - si * b[i % 7]) / slope;
      if (!std::isfinite(candidate)) {continue;}
      const double cost = (b + candidate * m).cwiseAbs().maxCoeff();
      if (cost < best || (cost == best && std::abs(candidate) < std::abs(alpha))) {
        best = cost;
        alpha = candidate;
      }
    }
  }
  const DescentJoints result = offset + alpha * direction;
  if (!result.allFinite() || (jacobian * result - twist).norm() > 1e-8 * std::max(1., twist.norm())) {
    throw std::runtime_error("velocity-limited descent twist residual exceeds tolerance");
  }
  return result;
}

double velocity_limited_descent_progress(const Eigen::Isometry3d & start,
  const Eigen::Isometry3d & target, const Eigen::Isometry3d & sample)
{
  const Eigen::Vector3d delta = target.translation() - start.translation();
  if (!start.matrix().allFinite() || !target.matrix().allFinite() || !sample.matrix().allFinite() ||
      delta.squaredNorm() <= 0.) {throw std::invalid_argument("invalid descent pose segment");}
  const double fraction = (sample.translation() - start.translation()).dot(delta) / delta.squaredNorm();
  const auto error = pose_delta(pose_at(start, target, std::clamp(fraction, 0., 1.)), sample);
  if (error.head<3>().norm() > .0001 || error.tail<3>().norm() > .0002) {
    throw std::runtime_error("retimed velocity-limited descent left the requested pose segment");
  }
  return fraction;
}

void append_velocity_limited_descent(robot_trajectory::RobotTrajectory & trajectory,
  moveit::core::RobotState start, const moveit::core::LinkModel * hand,
  const Eigen::Isometry3d & target, double max_step,
  const std::function<bool(moveit::core::RobotState &)> & check, bool try_nullspace,
  const DescentClearance & clearance, double bias, DescentJoints * bias_direction)
{
  const auto * group = trajectory.getGroup();
  if (clearance && !try_nullspace) {throw std::invalid_argument("descent clearance requires nullspace search");}
  if (bias != 0. && (!try_nullspace || (std::abs(bias) != .008 && std::abs(bias) != .016))) {
    throw std::invalid_argument("unsupported continuous descent lookahead bias");
  }
  if (bias_direction && !bias_direction->allFinite()) {
    throw std::invalid_argument("invalid continuous descent bias direction");
  }
  if (!group || group->getName() != "panda_arm" || group->getVariableCount() != 7 ||
      !hand || hand->getName() != "panda_hand" || group->getJointModels().empty() ||
      !std::isfinite(max_step) || max_step < .001 || max_step > .02 || !target.matrix().allFinite()) {
    throw std::invalid_argument("velocity-limited descent requires one short Panda hand segment");
  }
  const auto * base = group->getJointModels().front()->getParentLinkModel();
  if (!base || base->getName() != "panda_link0") {throw std::invalid_argument("unexpected descent Jacobian frame");}
  start.update();
  const Eigen::Isometry3d from = start.getGlobalLinkTransform(hand);
  const DescentTwist delta = pose_delta(from, target);
  const Eigen::Vector3d direction = start.getGlobalLinkTransform(base).rotation().transpose() * delta.head<3>();
  if (direction.z() > -.005 || direction.z() < -.025 || direction.head<2>().norm() > .001 ||
      delta.tail<3>().norm() > .02) {
    throw std::invalid_argument("velocity-limited descent requires 5-25 mm downward travel with small lateral and attitude changes");
  }
  DescentJoints caps;
  for (int i = 0; i < 7; ++i) {
    const auto & bounds = start.getRobotModel()->getVariableBounds(group->getVariableNames()[i]);
    if (!bounds.velocity_bounded_ || !std::isfinite(bounds.max_velocity_) || bounds.max_velocity_ <= 0.) {
      throw std::invalid_argument("Panda descent velocity bounds unavailable");
    }
    caps[i] = bounds.max_velocity_;
  }
  const int steps = static_cast<int>(std::ceil(delta.head<3>().norm() / std::min(.002, max_step)));
  const DescentTwist increment = delta / steps;
  Eigen::VectorXd q(7);
  start.copyJointGroupPositions(group, q);
  constexpr auto invalid_sample = "velocity-limited descent sample violates bounds or collides";
  if (!check(start)) {throw std::runtime_error(invalid_sample);}
  trajectory.addSuffixWayPoint(start, 0.);
  DescentJoints previous_bias_direction = bias_direction ? *bias_direction : DescentJoints::Zero();
  for (int i = 1; i <= steps; ++i) {
    const auto jacobian = in_model_frame(start, group, hand, base);
    const DescentJoints primary = q + velocity_minimax(jacobian, caps, increment);
    const auto goal = pose_at(from, target, static_cast<double>(i) / steps);
    auto candidate = start;
    auto solve = [&](DescentJoints next, double & score) -> StepRefusal {
      score = std::numeric_limits<double>::infinity();
      auto score_sample = [&](const moveit::core::RobotState & sample) {
        if (!clearance) {return;}
        const double measured = clearance(sample);
        if (!std::isfinite(measured) || measured < -1e-9) {
          throw std::runtime_error("invalid continuous descent clearance evidence");
        }
        score = std::min(score, measured);
      };
      for (int correction = 0; correction <= 4; ++correction) {
        if (!next.allFinite() || (next - q).cwiseAbs().maxCoeff() > .035) {
          return StepRefusal::joint_step;
        }
        candidate.setJointGroupPositions(group, next.data());
        candidate.update();
        const auto error = pose_delta(candidate.getGlobalLinkTransform(hand), goal);
        if (error.norm() <= 2e-7) {
          if (!check(candidate)) {return StepRefusal::invalid;}
          score_sample(candidate);
          if (try_nullspace) {
            const int intervals = std::max(1, static_cast<int>(std::ceil(start.distance(candidate, group) / .02)));
            auto sample = start;
            for (int j = 1; j < intervals; ++j) {
              start.interpolate(candidate, static_cast<double>(j) / intervals, sample);
              sample.update();
              if (!check(sample)) {return StepRefusal::invalid;}
              score_sample(sample);
            }
          }
          return StepRefusal::none;
        }
        if (correction < 4) {
          next += particular(decompose(in_model_frame(candidate, group, hand, base)), error);
        }
      }
      return StepRefusal::pose;
    };
    const auto direction_for = [&]() -> DescentJoints {
      DescentJoints direction = decompose(jacobian).matrixV().col(6);
      if (bias != 0. && previous_bias_direction.squaredNorm() > 0.) {
        if (direction.dot(previous_bias_direction) < 0.) {direction = -direction;}
      } else {
        Eigen::Index pivot;
        direction.cwiseAbs().maxCoeff(&pivot);
        if (direction[pivot] < 0.) {direction = -direction;}
      }
      if (bias != 0.) {previous_bias_direction = direction;}
      return direction;
    };
    double score;
    const bool biased = bias != 0. && solve(primary + bias * direction_for(), score) == StepRefusal::none;
    auto refusal = biased ? StepRefusal::none : solve(primary, score);
    if (!biased && try_nullspace && (refusal == StepRefusal::invalid ||
        (refusal == StepRefusal::none && score < clearance_lookahead_m))) {
      const auto null_direction = direction_for();
      auto best = candidate;
      // Near geometry, score only collision-checked alternatives and retain the primary on a tie.
      for (double offset : std::array<double, 4>{.008, -.008, .016, -.016}) {
        double alternate_score;
        if (solve(primary + offset * null_direction, alternate_score) == StepRefusal::none &&
            (refusal != StepRefusal::none || alternate_score > score + clearance_improvement_m)) {
          refusal = StepRefusal::none;
          score = alternate_score;
          best = candidate;
          if (!clearance) {break;}
        }
      }
      candidate = best;
    }
    if (refusal == StepRefusal::joint_step) {
      throw std::runtime_error("velocity-limited descent joint step exceeded");
    }
    if (refusal == StepRefusal::pose) {
      throw std::runtime_error("velocity-limited descent pose correction did not converge");
    }
    if (refusal == StepRefusal::invalid) {throw std::runtime_error(invalid_sample);}
    start = candidate;
    trajectory.addSuffixWayPoint(start, 0.);
    start.copyJointGroupPositions(group, q);
  }
  if (bias_direction && bias != 0.) {*bias_direction = previous_bias_direction;}
}
}  // namespace panda_manipulation_cpp
