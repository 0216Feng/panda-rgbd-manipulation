#pragma once
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
inline constexpr const char * arm_timing_policy="shared_arm_timing_v1";
inline constexpr double arm_timing_path_tolerance=0.00001;
inline constexpr double arm_timing_resample_dt=0.02;
inline constexpr double arm_timing_min_angle=0.000001;

struct ArmTimingSpec {double velocity;double acceleration;};
struct ArmTimingReport {
  ArmTimingSpec spec;
  std::vector<double> raw_start_velocities,raw_end_velocities;
  std::size_t input_waypoints,timed_waypoints;
  double duration_s;
};

inline ArmTimingSpec arm_timing_spec(const std::string & phase)
{
  double scale;
  if (phase=="READY_WORLD" || phase=="FINISHED_WORLD") {scale=.10;}
  else if (phase=="APPROACH_WORLD" || phase=="RELEASED_CLEARANCE") {scale=.05;}
  else if (phase=="ATTACHED_LIFT" || phase=="ATTACHED_TRANSFER") {scale=.03;}
  else if (phase=="ATTACHED_DESCENT") {scale=.01;}
  else {throw std::invalid_argument("unsupported shared arm timing phase");}
  return {scale,scale};
}

// The caller audits against a fixed scene and identical attached geometry at every waypoint.
template<typename CheckDeadline,typename Visit>
void visit_distinct_arm_samples(const robot_trajectory::RobotTrajectory & trajectory,
  CheckDeadline check_deadline,Visit visit)
{
  const auto * group=trajectory.getGroup();
  if (!group || trajectory.getWayPointCount()<2) {
    throw std::invalid_argument("shared retimed path requires grouped motion");
  }
  const auto variable_count=trajectory.getRobotModel()->getVariableCount();
  std::vector<double> previous;
  previous.reserve(variable_count);
  for (std::size_t i=0;i<trajectory.getWayPointCount();++i) {
    const auto & end=trajectory.getWayPoint(i);
    const auto & start=trajectory.getWayPoint(i?i-1:0);
    const double distance=start.distance(end,group);
    if (!std::isfinite(distance) || distance>20.) {throw std::runtime_error("retimed joint segment invalid");}
    const auto steps=std::max(1,static_cast<int>(std::ceil(distance/.02)));
    for (int step=0;step<=steps;++step) {
      check_deadline();
      auto point=start;
      start.interpolate(end,static_cast<double>(step)/steps,point);
      const auto * positions=point.getVariablePositions();
      if (!previous.empty() && std::equal(previous.begin(),previous.end(),positions)) {continue;}
      point.update();
      visit(point);
      previous.assign(positions,positions+variable_count);
    }
  }
}

inline ArmTimingReport apply_shared_arm_timing(robot_trajectory::RobotTrajectory & trajectory,const std::string & phase)
{
  const auto spec=arm_timing_spec(phase);
  const auto count=trajectory.getWayPointCount();
  const auto * group=trajectory.getGroup();
  if (!group || group->getName()!="panda_arm" || group->getVariableCount()!=7 || count<2 || count>4096) {
    throw std::invalid_argument("shared timing requires bounded Panda arm trajectory");
  }
  std::vector<double> first,last;
  trajectory.getFirstWayPoint().copyJointGroupPositions(group,first);
  trajectory.getLastWayPoint().copyJointGroupPositions(group,last);
  trajectory_processing::TimeOptimalTrajectoryGeneration timing(
    arm_timing_path_tolerance,arm_timing_resample_dt,arm_timing_min_angle);
  if (!timing.computeTimeStamps(trajectory,spec.velocity,spec.acceleration)) {
    throw std::runtime_error("shared arm TOTG failed");
  }
  if (trajectory.getWayPointCount()<2 || trajectory.getWayPointCount()>4096) {
    throw std::runtime_error("shared timed waypoint bound exceeded");
  }
  ArmTimingReport report{spec,{},{},count,trajectory.getWayPointCount(),trajectory.getDuration()};
  if (!std::isfinite(report.duration_s) || report.duration_s<=0.) {throw std::runtime_error("shared duration invalid");}
  trajectory.getFirstWayPoint().copyJointGroupVelocities(group,report.raw_start_velocities);
  trajectory.getLastWayPoint().copyJointGroupVelocities(group,report.raw_end_velocities);
  if (report.raw_start_velocities.size()!=7 || report.raw_end_velocities.size()!=7) {
    throw std::runtime_error("shared timing velocity arrays incomplete");
  }
  for (std::size_t i=0;i<7;++i) {
    const auto & bound=trajectory.getRobotModel()->getVariableBounds(group->getVariableNames()[i]);
    if (!bound.velocity_bounded_ || !std::isfinite(report.raw_start_velocities[i]) ||
        std::abs(report.raw_start_velocities[i])>std::max(std::abs(bound.min_velocity_),std::abs(bound.max_velocity_))*spec.velocity+1e-8 ||
        !std::isfinite(report.raw_end_velocities[i]) || std::abs(report.raw_end_velocities[i])>1e-8) {
      throw std::runtime_error("shared timing raw velocity exceeds scaled bound or endpoint rest limit");
    }
  }
  const std::vector<double> zero(7,0.);
  trajectory.getWayPointPtr(trajectory.getWayPointCount()-1)->setJointGroupVelocities(group,zero);
  std::vector<double> timed_first,timed_last;
  trajectory.getFirstWayPoint().copyJointGroupPositions(group,timed_first);
  trajectory.getLastWayPoint().copyJointGroupPositions(group,timed_last);
  for (std::size_t i=0;i<7;++i) {
    if (!std::isfinite(first[i]) || !std::isfinite(last[i]) ||
        std::abs(first[i]-timed_first[i])>1e-9 || std::abs(last[i]-timed_last[i])>1e-9) {
      throw std::runtime_error("shared timing changed geometric endpoints");
    }
  }
  return report;
}
}  // namespace panda_manipulation_cpp
