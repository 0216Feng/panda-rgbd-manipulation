#pragma once

#include "panda_manipulation_cpp/payload_prediction_scene.hpp"
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/storage.h>
#include <functional>
#include <limits>

namespace panda_manipulation_cpp
{
inline constexpr double planned_open_finger_m = 0.035;
inline constexpr double planned_open_sample_step_rad = 0.01;
inline constexpr std::size_t planned_open_max_samples = 4096;

struct PlannedOpenApproachCheck
{
  bool valid{false};
  bool source_unchanged{false};
  std::string reason;
  std::size_t expected_samples{0};
  std::vector<std::vector<double>> path;
  std::vector<std::vector<double>> samples;
  std::vector<std::string> collision_pairs;
  moveit_msgs::msg::PlanningScene source_scope, predicted_scope;
};

inline std::vector<std::string> planned_open_joint_names()
{
  std::vector<std::string> names;
  for (int index = 1; index <= 7; ++index) {names.push_back("panda_joint" + std::to_string(index));}
  names.insert(names.end(), {"panda_finger_joint1", "panda_finger_joint2"});
  return names;
}

inline PlannedOpenApproachCheck check_planned_open_approach(
  const planning_scene::PlanningScene & source, const robot_trajectory::RobotTrajectory & trajectory)
{
  PlannedOpenApproachCheck report;
  moveit_msgs::msg::PlanningScene before;
  source.getPlanningSceneMsg(before);
  report.source_scope = execution_scene_scope(before);
  try {
    const auto names = planned_open_joint_names();
    const auto * group = trajectory.getGroup();
    if (trajectory.getRobotModel() != source.getRobotModel() || !group || group->getName() != "panda_arm" ||
      group->getVariableNames() != std::vector<std::string>(names.begin(), names.begin() + 7) ||
      source.getRobotModel()->getVariableCount() != 9 || trajectory.getWayPointCount() < 2 ||
      std::set<std::string>(source.getRobotModel()->getVariableNames().begin(), source.getRobotModel()->getVariableNames().end()) !=
      std::set<std::string>(names.begin(), names.end()) ||
      trajectory.getWayPointCount() > planned_open_max_samples)
    {throw std::invalid_argument("planned-open approach requires a bounded complete Panda arm path");}
    for (std::size_t index = 0; index < trajectory.getWayPointCount(); ++index) {
      auto state = trajectory.getWayPoint(index);
      if (state.getRobotModel() != source.getRobotModel()) {throw std::invalid_argument("foreign preclose waypoint model");}
      if (state.hasAttachedBody("target_cube")) {throw std::invalid_argument("preclose path has an attached payload");}
      std::vector<double> row;
      for (const auto & name : names) {
        const double value = state.getVariablePosition(name);
        if (!std::isfinite(value)) {throw std::invalid_argument("nonfinite preclose joint");}
        row.push_back(value);
      }
      row[7] = row[8] = planned_open_finger_m;
      report.path.push_back(std::move(row));
    }
    report.expected_samples = 1;
    std::vector<std::size_t> intervals;
    for (std::size_t index = 1; index < report.path.size(); ++index) {
      double delta = 0.;
      for (std::size_t joint = 0; joint < 7; ++joint) {
        delta = std::max(delta, std::abs(report.path[index][joint] - report.path[index - 1][joint]));
      }
      if (delta > planned_open_sample_step_rad * planned_open_max_samples) {
        throw std::invalid_argument("preclose interpolation exceeds sample bound");
      }
      const auto count = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(delta / planned_open_sample_step_rad)));
      intervals.push_back(count);
      report.expected_samples += count;
      if (report.expected_samples > planned_open_max_samples) {
        throw std::invalid_argument("preclose path exceeds sample bound");
      }
    }
    auto first = trajectory.getFirstWayPoint();
    for (const auto & name : {"panda_finger_joint1", "panda_finger_joint2"}) {
      first.setVariablePosition(name, planned_open_finger_m);
    }
    first.update();
    moveit_msgs::msg::RobotState seed;
    moveit::core::robotStateToRobotStateMsg(first, seed);
    seed.joint_state.velocity.clear();
    seed.joint_state.effort.clear();
    const auto owner = readback_ownership(before);
    auto predicted = payload_prediction_scene(source.diff(), seed, *owner.object, "APPROACH_WORLD", "READY_WORLD");
    moveit_msgs::msg::PlanningScene predicted_message;
    predicted->getPlanningSceneMsg(predicted_message);
    report.predicted_scope = execution_scene_scope(std::move(predicted_message));
    auto checked = first;
    auto check = [&](const std::vector<double> & row) {
        for (std::size_t joint = 0; joint < names.size(); ++joint) {checked.setVariablePosition(names[joint], row[joint]);}
        checked.update();
        report.samples.push_back(row);
        if (!checked.satisfiesBounds()) {throw std::invalid_argument("planned-open approach violates joint bounds");}
        collision_detection::CollisionRequest request;
        request.contacts = true;
        request.max_contacts = 20;
        collision_detection::CollisionResult result;
        predicted->checkCollision(request, result, checked);
        if (result.collision) {
          for (const auto & pair : result.contacts) {
            report.collision_pairs.push_back(pair.first.first + " - " + pair.first.second);
          }
          throw std::invalid_argument("unmasked planned-open approach collision");
        }
      };
    check(report.path.front());
    for (std::size_t index = 1; index < report.path.size(); ++index) {
      for (std::size_t step = 1; step <= intervals[index - 1]; ++step) {
        auto row = report.path[index - 1];
        const double ratio = static_cast<double>(step) / intervals[index - 1];
        for (std::size_t joint = 0; joint < 7; ++joint) {
          row[joint] += (report.path[index][joint] - row[joint]) * ratio;
        }
        check(row);
      }
    }
    report.valid = true;
    report.reason = "complete unmasked planned-open path";
  } catch (const std::exception & error) {report.reason = error.what();}
  moveit_msgs::msg::PlanningScene after;
  source.getPlanningSceneMsg(after);
  report.source_unchanged = before == after;
  if (!report.source_unchanged) {report.valid = false; report.reason = "preclose prediction changed source scene";}
  return report;
}

class PlannedOpenApproachFilter : public moveit::task_constructor::WrapperBase
{
public:
  using Observer = std::function<void(const PlannedOpenApproachCheck &, const moveit::task_constructor::SubTrajectory &)>;
  PlannedOpenApproachFilter(moveit::task_constructor::Stage::pointer child, Observer observer)
  : WrapperBase("planned-open approach admission", std::move(child)), observer_(std::move(observer)) {}

  void onNewSolution(const moveit::task_constructor::SolutionBase & solution) override
  {
    if (solution.isFailure()) {liftSolution(solution); return;}
    const auto * motion = dynamic_cast<const moveit::task_constructor::SubTrajectory *>(&solution);
    if (!motion || !motion->trajectory()) {
      liftSolution(solution, std::numeric_limits<double>::infinity(), "missing complete preclose trajectory");
      return;
    }
    const auto check = check_planned_open_approach(*motion->start()->scene(), *motion->trajectory());
    observer_(check, *motion);
    liftSolution(solution, check.valid ? solution.cost() : std::numeric_limits<double>::infinity(),
      check.valid ? solution.comment() : check.reason);
  }

private:
  Observer observer_;
};
}  // namespace panda_manipulation_cpp
