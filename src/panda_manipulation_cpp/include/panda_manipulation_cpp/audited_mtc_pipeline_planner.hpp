#pragma once

#include "panda_manipulation_cpp/ompl_response_timing.hpp"
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <functional>

namespace panda_manipulation_cpp
{
class AuditedMtcPipelinePlanner : public moveit::task_constructor::solvers::PipelinePlanner
{
  using Base = moveit::task_constructor::solvers::PipelinePlanner;
public:
  using Audit = std::function<void(const OmplResponseTiming &, double)>;

  AuditedMtcPipelinePlanner(const rclcpp::Node::SharedPtr & node, const std::string & planner,
    Audit audit)
  : Base(node, "ompl", planner), planner_(planner), audit_(std::move(audit)) {}

  void init(const moveit::core::RobotModelConstPtr & model) override
  {
    Base::init(model);
    if (!audit_) {return;}

    const auto timing = verify_ompl_response_timing(*node_);
    const auto & pipeline = planning_pipelines_.at("ompl");
    auto adapters = strict_ompl_response_adapters;
    if (timing.display) {adapters.push_back("default_planning_response_adapters/DisplayMotionPath");}
    const auto & plugins = pipeline->getPlannerPluginNames();
    if (pipeline->getResponseAdapterPluginNames() != adapters || plugins.size() != 1) {
      throw std::invalid_argument("native MTC OMPL pipeline adapters or manager differ");
    }
    const auto manager = pipeline->getPlannerManager(plugins.front());
    if (!manager) {throw std::invalid_argument("native MTC OMPL manager unavailable");}
    const auto & configurations = manager->getPlannerConfigurations();
    const auto check_fraction = [&](const std::string & name) {
      return verify_ompl_manager_edge_fraction(
        configurations.at(name).config.at("longest_valid_segment_fraction"), timing.edge_fraction);
    };
    const double group_fraction = check_fraction("panda_arm");
    if (!planner_.empty()) {check_fraction("panda_arm[" + planner_ + "]");}
    audit_(timing, group_fraction);
  }

private:
  std::string planner_;
  Audit audit_;
};
}  // namespace panda_manipulation_cpp
