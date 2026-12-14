#include "panda_manipulation_cpp/nominal_timing_retry.hpp"
#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace panda_manipulation_cpp
{
class TypedAddTimeOptimalParameterization final : public planning_interface::PlanningResponseAdapter
{
public:
  void initialize(const rclcpp::Node::SharedPtr & node,const std::string & parameter_namespace) override
  {
    delegate_=loader_.createSharedInstance("default_planning_response_adapters/AddTimeOptimalParameterization");
    delegate_->initialize(node,parameter_namespace);
  }

  std::string getDescription() const override {return "TypedAddTimeOptimalParameterization";}

  void adapt(const planning_scene::PlanningSceneConstPtr & scene,
    const planning_interface::MotionPlanRequest & request,planning_interface::MotionPlanResponse & response) const override
  {
    const bool had_path=static_cast<bool>(response.trajectory);
    delegate_->adapt(scene,request,response);
    tag_timing_failure(response.error_code,had_path);
  }

private:
  pluginlib::ClassLoader<planning_interface::PlanningResponseAdapter> loader_{"moveit_core",
    "planning_interface::PlanningResponseAdapter"};
  planning_interface::PlanningResponseAdapterPtr delegate_;
};
}  // namespace panda_manipulation_cpp

PLUGINLIB_EXPORT_CLASS(panda_manipulation_cpp::TypedAddTimeOptimalParameterization,
  planning_interface::PlanningResponseAdapter)
