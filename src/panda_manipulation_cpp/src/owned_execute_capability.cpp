#include "panda_manipulation_cpp/owned_execute_server.hpp"
#include <moveit/move_group/move_group_capability.hpp>
#include <moveit/moveit_cpp/moveit_cpp.hpp>
#include <moveit/trajectory_execution_manager/trajectory_execution_manager.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace panda_manipulation_cpp
{
class OwnedExecuteCapability : public move_group::MoveGroupCapability
{
public:
  OwnedExecuteCapability():MoveGroupCapability("owned_execute_trajectory_v1") {}
  void initialize() override
  {
    auto manager=context_->trajectory_execution_manager_;
    if (!manager) {throw std::runtime_error("owned execution requires trajectory execution manager");}
    server_=std::make_unique<OwnedExecuteServer>(context_->moveit_cpp_->getNode(),
      [manager](const OwnedExecuteServer::Action::Goal & goal,OwnedExecuteServer::Complete complete) {
        if (!manager->push(goal.trajectory,goal.controller_names)) {return false;}
        manager->execute([complete](const auto & status) {
          using moveit_controller_manager::ExecutionStatus;
          complete(status==ExecutionStatus::SUCCEEDED ? 1 : status==ExecutionStatus::PREEMPTED ? -7 :
            status==ExecutionStatus::TIMED_OUT ? -6 : -4);
        });
        return true;
      },[manager](){manager->stopExecution(true);},[manager](){return static_cast<bool>(manager);});
    RCLCPP_INFO(context_->moveit_cpp_->getNode()->get_logger(),"owned_execute_trajectory_v1 ready (isolated sole-manager-owner profile)");
  }
private:
  std::unique_ptr<OwnedExecuteServer> server_;
};
}
PLUGINLIB_EXPORT_CLASS(panda_manipulation_cpp::OwnedExecuteCapability,move_group::MoveGroupCapability)
