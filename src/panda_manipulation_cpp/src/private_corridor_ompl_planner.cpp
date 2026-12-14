#include "panda_manipulation_cpp/private_corridor_sampler.hpp"
#include "panda_manipulation_cpp/private_transfer_response.hpp"
#include "panda_manipulation_cpp/private_bounded_joint_search.hpp"
#include "panda_manipulation_cpp/ompl_response_timing.hpp"
#include <moveit/planning_interface/planning_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace panda_manipulation_cpp
{
namespace
{
class CorridorContext final : public planning_interface::PlanningContext
{
public:
  CorridorContext(ompl_interface::ModelBasedPlanningContextPtr context,std::shared_ptr<SamplerCounts> counts,
    rclcpp::Logger logger)
  : PlanningContext(context->getName(),context->getGroupName()),context_(std::move(context)),
    counts_(std::move(counts)),logger_(logger)
  {
    setPlanningScene(context_->getPlanningScene());
    setMotionPlanRequest(context_->getMotionPlanRequest());
  }

  void solve(planning_interface::MotionPlanResponse & result) override
  {
    context_->solve(result);
    if (!record() && result.error_code.val==moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      result.error_code=moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      result.trajectory.reset();
    }
  }

  void solve(planning_interface::MotionPlanDetailedResponse & result) override
  {
    context_->solve(result);
    if (!record() && result.error_code.val==moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      result.error_code.val=moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      result.trajectory.clear();
    }
  }

  bool terminate() override {return context_->terminate();}
  void clear() override {context_->clear();}

private:
  bool record() const
  {
    const auto attempts=counts_->attempts.load();
    const auto accepted=counts_->accepted.load();
    const auto fallback=counts_->fallback.load();
    RCLCPP_INFO(logger_,"PANDA_PRIVATE_CORRIDOR {\"policy\":\"private_loaded_corridor_sampling_v1\",\"effective_planner\":\"%s\",\"attempts\":%zu,\"accepted\":%zu,\"stock_fallback\":%zu,\"original_validity_retained\":true}",
      sparse_transfer_planner,attempts,accepted,fallback);
    return attempts>0 && accepted<=attempts;
  }

  ompl_interface::ModelBasedPlanningContextPtr context_;
  std::shared_ptr<SamplerCounts> counts_;
  rclcpp::Logger logger_;
};
}  // namespace

class PrivateTransferOmplPlanner : public planning_interface::PlannerManager
{
public:
  explicit PrivateTransferOmplPlanner(bool bounded) : bounded_(bounded) {}

  bool initialize(const moveit::core::RobotModelConstPtr & model,const rclcpp::Node::SharedPtr & node,
    const std::string & ns) override
  {
    logger_=node->get_logger();
    try {
      if (std::string(node->get_name())!="payload_prediction_server" || ns!="ompl" ||
          node->get_parameter(private_corridor_sampling_parameter).as_bool()==bounded_ ||
          node->get_parameter(private_bounded_joint_parameter).as_bool()!=bounded_ ||
          !node->get_parameter(private_sparse_transfer_parameter).as_bool()) {
        throw std::invalid_argument("transfer search is only for the opted-in private sparse prediction service");
      }
      clearance_screen_=node->get_parameter(private_bounded_clearance_parameter).as_bool();
      if (clearance_screen_ && !bounded_) {throw std::invalid_argument("clearance screen needs bounded joint search");}
      loader_=std::make_unique<pluginlib::ClassLoader<planning_interface::PlannerManager>>(
        "moveit_core","planning_interface::PlannerManager");
      stock_=loader_->createSharedInstance(stock_ompl_plugin);
      if (!stock_->initialize(model,node,ns)) {return false;}
      PlannerManager::setPlannerConfigurations(stock_->getPlannerConfigurations());
      return true;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger_,"Private transfer OMPL initialization: %s",error.what());return false;
    }
  }

  std::string getDescription() const override {return bounded_?"Private bounded joint OMPL":"Private corridor OMPL";}
  bool canServiceRequest(const planning_interface::MotionPlanRequest & request) const override
  {return stock_ && stock_->canServiceRequest(request);}
  void getPlanningAlgorithms(std::vector<std::string> & algorithms) const override
  {if (stock_) {stock_->getPlanningAlgorithms(algorithms);} else {algorithms.clear();}}
  void setPlannerConfigurations(const planning_interface::PlannerConfigurationMap & configs) override
  {
    stock_->setPlannerConfigurations(configs);
    PlannerManager::setPlannerConfigurations(stock_->getPlannerConfigurations());
  }

  planning_interface::PlanningContextPtr getPlanningContext(const planning_scene::PlanningSceneConstPtr & scene,
    const planning_interface::MotionPlanRequest & request,moveit_msgs::msg::MoveItErrorCodes & error) const override
  {
    if (!canServiceRequest(request)) {error.val=moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;return {};}
    if (request.planner_id!=sparse_transfer_planner) {return stock_->getPlanningContext(scene,request,error);}
    try {
      auto original=request;original.planner_id="RRTConnectkConfigDefault";
      const auto * payload=scene->getCurrentState().getAttachedBody("target_cube");
      if (!use_sparse_transfer_response(true,"ATTACHED_TRANSFER",original) || !payload ||
          payload->getAttachedLinkName()!="panda_hand" || request.num_planning_attempts!=1) {
        throw std::invalid_argument("private search requires the owned constrained joint transfer");
      }
      if (bounded_) {
        const auto & settings=stock_->getPlannerConfigurations().at(sparse_transfer_configuration).config;
        const auto edge=verify_ompl_manager_edge_fraction(settings.at("longest_valid_segment_fraction"),ompl_edge_fraction_limit);
        error.val=moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
        return std::make_shared<PrivateBoundedJointContext>(scene,request,edge,logger_,clearance_screen_);
      }
      auto context=stock_->getPlanningContext(scene,request,error);
      if (!context) {return {};}
      auto ompl=std::dynamic_pointer_cast<ompl_interface::ModelBasedPlanningContext>(context);
      if (!ompl || ompl->getSpecification().constrained_state_space_) {
        throw std::invalid_argument("corridor sampler requires stock joint model space");
      }
      const auto bias=corridor_bias(*scene,ompl->getCompleteInitialRobotState(),request);
      auto setup=ompl->getOMPLSimpleSetup();
      auto goal=std::dynamic_pointer_cast<ompl::base::GoalLazySamples>(setup->getProblemDefinition()->getGoal());
      if (goal) {goal->stopSampling();}
      auto counts=std::make_shared<SamplerCounts>();
      auto * owner=ompl.get();
      // The context owns the allocator; capturing a shared context here would form a cycle.
      setup->getStateSpace()->setStateSamplerAllocator([owner,original=request.path_constraints,bias,counts](const ompl::base::StateSpace *) {
        return std::make_shared<MixedCorridorSampler>(*owner,original,bias,counts);
      });
      return std::make_shared<CorridorContext>(ompl,counts,logger_);
    } catch (const std::exception & failure) {
      RCLCPP_ERROR(logger_,"Private transfer OMPL admission: %s",failure.what());
      error.val=moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;return {};
    }
  }

private:
  const bool bounded_;
  bool clearance_screen_=false;
  rclcpp::Logger logger_=rclcpp::get_logger("private_corridor_ompl");
  std::unique_ptr<pluginlib::ClassLoader<planning_interface::PlannerManager>> loader_;
  planning_interface::PlannerManagerPtr stock_;
};
class PrivateCorridorOmplPlanner final : public PrivateTransferOmplPlanner
{
public:
  PrivateCorridorOmplPlanner() : PrivateTransferOmplPlanner(false) {}
};
class PrivateBoundedJointOmplPlanner final : public PrivateTransferOmplPlanner
{
public:
  PrivateBoundedJointOmplPlanner() : PrivateTransferOmplPlanner(true) {}
};
}  // namespace panda_manipulation_cpp

PLUGINLIB_EXPORT_CLASS(panda_manipulation_cpp::PrivateCorridorOmplPlanner,planning_interface::PlannerManager)
PLUGINLIB_EXPORT_CLASS(panda_manipulation_cpp::PrivateBoundedJointOmplPlanner,planning_interface::PlannerManager)
