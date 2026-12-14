#pragma once
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>

namespace panda_manipulation_cpp
{
// One admitted execution manager owner. Completion callbacks never capture this.
class OwnedExecuteServer
{
public:
  using Action=moveit_msgs::action::ExecuteTrajectory;
  using Handle=rclcpp_action::ServerGoalHandle<Action>;
  using Complete=std::function<void(int)>;
  using Start=std::function<bool(const Action::Goal &,Complete)>;
  OwnedExecuteServer(const rclcpp::Node::SharedPtr & node,Start start,std::function<void()> stop,
    std::function<bool()> available,const std::string & name="/execute_trajectory")
  :node_(node),start_(std::move(start)),stop_(std::move(stop)),available_(std::move(available))
  {
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    server_=rclcpp_action::create_server<Action>(node_,name,
      [this](const auto & id,const auto &) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (session_ || !available_()) {return rclcpp_action::GoalResponse::REJECT;}
        session_=std::make_shared<Session>();session_->id=id;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const auto & handle) {
        const auto session=current();
        if (!session || session->id!=handle->get_goal_id()) {return rclcpp_action::CancelResponse::REJECT;}
        std::lock_guard<std::mutex> lock(session->mutex);
        if (session->status || session->cancel_requested) {return rclcpp_action::CancelResponse::REJECT;}
        session->cancel_requested=true;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const auto & handle) {accepted(handle);},rcl_action_server_get_default_options(),group_);
    timer_=node_->create_wall_timer(std::chrono::milliseconds(10),[this](){tick();},group_);
  }
  ~OwnedExecuteServer()
  {
    timer_->cancel();
    const auto session=current();
    if (session) {try {stop_();} catch (const std::exception &) {}}
    server_.reset();timer_.reset();
  }
private:
  struct Session
  {
    std::mutex mutex;
    rclcpp_action::GoalUUID id{};
    std::shared_ptr<Handle> handle;
    std::optional<int> status;
    bool cancel_requested=false,stop_claimed=false;
  };
  std::shared_ptr<Session> current()
  {std::lock_guard<std::mutex> lock(mutex_);return session_;}
  void accepted(const std::shared_ptr<Handle> & handle)
  {
    const auto session=current();
    if (!session || session->id!=handle->get_goal_id()) {
      auto result=std::make_shared<Action::Result>();result->error_code.val=-4;handle->abort(result);return;
    }
    session->handle=handle;
    std::weak_ptr<Session> weak=session;
    const auto complete=[weak](int status) {
      if (const auto state=weak.lock()) {std::lock_guard<std::mutex> lock(state->mutex);state->status=status;}
    };
    try {if (!start_(*handle->get_goal(),complete)) {complete(-4);}}
    catch (const std::exception &) {complete(-4);}
  }
  void tick()
  {
    const auto session=current();
    if (!session || !session->handle) {return;}
    bool stop=false,cancel=false;std::optional<int> status;
    {
      std::lock_guard<std::mutex> lock(session->mutex);
      if (session->cancel_requested && !session->stop_claimed && !session->status) {
        session->stop_claimed=true;stop=true;
      }
    }
    if (stop) {
      try {stop_();}
      catch (const std::exception &) {std::lock_guard<std::mutex> lock(session->mutex);session->status=-4;}
    }
    {
      std::lock_guard<std::mutex> lock(session->mutex);
      status=session->status;cancel=session->cancel_requested;
    }
    if (!status) {return;}
    auto result=std::make_shared<Action::Result>();result->error_code.val=*status;
    if (cancel && *status==-7 && session->handle->is_canceling()) {session->handle->canceled(result);}
    else if (!cancel && *status==1) {session->handle->succeed(result);}
    else {if (cancel && *status==1) {result->error_code.val=-4;}session->handle->abort(result);}
    RCLCPP_INFO(node_->get_logger(),"owned_execute_trajectory_v1 terminal: cancel=%d, moveit_code=%d",cancel,result->error_code.val);
    std::lock_guard<std::mutex> lock(mutex_);
    if (session_==session) {session_.reset();}
  }
  rclcpp::Node::SharedPtr node_;
  Start start_;std::function<void()> stop_;std::function<bool()> available_;
  std::mutex mutex_;std::shared_ptr<Session> session_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
