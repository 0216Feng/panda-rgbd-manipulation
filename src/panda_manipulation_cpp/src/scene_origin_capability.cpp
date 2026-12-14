#include "panda_manipulation_cpp/srv/read_scene_origin.hpp"
#include "panda_manipulation_cpp/scene_origin_clock.hpp"
#include "panda_manipulation_cpp/transfer_scene_permission.hpp"
#include <moveit/move_group/move_group_capability.hpp>
#include <moveit/moveit_cpp/moveit_cpp.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string_view>
#include <thread>

namespace panda_manipulation_cpp
{
class SceneOriginCapability : public move_group::MoveGroupCapability
{
  using Query=srv::ReadSceneOrigin;
  using Refresh=std_srvs::srv::Trigger;
  using Clock=std::chrono::steady_clock;
  static constexpr auto STARTUP_ENDPOINT = "/move_group/request_startup_scene_publication";
  static constexpr auto REFRESH_ENDPOINT = "/move_group/request_held_transfer_scene_publication";

public:
  SceneOriginCapability():MoveGroupCapability("measured_scene_origin_v1") {}
  void initialize() override
  {
    const auto node=context_->moveit_cpp_->getNode();
    const auto psm=context_->moveit_cpp_->getPlanningSceneMonitorNonConst();
    service_=node->create_service<Query>("/move_group/read_scene_origin",
      [node,psm](const Query::Request::SharedPtr req,Query::Response::SharedPtr res) {
        const auto start=Clock::now();
        res->producer=node->get_fully_qualified_name();
        res->requested_stamp_ns=req->minimum_joint_stamp_ns;
        res->ros_start_ns=node->now().nanoseconds();
        try {
          res->origin_servers=node->count_services("/move_group/read_scene_origin");
          res->standard_servers=node->count_services("/get_planning_scene");
          if (res->origin_servers!=1 || res->standard_servers!=1) {
            throw std::runtime_error("nonunique scene service endpoint count");
          }
          if (res->requested_stamp_ns<=0 || res->ros_start_ns<res->requested_stamp_ns ||
              res->ros_start_ns-res->requested_stamp_ns>150000000) {
            throw std::runtime_error("feedback watermark outside freshness budget");
          }
          const auto monitor=psm->getStateMonitor();
          if (!monitor || !monitor->isActive() || !monitor->haveCompleteState()) {
            throw std::runtime_error("inactive or incomplete move_group joint monitor");
          }
          res->monitored_topic=monitor->getMonitoredTopic();
          if (res->monitored_topic!="/joint_states") {throw std::runtime_error("wrong joint monitor topic");}
          res->joint_names={"panda_joint1","panda_joint2","panda_joint3","panda_joint4","panda_joint5",
            "panda_joint6","panda_joint7","panda_finger_joint1","panda_finger_joint2"};
          const auto positions=[&](const moveit::core::RobotState & state) {
            std::vector<double> q;
            for (const auto & name:res->joint_names) {
              const auto value=state.getVariablePosition(name);
              if (!std::isfinite(value)) {throw std::runtime_error("nonfinite producer joint");}
              q.push_back(value);
            }
            return q;
          };
          auto first=monitor->getCurrentStateAndTime();
          const auto observed_clock=node->now().nanoseconds();
          if (observed_clock<res->ros_start_ns) {throw std::runtime_error("inconsistent producer clock");}
          const auto required_clock=first.second.nanoseconds();
          if (required_clock>observed_clock &&
              required_clock-observed_clock>scene_origin_client_one_tick_ns &&
              node->get_clock()->ros_time_is_active()) {
            // Do not serialize a scene against a future monitor cut. The clock must really catch up.
            const auto deadline=start+scene_origin_clock_observation_window;
            const auto confirmed=confirm_scene_origin_clock(required_clock,observed_clock,
              [&]() -> std::optional<std::int64_t> {
                const auto now=Clock::now();
                if (now>=deadline) {return std::nullopt;}
                std::this_thread::sleep_until(std::min(deadline,now+std::chrono::milliseconds(1)));
                if (Clock::now()>=deadline) {return std::nullopt;}
                return node->now().nanoseconds();
              });
            if (!confirmed) {throw std::runtime_error("inconsistent producer clock");}
            first=monitor->getCurrentStateAndTime();
            const auto fresh_clock=node->now().nanoseconds();
            if (fresh_clock<*confirmed || first.second.nanoseconds()<required_clock ||
                first.second.nanoseconds()>fresh_clock || fresh_clock-res->requested_stamp_ns>150000000) {
              throw std::runtime_error("inconsistent producer clock");
            }
          }
          res->monitor_before_ns=first.second.nanoseconds();res->monitor_before=positions(*first.first);
          {
            planning_scene_monitor::LockedPlanningSceneRO scene(psm);
            res->cache_before=positions(scene->getCurrentState());
          }
          // Never supply joint values to MoveIt. Only flush its already received state.
          if (res->monitor_before_ns>=res->requested_stamp_ns) {
            res->synchronized=psm->waitForCurrentRobotState(
              rclcpp::Time(res->requested_stamp_ns,node->get_clock()->get_clock_type()),0.);
          }
          psm->updateFrameTransforms();
          {
            planning_scene_monitor::LockedPlanningSceneRO scene(psm);
            moveit_msgs::msg::PlanningSceneComponents components;components.components=1023;
            scene->getPlanningSceneMsg(res->scene,components);
          }
          const auto last=monitor->getCurrentStateAndTime();
          res->monitor_after_ns=last.second.nanoseconds();res->monitor_after=positions(*last.first);
          res->ros_end_ns=node->now().nanoseconds();
          if (res->monitor_after_ns<res->monitor_before_ns || res->monitor_after_ns>res->ros_end_ns ||
              res->ros_end_ns<res->ros_start_ns) {throw std::runtime_error("inconsistent producer clock");}
          res->valid=true;
        } catch (const std::exception & error) {res->reason=error.what();}
        res->wall_s=std::chrono::duration<double>(Clock::now()-start).count();
      });
    // Exercise the actual monitor transport before the first pick. This endpoint
    // cannot authorize a trajectory or republish an attached payload.
    startup_ = node->create_service<Refresh>(STARTUP_ENDPOINT,
      [node, psm](const Refresh::Request::SharedPtr, Refresh::Response::SharedPtr response) {
        if (std::string_view(node->get_fully_qualified_name()) != "/move_group" ||
            node->count_services(STARTUP_ENDPOINT) != 1 ||
            node->count_publishers("/monitored_planning_scene") != 1) {
          response->message = "startup publication authority is not unique";
          return;
        }
        planning_scene_monitor::LockedPlanningSceneRO scene(psm);
        if (scene->getCurrentState().hasAttachedBody("target_cube") ||
            !scene->getWorld()->hasObject("table") || !scene->getWorld()->hasObject("obstacle_block")) {
          response->message = "startup requires the unloaded static workcell";
          return;
        }
        psm->triggerSceneUpdateEvent(planning_scene_monitor::PlanningSceneMonitor::UPDATE_SCENE);
        response->success = true;
        response->message = "startup scene queued";
      });
    refresh_=node->create_service<Refresh>(REFRESH_ENDPOINT,
      [node,psm](const Refresh::Request::SharedPtr,Refresh::Response::SharedPtr res) {
        if (std::string_view(node->get_fully_qualified_name())!="/move_group" ||
            node->count_services(REFRESH_ENDPOINT)!=1 ||
            node->count_publishers("/monitored_planning_scene")!=1) {
          res->message="scene publication authority is not unique";
          return;
        }
        {
          planning_scene_monitor::LockedPlanningSceneRO scene(psm);
          const auto payload=scene->getCurrentState().getAttachedBody("target_cube");
          if (!payload || payload->getAttachedLinkName()!="panda_hand" || !scene->getWorld()->hasObject("table")) {
            res->message="scene lacks the committed transfer geometry";
            return;
          }
          if (!transfer_support_contact_forbidden(scene->getAllowedCollisionMatrix())) {
            res->message="scene is not in the committed transfer phase";
            return;
          }
          // Queue under the scene lock so the publisher cannot clear a newly queued update.
          psm->triggerSceneUpdateEvent(planning_scene_monitor::PlanningSceneMonitor::UPDATE_SCENE);
        }
        res->success=true;
        res->message="full scene publication requested";
      });
    RCLCPP_INFO(node->get_logger(),"measured_scene_origin_v1 ready on authoritative move_group monitor");
  }
private:
  rclcpp::Service<Query>::SharedPtr service_;
  rclcpp::Service<Refresh>::SharedPtr refresh_;
  rclcpp::Service<Refresh>::SharedPtr startup_;
};
}
PLUGINLIB_EXPORT_CLASS(panda_manipulation_cpp::SceneOriginCapability,move_group::MoveGroupCapability)
