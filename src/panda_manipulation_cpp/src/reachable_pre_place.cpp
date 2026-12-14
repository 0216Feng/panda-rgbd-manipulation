#include "panda_manipulation_cpp/reachable_pre_place.hpp"
#include "panda_manipulation_cpp/shared_arm_timing.hpp"
#include "panda_manipulation_cpp/command_world_clearance.hpp"
#include "panda_manipulation_cpp/private_transfer_response.hpp"
#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <rclcpp/rclcpp.hpp>

namespace panda_manipulation_cpp {
ReachablePrePlace reachable_pre_place(const planning_scene::PlanningScene & scene,
  moveit::core::RobotState & state, const Eigen::Isometry3d & goal,
  std::chrono::steady_clock::time_point deadline)
{
  using Vector = Eigen::VectorXd;
  auto group = state.getJointModelGroup("panda_arm");
  if (!group || group->getVariableCount()!=7 || !goal.matrix().allFinite()) {
    throw std::invalid_argument("pre-place requires a finite seven-axis hand target");
  }
  const auto timing=arm_timing_spec("ATTACHED_TRANSFER");
  Vector q, low(7), high(7);
  state.copyJointGroupPositions(group,q);
  for (int i=0;i<7;++i) {
    const auto & b=state.getRobotModel()->getVariableBounds(group->getVariableNames()[i]);
    const double v=std::min(-b.min_velocity_,b.max_velocity_)*timing.velocity;
    const double a=std::min(-b.min_acceleration_,b.max_acceleration_)*timing.acceleration;
    if (!b.position_bounded_ || !b.velocity_bounded_ || !b.acceleration_bounded_ ||
        !std::isfinite(v) || !std::isfinite(a) || !(v>0 && a>0)) {
      throw std::invalid_argument("pre-place lacks bounded model limits");
    }
    constexpr double horizon=40.;
    const double reach=horizon<=2*v/a ? a*horizon*horizon/4 : v*(horizon-v/a);
    low[i]=std::max(b.min_position_,q[i]-reach); high[i]=std::min(b.max_position_,q[i]+reach);
  }
  auto set=[&](const Vector & x) {
    if (std::chrono::steady_clock::now()>=deadline) {throw std::runtime_error("pre-place seed time exhausted");}
    state.setJointGroupPositions(group,x); state.update();
  };
  auto residual=[&](const Vector & x)->Vector {
    set(x);
    const auto & hand=state.getGlobalLinkTransform("panda_hand");
    const Eigen::AngleAxisd rotation(goal.linear()*hand.linear().transpose());
    Vector e(6); e << goal.translation()-hand.translation(),rotation.axis()*rotation.angle();
    return e;
  };
  auto jacobian=[&](const Vector & x) {
    Eigen::MatrixXd j(6,7);
    for (int i=0;i<7;++i) {
      Vector plus=x,minus=x;
      plus[i]=std::min(high[i],x[i]+1.e-5); minus[i]=std::max(low[i],x[i]-1.e-5);
      if (!(plus[i]>minus[i])) {throw std::runtime_error("invalid pre-place finite difference");}
      const Vector first=residual(plus),second=residual(minus);
      j.col(i)=(first-second)/(plus[i]-minus[i]);
    }
    return j;
  };
  auto solve=[&](Vector & x) {
    for (int i=0;i<48;++i) {
      const Vector e=residual(x);
      if (e.head(3).norm()<1.e-6 && e.tail(3).norm()<1.e-6) {return true;}
      const auto j=jacobian(x);
      Vector delta=-j.transpose()*(j*j.transpose()+1.e-6*Eigen::MatrixXd::Identity(6,6)).ldlt().solve(e);
      if (!delta.allFinite()) {return false;}
      delta/=std::max(1.,delta.norm()/.12);
      const Vector next=(x+delta).cwiseMax(low).cwiseMin(high);
      if ((next-x).norm()<1.e-10) {return false;}
      x=next;
    }
    return false;
  };
  struct Contact {double depth; std::string pair;};
  CommandWorldClearance clearance(scene,"panda_arm",
    std::chrono::duration<double>(deadline-std::chrono::steady_clock::now()).count());
  auto inspect=[&](const Vector & x)->Contact {
    set(x);
    if (!state.satisfiesBounds()) {throw std::runtime_error("out-of-bounds pre-place candidate");}
    collision_detection::CollisionRequest query;
    query.contacts=true; query.max_contacts=32; query.max_contacts_per_pair=4;
    collision_detection::CollisionResult result; scene.checkCollision(query,result,state);
    if (!result.collision) {
      const auto gap=clearance.measure(state);
      if (gap.distance>=private_bounded_clearance_floor_m) {return {0.,{}};}
      return {private_bounded_clearance_floor_m-gap.distance,gap.robot_body+"/"+gap.world_object};
    }
    Contact worst={-1.,{}};
    for (const auto & [pair,contacts]:result.contacts) {
      for (const auto & c:contacts) {
        if (!std::isfinite(c.depth)) {throw std::runtime_error("invalid pre-place contact depth");}
        const auto deficit=private_bounded_clearance_floor_m+std::max(0.,c.depth);
        if (deficit>worst.depth) {worst={deficit,pair.first+"/"+pair.second};}
      }
    }
    if (worst.pair.empty()) {throw std::runtime_error("missing pre-place collision observations");}
    return worst;
  };
  ReachablePrePlace report;
  if (!solve(q)) {throw PrePlaceSeedRefused("bounded pre-place pose unreachable");}
  auto collision=inspect(q); report.contact=collision.pair;
  const double initial_deficit=collision.depth;
  const char * stopped="iteration_limit";
  bool plateau=false;
  unsigned probed=0,pose_matches=0;
  while (!collision.pair.empty() && report.corrections<12) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian(q),Eigen::ComputeFullV);
    if (svd.singularValues().minCoeff()<1.e-5) {stopped="singular";break;}
    const Vector axis=svd.matrixV().col(6);
    auto best=collision; Vector selected=q;
    for (const double sign:{-1.,1.}) {
      Vector next=(q+sign*.08*axis).cwiseMax(low).cwiseMin(high);
      ++probed;
      if (!solve(next)) {continue;}
      ++pose_matches;
      const auto c=inspect(next);
      if (c.pair.empty() || c.depth<best.depth-1.e-8) {best=c; selected=next;}
      if (c.pair.empty()) {break;}
    }
    if (best.pair==collision.pair && best.depth==collision.depth) {stopped="no_decrease";plateau=true;break;}
    q=selected; collision=best; ++report.corrections;
  }
  // Only the endpoint can be admitted. Colliding intermediate proposals are not waypoints.
  if (plateau && probed<24) {
    Eigen::JacobiSVD<Eigen::MatrixXd> initial(jacobian(q),Eigen::ComputeFullV);
    if (initial.singularValues().minCoeff()>=1.e-5) {
      const Vector axis=initial.matrixV().col(6);
      struct Branch {Vector point, direction; bool active; unsigned steps;};
      Branch branches[]={{q,-axis,true,0},{q,axis,true,0}};
      while (!collision.pair.empty() && probed<24 && (branches[0].active || branches[1].active)) {
        for (auto & b:branches) {
          if (!b.active || probed>=24) {continue;}
          Eigen::JacobiSVD<Eigen::MatrixXd> frame(jacobian(b.point),Eigen::ComputeFullV);
          if (frame.singularValues().minCoeff()<1.e-5) {b.active=false;continue;}
          Vector tangent=frame.matrixV().col(6);
          if (tangent.dot(b.direction)<0) {tangent=-tangent;}
          Vector next=(b.point+.08*tangent).cwiseMax(low).cwiseMin(high);
          ++probed;
          if (!solve(next) || tangent.dot(next-b.point)<.02) {b.active=false;continue;}
          ++pose_matches; ++b.steps;
          const auto c=inspect(next);
          b.direction=tangent; b.point=next;
          if (c.pair.empty() || c.depth<collision.depth) {collision=c; q=next;}
          if (c.pair.empty()) {report.corrections+=b.steps;break;}
        }
      }
      stopped=probed>=24?"branch_probe_limit":"branches_exhausted";
    }
  }
  if (!collision.pair.empty()) {
    const double margin=std::min((q-low).minCoeff(),(high-q).minCoeff());
    RCLCPP_INFO(rclcpp::get_logger("reachable_pre_place"),
      "PANDA_PRE_PLACE_REFUSED stop=%s pair=%s corrections=%u probes=%u pose_matches=%u initial_deficit_m=%.12g final_deficit_m=%.12g box_margin_rad=%.12g",
      stopped,collision.pair.c_str(),report.corrections,probed,pose_matches,initial_deficit,collision.depth,margin);
    throw PrePlaceSeedRefused("bounded pre-place contact: "+collision.pair);
  }
  set(q);
  return report;
}
}
