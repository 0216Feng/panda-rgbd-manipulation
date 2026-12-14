#include "panda_manipulation_cpp/payload_prediction_scene.hpp"
#include "panda_manipulation_cpp/command_world_clearance.hpp"
#include "panda_manipulation_cpp/srv/evaluate_payload_prediction.hpp"
#include "panda_manipulation_cpp/shared_arm_timing.hpp"
#include "panda_manipulation_cpp/transfer_spline_guard.hpp"
#include "panda_manipulation_cpp/translation_envelope.hpp"
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <rclcpp/serialization.hpp>
#include <fstream>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <sstream>
#include <vector>

template<class Message> Message read_cdr(const std::string & path)
{
  std::ifstream input(path, std::ios::binary);
  const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(input)), {});
  if (bytes.empty() || bytes.size() > 10000000) {throw std::runtime_error("invalid CDR input");}
  rclcpp::SerializedMessage buffer(bytes.size());
  auto & raw = buffer.get_rcl_serialized_message();
  std::copy(bytes.begin(), bytes.end(), raw.buffer);
  raw.buffer_length = bytes.size();
  Message message;
  rclcpp::Serialization<Message>().deserialize_message(&buffer, &message);
  return message;
}

using Query = panda_manipulation_cpp::srv::EvaluatePayloadPrediction;

void inspect_transfer_spline(const std::string & id, const std::string & prefix,
  const rclcpp::Node & node, const planning_scene::PlanningScene & scene, const Query::Request & request,
  bool level_segment = false, bool short_descent = false, bool calibrated_segment=false)
{
  using namespace panda_manipulation_cpp;
  const auto path = read_cdr<trajectory_msgs::msg::JointTrajectory>(prefix + id + "-spline.cdr");
  const auto * group = scene.getRobotModel()->getJointModelGroup("panda_arm");
  if (!group || path.joint_names != group->getVariableNames() || path.points.size() > 1024 ||
    path.points.size() < 2 || transfer_spline_time_ns(path.points.back()) > 30000000000LL) {
    throw std::invalid_argument("transfer spline exceeds diagnostic point or time cap");
  }
  const bool descent = request.phase == "ATTACHED_DESCENT";
  const bool lift = request.phase == "ATTACHED_LIFT";
  const bool carry = request.phase=="ATTACHED_TRANSFER" && request.mode==Query::Request::CARTESIAN;
  const auto scale = arm_timing_spec(request.phase);
  std::array<TransferSplineLimits, 7> limits{};
  for (std::size_t j = 0; j < limits.size(); ++j) {
    const auto & name = path.joint_names[j];
    const auto & bounds = scene.getRobotModel()->getVariableBounds(name);
    const auto key = "robot_description_planning.joint_limits." + name;
    if (!bounds.position_bounded_ || !bounds.velocity_bounded_ || !bounds.acceleration_bounded_ ||
      !node.get_parameter(key + ".has_jerk_limits").as_bool()) {
      throw std::invalid_argument("transfer spline limits unavailable");
    }
    limits[j] = {bounds.min_position_, bounds.max_position_, bounds.max_velocity_ * scale.velocity,
      bounds.max_acceleration_ * ((lift || carry) ? std::min(scale.acceleration,request.acceleration_scaling) : scale.acceleration),
      node.get_parameter(key + ".max_jerk").as_double()};
  }
  try {
    verify_transfer_spline(path, limits, [](){});
  } catch (const std::exception & error) {
    std::cout << "SPLINE " << id << " REFUSED " << error.what() << '\n';
    return;
  }
  auto state = scene.getCurrentState();
  for (std::size_t j = 0; j < limits.size(); ++j) {
    if (std::abs(state.getVariablePosition(path.joint_names[j]) - path.points.front().positions[j]) > 1e-9) {
      throw std::invalid_argument("transfer spline does not start at archived joints");
    }
  }
  CommandWorldClearance clearance(scene, "panda_arm");
  unsigned collisions = 0, samples = 0;
  double position_error = 0., angle_error = 0.;
  Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
  const auto tool=[&]() -> Eigen::Isometry3d {
    return state.getGlobalLinkTransform("panda_link0").inverse()*state.getGlobalLinkTransform("panda_hand");
  };
  const Eigen::Isometry3d origin=tool();
  Eigen::Vector3d corner=origin.translation();
  if (carry) {
    if (request.waypoints.empty() || request.waypoints.size()>2 || request.header.frame_id!="panda_link0") {
      throw std::invalid_argument("expected a direct or rise-and-cross base-frame carry");
    }
    const auto raised=readback_pose(request.waypoints.front());
    corner=raised.translation();goal=readback_pose(request.waypoints.back());
    const auto delta=goal.translation()-origin.translation();
    const bool wrong_route=level_segment ?
      (request.waypoints.size()!=1 || std::abs(delta.z())>.002 || delta.head<2>().norm()<.01 || delta.norm()>.15) :
      ((request.waypoints.size()==2 && (corner-origin.translation()-Eigen::Vector3d(0.,0.,.15)).norm()>1e-6) ||
       std::abs(delta.z()-.15)>1e-6 || delta.head<2>().norm()<.25);
    if (calibrated_segment) {
      if (request.waypoints.size()!=1 || delta.norm()<.005 || delta.norm()>.15 || std::abs(delta.z())>.012 ||
          Eigen::Quaterniond(origin.linear()).angularDistance(Eigen::Quaterniond(goal.linear()))>.14) {
        throw std::invalid_argument("outside calibrated transfer envelope differs");
      }
    } else if (wrong_route ||
      Eigen::Quaterniond(origin.linear()).angularDistance(Eigen::Quaterniond(raised.linear()))>1e-6 ||
      Eigen::Quaterniond(origin.linear()).angularDistance(Eigen::Quaterniond(goal.linear()))>1e-6) {
      throw std::invalid_argument("unexpected high pre-place route");
    }
  }
  if (descent || lift) {
    if (request.waypoints.size() != 1 || request.header.frame_id != "panda_link0") {
      throw std::invalid_argument("descent spline requires one fixed Panda-base goal");
    }
    goal = readback_pose(request.waypoints.front());
    if (descent && (std::any_of(path.points.front().accelerations.begin(), path.points.front().accelerations.end(),
      [](double a){return a != 0.;}) ||
      std::any_of(path.points.back().accelerations.begin(), path.points.back().accelerations.end(),
      [](double a){return a != 0.;}))) {
      throw std::invalid_argument("descent diagnostic requires rest-to-rest acceleration");
    }
  }
  const bool bounded_segment=level_segment || short_descent || calibrated_segment;
  const Eigen::Vector3d section=goal.translation()-origin.translation();
  if (short_descent && ((section-Eigen::Vector3d(0.,0.,-.02)).norm()>1e-5 ||
      Eigen::Quaterniond(origin.linear()).angularDistance(Eigen::Quaterniond(goal.linear()))>1e-5)) {
    throw std::invalid_argument("expected one vertical 20 mm outside descent stage");
  }
  double furthest=0.,backtrack=0.,segment_error=0.;
  const auto sample = [&](const double * values) {
    ++samples;
    state.setJointGroupPositions(group, values);
    state.update();
    if (!state.satisfiesBounds() || scene.isStateColliding(state)) {++collisions;}
    else {clearance.observe(state);}
    if (bounded_segment) {
      const Eigen::Vector3d travel=tool().translation()-origin.translation();
      const double along=travel.dot(section)/section.norm();
      backtrack=std::max(backtrack,furthest-along);
      furthest=std::max(furthest,along);
      segment_error=std::max(segment_error,(travel-section.normalized()*std::clamp(along,0.,section.norm())).norm());
    }
    if (carry) {
      const auto hand=tool();
      const auto segment_distance=[&](const Eigen::Vector3d & a,const Eigen::Vector3d & b) {
        const Eigen::Vector3d d=b-a, e=hand.translation()-a;
        return (e-d*std::clamp(e.dot(d)/d.squaredNorm(),0.,1.)).norm();
      };
      const double offset=request.waypoints.size()==1 ? segment_distance(origin.translation(),goal.translation()) :
        std::min(segment_distance(origin.translation(),corner),segment_distance(corner,goal.translation()));
      position_error=std::max(position_error,offset);
      const double t=std::clamp((hand.translation()-origin.translation()).dot(section)/section.squaredNorm(),0.,1.);
      const Eigen::Quaterniond expected=calibrated_segment?Eigen::Quaterniond(origin.linear()).slerp(t,Eigen::Quaterniond(goal.linear())):
        Eigen::Quaterniond(origin.linear());
      angle_error=std::max(angle_error,Eigen::Quaterniond(hand.linear()).angularDistance(expected));
    } else if (descent || lift) {
      const Eigen::Isometry3d hand = state.getGlobalLinkTransform("panda_link0").inverse() *
        state.getGlobalLinkTransform("panda_hand");
      Eigen::Vector3d nearest = goal.translation();
      nearest.z() = lift ? std::clamp(hand.translation().z(),goal.translation().z()-.030,goal.translation().z()) :
        std::clamp(hand.translation().z(), goal.translation().z(), goal.translation().z()+.12);
      position_error = std::max(position_error, (hand.translation()-nearest).norm());
      angle_error = std::max(angle_error, Eigen::Quaterniond(hand.linear()).angularDistance(
        Eigen::Quaterniond(goal.linear())));
    }
  };
  sample(path.points.front().positions.data());
  for (std::size_t i = 1; i < path.points.size(); ++i) {
    const auto midpoint = transfer_spline_midpoint(path.points[i-1], path.points[i]);
    sample(midpoint.data());
    sample(path.points[i].positions.data());
  }
  std::cout << "SPLINE " << id << " SAMPLED " << samples << ' ' << collisions;
  if (samples == collisions) {std::cout << " NA NA NA\n"; return;}
  const auto & minimum = clearance.report();
  std::cout << ' ' << std::setprecision(17) << minimum.distance << ' ' << minimum.robot_body <<
    ' ' << minimum.world_object << '\n';
  if (descent || lift) {
    std::cout << (lift ? "LIFT_FK " : "DESCENT_FK ") << id << ' ' << position_error << ' ' << angle_error << '\n';
  }
  if (carry) {
    std::cout << "CARRY_FK " << id << ' ' << position_error << ' ' << angle_error << ' '
              << (tool().translation()-goal.translation()).norm() << '\n';
  }
  if (bounded_segment) {
    std::cout << "OUTSIDE_PROGRESS " << id << ' ' << backtrack << ' ' << segment_error << ' '
              << (tool().translation()-goal.translation()).norm() << '\n';
  }
}

void inspect_grasp(const std::string & id, const Query::Request & request,
  const planning_scene::PlanningSceneConstPtr & base, const moveit_msgs::msg::PlanningScene & raw,
  bool sweep = false)
{
  using namespace panda_manipulation_cpp;
  auto state = request.start_state;
  state.attached_collision_objects.clear();
  const auto target = readback_ownership(raw);
  if (target.attachment || target.object->header.frame_id != "world") {
    throw std::invalid_argument("expected observed world target");
  }
  auto scene = payload_prediction_scene(base, state, *target.object, "READY_WORLD", "APPROACH_WORLD");
  auto robot = scene->getCurrentState();
  const auto goal = readback_pose(request.waypoints.front());
  const Eigen::Isometry3d hand = robot.getGlobalLinkTransform("panda_link0").inverse() *
    robot.getGlobalLinkTransform("panda_hand");
  const double pos = (hand.translation()-goal.translation()).norm();
  const double rot = Eigen::Quaterniond(hand.linear()).angularDistance(Eigen::Quaterniond(goal.linear()));
  const Eigen::Isometry3d from_hand = robot.getGlobalLinkTransform("panda_hand") * readback_box(request.payload);
  const auto actual_object = readback_box(*target.object);
  if ((from_hand.translation()-actual_object.translation()).norm() > 2e-5 ||
    Eigen::Quaterniond(from_hand.linear()).angularDistance(Eigen::Quaterniond(actual_object.linear())) > 2e-5) {
    throw std::runtime_error("grasp does not reproduce the observed world object");
  }
  auto disallow_contact = scene->getAllowedCollisionMatrix();
  for (const char * name : {"panda_leftfinger", "panda_rightfinger"}) {
    disallow_contact.setEntry("target_cube", name, false);
  }
  std::vector<double> openings{.035, .024};
  if (sweep) {
    openings.clear();
    for (int step = 80; step >= 48; --step) {
      openings.push_back(step * .0005);
    }
  }
  for (const double opening : openings) {
    for (const char * name : {"panda_finger_joint1", "panda_finger_joint2"}) {
      robot.setVariablePosition(name, opening);
    }
    robot.update();
    if (!robot.satisfiesBounds()) {throw std::runtime_error("hand state exceeds model limits");}
    const bool unintended = scene->isStateColliding(robot);
    collision_detection::CollisionRequest query;
    query.contacts = true;
    query.max_contacts = 16;
    query.max_contacts_per_pair = 4;
    collision_detection::CollisionResult result;
    scene->checkCollision(query, result, robot, disallow_contact);
    std::cout << "GRASP " << id << ' ' << std::setprecision(17) << opening << ' '
              << pos << ' ' << rot << ' ' << unintended;
    for (const auto & pair : result.contacts) {
      std::cout << ' ' << pair.first.first << '/' << pair.first.second;
    }
    std::cout << '\n';
  }
}

void inspect_released_start(const std::string & id, const Query::Request & request,
  const planning_scene::PlanningSceneConstPtr & base, const planning_scene::PlanningScene & loaded,
  bool measured = false)
{
  using namespace panda_manipulation_cpp;
  const auto & state = loaded.getCurrentState();
  const Eigen::Isometry3d object = state.getGlobalLinkTransform("panda_link0").inverse() *
    state.getGlobalLinkTransform("panda_hand") * readback_box(request.payload);
  auto payload = request.payload;
  payload.header.frame_id = "panda_link0";
  payload.pose = geometry_msgs::msg::Pose();
  payload.pose.orientation.w = 1.;
  auto & pose = payload.primitive_poses.front();
  const Eigen::Quaterniond q(object.linear());
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  pose.position.x = object.translation().x();
  pose.position.y = object.translation().y();
  pose.position.z = object.translation().z();
  auto opened = request.start_state;
  opened.attached_collision_objects.clear();
  unsigned int fingers = 0;
  for (std::size_t i = 0; i < opened.joint_state.name.size(); ++i) {
    const auto & name = opened.joint_state.name[i];
    if (name == "panda_finger_joint1" || name == "panda_finger_joint2") {
      if (!std::isfinite(opened.joint_state.position[i]) || (measured ?
        std::abs(opened.joint_state.position[i]-.024)>.004 : opened.joint_state.position[i] != .024)) {
        throw std::invalid_argument("unexpected loaded finger position");
      }
      opened.joint_state.position[i] = .035;
      ++fingers;
    }
  }
  if (fingers != 2) {throw std::invalid_argument("expected two opened fingers");}
  const auto scene = payload_prediction_scene(base, opened, payload, "READY_WORLD", "RELEASED_CLEARANCE");
  const auto & start = scene->getCurrentState();
  std::cout << "RELEASE " << id << ' ' << std::setprecision(17)
            << pose.position.x << ' ' << pose.position.y << ' ' << pose.position.z;
  if (scene->isStateColliding(start)) {
    std::cout << " COLLISION NA NA NA\n";
    return;
  }
  CommandWorldClearance clearance(*scene, "panda_arm");
  clearance.observe(start);
  const auto & close = clearance.report();
  std::cout << " CLEAR " << close.distance << ' ' << close.robot_body << ' ' << close.world_object << '\n';
}

void inspect_edge(const std::string & id, const Query::Request & a, const Query::Request & b,
  const planning_scene::PlanningScene & scene, bool grasp_path = false, bool vertical_open = false, bool bisector = false,
  bool recenter = false, bool redundant_descent = false)
{
  auto end = b.start_state;
  const auto & q = a.start_state.joint_state.position;
  const auto & p = b.start_state.joint_state.position;
  if (q.size() != p.size() || end.joint_state.name != a.start_state.joint_state.name) {
    throw std::invalid_argument("edge joint inventory differs");
  }
  end.joint_state.position = q;
  auto same = b;
  same.start_state = end;
  same.waypoints = a.waypoints;
  if (same != a || b.waypoints.size() != 1) {throw std::invalid_argument("edge request scope differs");}
  const auto & from = a.waypoints.front();
  const auto & to = b.waypoints.front();
  const Eigen::Vector3d origin(from.position.x, from.position.y, from.position.z);
  const Eigen::Vector3d delta = Eigen::Vector3d(to.position.x,to.position.y,to.position.z)-origin;
  const Eigen::Quaterniond orientation(from.orientation.w, from.orientation.x,
    from.orientation.y, from.orientation.z);
  Eigen::Vector3d expected(0., 0., .001);
  if (bisector) {
    const Eigen::Vector3d sum=Eigen::Vector3d::UnitZ()+orientation*Eigen::Vector3d(0.,0.,-1.);
    if (sum.norm()<1.e-6) {throw std::invalid_argument("undefined bisector approach");}
    expected=.001*sum.normalized();
  }
  if (grasp_path && a.phase == "READY_WORLD" && !vertical_open) {expected = orientation * Eigen::Vector3d(0.,0.,-.001);}
  const bool wrong_step = redundant_descent ? (delta.z()>1e-10 || delta.head<2>().norm()>.00001 || delta.norm()>.001000001) :
    recenter ? (delta.norm() <= 0. || delta.norm() > .001000001) : (delta-expected).norm() > 1e-10;
  if (to.orientation != from.orientation || !delta.allFinite() || wrong_step) {
    throw std::invalid_argument("edge does not match the original Cartesian target");
  }
  auto state = scene.getCurrentState();
  double max_delta = 0.;
  for (std::size_t i = 0; i < q.size(); ++i) {
    if (!std::isfinite(q[i]) || !std::isfinite(p[i])) {throw std::invalid_argument("nonfinite edge");}
    const auto & name = a.start_state.joint_state.name[i];
    if (name == "panda_finger_joint1" || name == "panda_finger_joint2") {
      if (q[i] != p[i] || (recenter ? std::abs(q[i]-.04)>.00005 :
          grasp_path && q[i] != (vertical_open ? .04 : a.phase == "READY_WORLD" ? .035 : .024))) {
        throw std::invalid_argument("edge finger goal differs");
      }
    }
    max_delta = std::max(max_delta, std::abs(q[i]-p[i]));
  }
  if (max_delta > .03) {throw std::invalid_argument("edge violates original joint step cap");}
  const auto divisions = std::max(4, static_cast<int>(std::ceil(max_delta / .001)));
  panda_manipulation_cpp::CommandWorldClearance clearance(scene, "panda_arm");
  int collisions = 0;
  double position = 0., rotation = 0.;
  for (int i = 0; i <= divisions; ++i) {
    const double t = static_cast<double>(i)/divisions;
    for (std::size_t k = 0; k < q.size(); ++k) {
      state.setVariablePosition(a.start_state.joint_state.name[k], q[k] + t*(p[k]-q[k]));
    }
    state.update();
    if (!state.satisfiesBounds()) {throw std::runtime_error("interpolated state outside limits");}
    if (scene.isStateColliding(state)) {++collisions;} else {clearance.observe(state);}
    const Eigen::Isometry3d hand = state.getGlobalLinkTransform("panda_link0").inverse() *
      state.getGlobalLinkTransform("panda_hand");
    const Eigen::Vector3d wanted = origin + delta*t;
    position = std::max(position, (hand.translation()-wanted).norm());
    rotation = std::max(rotation, Eigen::Quaterniond(hand.linear()).angularDistance(orientation));
  }
  std::cout << "EDGE " << id << ' ' << divisions+1 << ' ' << collisions << ' '
            << std::setprecision(17) << position << ' ' << rotation;
  if (collisions < divisions+1) {
    const auto & minimum = clearance.report();
    std::cout << ' ' << minimum.distance << ' ' << minimum.robot_body << ' ' << minimum.world_object;
  } else {std::cout << " NA NA NA";}
  std::cout << '\n';
}

void check_jobs(const std::vector<std::string> & args,const rclcpp::Node::SharedPtr & node,
                const moveit::core::RobotModelPtr & model)
{
    const bool bisector = args.size()==4 && args[3]=="--bisector-open-edges";
    const bool recenter = args.size()==4 && args[3]=="--open-recenter-edges";
    const bool vertical_open = recenter || bisector || (args.size() == 4 && args[3] == "--vertical-open-edges");
    const bool grasp_edges = vertical_open || (args.size() == 4 && args[3] == "--grasp-edges");
    const bool release_edges = args.size() == 4 && args[3] == "--release-edges";
    const bool release_state = args.size() == 4 && args[3] == "--release-state";
    const bool nominal_seed = args.size() == 4 && args[3] == "--approach-source-pre-place";
    const bool redundant_descent=args.size()==4 && args[3]=="--redundant-descent-edges";
    const bool edges = redundant_descent || release_edges || grasp_edges || (args.size() == 4 && args[3] == "--edges");
    const bool measured_release=args.size()==4 && args[3]=="--measured-released-start";
    const bool release = measured_release || (args.size() == 4 && args[3] == "--released-start");
    const bool grasp = args.size() == 4 && args[3] == "--grasp-contact";
    const bool closure_sweep = args.size() == 4 && args[3] == "--closure-sweep";
    const bool grasp_path = grasp_edges || (args.size() == 4 && args[3] == "--grasp-path");
    const bool transfer_spline = args.size() == 4 && args[3] == "--transfer-spline";
    const bool descent_env=args.size()==4 && args[3]=="--envelope-descent-spline";
    const bool lift_env=args.size()==4 && args[3]=="--envelope-lift-spline";
    const bool carry_env=args.size()==4 && args[3]=="--envelope-transfer-spline";
    const bool envelope=descent_env || lift_env || carry_env;
    const bool short_descent=args.size()==4 && args[3]=="--outside-descent-spline";
    const bool descent_spline = descent_env || short_descent || (args.size() == 4 && args[3] == "--descent-spline");
    const bool release_spline = args.size() == 4 && args[3] == "--release-spline";
    const bool open_spline = args.size() == 4 && args[3] == "--open-recenter-spline";
    const bool lift_spline = lift_env || (args.size() == 4 && args[3] == "--contact-lift-spline");
    const bool level=args.size()==4 && args[3]=="--level-transfer-spline";
    const bool calibrated=args.size()==4 && args[3]=="--outside-calibrated-transfer";
    const bool carry_spline = calibrated || level || carry_env || (args.size()==4 && args[3]=="--contact-transfer-spline");
    if (args.size() != 3 && !edges && !release && !grasp && !grasp_path && !closure_sweep && !transfer_spline &&
      !descent_spline && !release_state && !release_spline && !open_spline && !lift_spline && !carry_spline && !nominal_seed) {
      throw std::invalid_argument("expected case directory and schedule");
    }
    std::vector<moveit_msgs::msg::CollisionObject> boxes;
    if (envelope) for (int i=0;i<27;++i) {
      boxes.push_back(read_cdr<Query::Request>(args[1]+(descent_env?"/family-":"/")+std::to_string(i)+".cdr").payload);
    }
    if (closure_sweep && args[2] == "-") {
      // Load once before the lease window; accept exactly one request.
      std::cout << "CHECKER_READY" << std::endl;
      std::string trigger;
      if (!std::getline(std::cin, trigger) || trigger != "CHECK") {
        throw std::invalid_argument("expected the single closure trigger");
      }
    }
    std::ifstream schedule(closure_sweep && args[2] == "-" ?
      args[1] + "/sweep.txt" : args[2]);
    if (!schedule) {throw std::runtime_error("missing schedule");}
    std::string line;
    unsigned int count = 0;
    while (std::getline(schedule, line)) {
      std::istringstream fields(line);
      std::string id, source, next, extra;
      if (!(fields >> id >> source) || (edges && !(fields >> next)) || (fields >> extra) ||
        next.find_first_not_of("0123456789-") != std::string::npos)
      {throw std::invalid_argument("malformed schedule row");}
      if (id.find_first_not_of("0123456789-") != std::string::npos ||
        source.find_first_not_of("0123456789") != std::string::npos || ++count > 1450)
      {throw std::invalid_argument("invalid case schedule");}
      const auto prefix = args[1] + "/";
      const auto request = read_cdr<Query::Request>(prefix + id + ".cdr");
      const auto raw = read_cdr<moveit_msgs::msg::PlanningScene>(prefix + "scene-" + source + ".cdr");
      if (transfer_spline || descent_spline || release_spline || open_spline || lift_spline || carry_spline) {
        if (carry_spline && (request.velocity_scaling!=.03 || request.acceleration_scaling!=.02 || request.max_step!=.001)) {
          throw std::invalid_argument("unexpected loaded carry limits");
        }
        if (lift_spline && (request.velocity_scaling!=.03 || request.acceleration_scaling!=.015 ||
            request.max_step!=.001)) {throw std::invalid_argument("unexpected loaded probe limits");}
        if (request.mode != ((lift_spline || carry_spline) ? Query::Request::CARTESIAN : transfer_spline ? Query::Request::PLAN : Query::Request::IK) ||
          request.phase != (lift_spline ? "ATTACHED_LIFT" : open_spline ? "READY_WORLD" : release_spline ? "RELEASED_CLEARANCE" : descent_spline ?
            "ATTACHED_DESCENT" : "ATTACHED_TRANSFER") ||
          request.source_phase != (calibrated?"ATTACHED_TRANSFER":"READY_WORLD") ||
          request.start_state.attached_collision_objects.size()!=(calibrated?1u:0u)) {
          throw std::invalid_argument("transfer spline requires private attached-transfer scope");
        }
        const auto base = panda_manipulation_cpp::prediction_source_scene(model, raw);
        const auto scene = panda_manipulation_cpp::payload_prediction_scene(
          base, request.start_state, request.payload, request.source_phase, request.phase);
        if (envelope) {install_translation_envelope(*scene,request.payload,boxes);}
        if (open_spline) {
          for (const auto * finger : {"panda_finger_joint1","panda_finger_joint2"}) {
            if (std::abs(scene->getCurrentState().getVariablePosition(finger)-.04)>.00005) {
              throw std::invalid_argument("measured open fingers required");
            }
          }
          scene->getAllowedCollisionMatrixNonConst().setEntry("target_cube","panda_hand",false);
        }
        if (release_spline || open_spline) {
          auto & acm = scene->getAllowedCollisionMatrixNonConst();
          acm.setEntry("target_cube", "panda_leftfinger", false);
          acm.setEntry("target_cube", "panda_rightfinger", false);
        }
        inspect_transfer_spline(id, prefix, *node, *scene, request, level, short_descent,calibrated);
        continue;
      }
      if (request.mode != Query::Request::IK || request.waypoints.size() != 1 ||
        request.header.frame_id != "panda_link0" ||
        (vertical_open && (request.phase != "READY_WORLD" || !request.start_state.attached_collision_objects.empty())) ||
        ((release_state || release_edges) ? request.phase != "RELEASED_CLEARANCE" :
        grasp_path ? request.phase != "READY_WORLD" && request.phase != "ATTACHED_LIFT" :
        request.phase != "ATTACHED_DESCENT") ||
        request.source_phase != (nominal_seed ? "APPROACH_WORLD" : "READY_WORLD"))
      {throw std::invalid_argument("not a loaded endpoint request");}
      const auto base = panda_manipulation_cpp::prediction_source_scene(model, raw);
      if (grasp || closure_sweep) {
        inspect_grasp(id, request, base, raw, closure_sweep);
        continue;
      }
      const auto scene = panda_manipulation_cpp::payload_prediction_scene(base, request.start_state,
        grasp_path && request.phase == "READY_WORLD" ?
        *panda_manipulation_cpp::readback_ownership(raw).object : request.payload,
        request.source_phase, request.phase);
      if (release_state || release_edges) {
        auto strict = scene->getAllowedCollisionMatrix();
        for (const auto * name : {"panda_leftfinger", "panda_rightfinger"}) {
          strict.setEntry("target_cube", name, false);
        }
        if (release_state) {
          const auto & q = scene->getCurrentState();
          collision_detection::CollisionRequest query;
          collision_detection::CollisionResult result;
          query.contacts = true;
          query.max_contacts = 16;
          scene->checkCollision(query, result, q, strict);
          std::cout << "OPEN " << id << ' ' << scene->isStateColliding(q) << ' ' << result.collision;
          for (const auto & item : result.contacts) {
            std::cout << ' ' << item.first.first << '/' << item.first.second;
          }
          std::cout << '\n';
          continue;
        }
        scene->getAllowedCollisionMatrixNonConst() = strict;
      }
      if (edges) {
        if (recenter) {
          auto & acm=scene->getAllowedCollisionMatrixNonConst();
          for (const auto * name: {"panda_leftfinger","panda_rightfinger","panda_hand"}) {
            acm.setEntry("target_cube",name,false);
          }
        }
        inspect_edge(id, request, read_cdr<Query::Request>(prefix + next + ".cdr"), *scene, grasp_edges, vertical_open,bisector,recenter,redundant_descent);
        continue;
      }
      if (release) {
        inspect_released_start(id, request, base, *scene,measured_release);
        continue;
      }
      const auto & state = scene->getCurrentState();
      const Eigen::Isometry3d pose = state.getGlobalLinkTransform("panda_link0").inverse() *
        state.getGlobalLinkTransform("panda_hand");
      const auto & target = request.waypoints.front();
      const Eigen::Vector3d position(target.position.x, target.position.y, target.position.z);
      const Eigen::Quaterniond orientation(
        target.orientation.w, target.orientation.x, target.orientation.y, target.orientation.z);
      collision_detection::CollisionRequest query;
      collision_detection::CollisionResult result;
      query.contacts = true;
      query.max_contacts = 16;
      scene->checkCollision(query, result, state);
      const bool colliding = scene->isStateColliding(state);
      if (result.collision != colliding || (colliding && result.contacts.empty())) {
        throw std::runtime_error("FCL boolean and contact observation differ");
      }
      std::cout << "ENDPOINT " << id << ' ' << std::setprecision(17)
                << (pose.translation() - position).norm() << ' '
                << Eigen::Quaterniond(pose.linear()).angularDistance(orientation)
                << ' ' << state.satisfiesBounds() << ' ' << colliding;
      for (const auto & pair : result.contacts) {
        std::cout << ' ' << pair.first.first << '/' << pair.first.second;
      }
      std::cout << '\n';
    }
    if (!schedule.eof()) {throw std::runtime_error("malformed schedule");}
}

int main(int argc,char ** argv)
{
  if (argc==2 && std::string(argv[1])=="--help") {
    std::cout<<"Read-only Panda collision / controller-spline verifier; never dispatches a goal.\n"
             <<"Usage: check_loaded_endpoint CASE_DIR SCHEDULE [MODE] --ros-args --params-file MODEL.yaml\n"
             <<"       check_loaded_endpoint --replay-transfer-timing INPUT.cdr --ros-args --params-file MODEL.yaml\n"
             <<"       check_loaded_endpoint --generation-session CASE_ROOT --ros-args --params-file MODEL.yaml\n"
             <<"Input: numbered EvaluatePayloadPrediction request and PlanningScene CDR files, not live ROS topics.\n";
    return 0;
  }
  rclcpp::init(argc,argv);
  int status=1;
  try {
    const auto args=rclcpp::remove_ros_arguments(argc,argv);
    auto node=std::make_shared<rclcpp::Node>("payload_prediction_server",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    robot_model_loader::RobotModelLoader loader(node,"robot_description",false);
    const auto model=loader.getModel();
    if (!model) {throw std::runtime_error("missing robot model");}
    if (args.size()==3 && args[1]=="--replay-transfer-timing") {
      const auto motion=read_cdr<moveit_msgs::msg::RobotTrajectory>(args[2]);
      const auto & j=motion.joint_trajectory;
      const auto * group=model->getJointModelGroup("panda_arm");
      if (!group || j.joint_names!=group->getVariableNames() || j.points.size()<2 || j.points.size()>1501 ||
          !motion.multi_dof_joint_trajectory.points.empty()) {throw std::invalid_argument("invalid timing replay input");}
      for (const auto & knot:j.points) {
        if (knot.positions.size()!=7 || knot.velocities.size()!=7 || knot.accelerations.size()!=7) {
          throw std::invalid_argument("timing replay requires all seven commanded arm states");
        }
      }
      moveit::core::RobotState initial(model);initial.setToDefaultValues();initial.update();
      robot_trajectory::RobotTrajectory path(model,"panda_arm");path.setRobotTrajectoryMsg(initial,motion);
      panda_manipulation_cpp::apply_shared_arm_timing(path,"ATTACHED_TRANSFER");
      moveit_msgs::msg::RobotTrajectory output;path.getRobotTrajectoryMsg(output);
      rclcpp::SerializedMessage cdr;rclcpp::Serialization<moveit_msgs::msg::RobotTrajectory>().serialize_message(&output,&cdr);
      const auto & raw=cdr.get_rcl_serialized_message();std::cout<<"RETIME_CDR "<<std::hex<<std::setfill('0');
      for (size_t i=0;i<raw.buffer_length;++i) {std::cout<<std::setw(2)<<static_cast<unsigned>(raw.buffer[i]);}
      std::cout<<'\n';
    } else if (args.size()==3 && args[1]=="--generation-session") {
      namespace fs=std::filesystem;
      const auto root=fs::canonical(args[2]);
      std::cout<<"GENERATION_READY"<<std::endl;
      std::string line;
      for (unsigned i=0;;++i) {
        if (!std::getline(std::cin,line)) {throw std::runtime_error("generation session ended without STOP");}
        if (line=="STOP") {break;}
        std::istringstream in(line);std::string rel,list,log,mode,extra;
        if (i>=32 || !(in>>rel>>list>>log>>mode) || (in>>extra) ||
            fs::path(list).filename()!=list || fs::path(log).filename()!=log ||
            fs::path(list).extension()!=".txt" || fs::path(log).extension()!=".log" ||
            (mode!="none" && mode!="--released-start" && mode!="--closure-sweep" && mode!="--grasp-edges" &&
             mode!="--bisector-open-edges" && mode!="--edges" && mode!="--envelope-lift-spline" &&
             mode!="--envelope-transfer-spline" && mode!="--envelope-descent-spline" && mode!="--measured-released-start" &&
             mode!="--release-state" && mode!="--release-spline")) {throw std::invalid_argument("bad generation request");}
        const auto dir=fs::canonical(root/rel);
        const auto relative=dir.lexically_relative(root);
        if (relative.empty() || *relative.begin()==".." || fs::is_symlink(dir/list) ||
            fs::exists(dir/log) || fs::is_symlink(dir/log)) {throw std::invalid_argument("invalid generation input/output");}
        std::ofstream evidence(dir/log);
        if (!evidence) {throw std::runtime_error("missing generation output");}
        auto previous=std::cout.rdbuf(evidence.rdbuf());
        try {
          std::vector<std::string> cmd{args[0],dir.string(),(dir/list).string()};
          if (mode!="none") {cmd.push_back(mode);}
          check_jobs(cmd,node,model);std::cout.flush();
        } catch (...) {std::cout.rdbuf(previous);throw;}
        std::cout.rdbuf(previous);evidence.close();
        if (!evidence) {throw std::runtime_error("could not persist generation output");}
        std::cout<<"GENERATION_DONE "<<i<<std::endl;
      }
    } else {check_jobs(args,node,model);}
    status = 0;
  } catch (const std::exception & error) {std::cerr << error.what() << '\n';}
  rclcpp::shutdown();
  return status;
}
