#include "panda_manipulation_cpp/payload_prediction_scene.hpp"
#include "panda_manipulation_cpp/shared_grasp_candidates.hpp"
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace
{
std::string quoted(const std::string & value)
{
  std::ostringstream stream;
  stream << '"';
  for (unsigned char character : value) {
    if (character == '"' || character == '\\') {stream << '\\' << character;}
    else if (character < 0x20) {
      stream << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(character) << std::dec;
    } else {stream << character;}
  }
  stream << '"';
  return stream.str();
}

geometry_msgs::msg::Pose message_pose(const Eigen::Isometry3d & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond rotation(transform.rotation());
  pose.orientation.x = rotation.x();
  pose.orientation.y = rotation.y();
  pose.orientation.z = rotation.z();
  pose.orientation.w = rotation.w();
  return pose;
}

std::string audit(const rclcpp::Node::SharedPtr & node)
{
  using namespace panda_manipulation_cpp;
  robot_model_loader::RobotModelLoader loader(node, "robot_description", false);
  const auto model = loader.getModel();
  if (!model || model->getModelFrame() != "world") {throw std::runtime_error("expected world-mounted Panda model");}
  for (const auto & name : {"panda_hand", "panda_leftfinger", "panda_rightfinger"}) {
    const auto * link = model->getLinkModel(name);
    if (!link || link->getShapes().empty()) {throw std::runtime_error("missing hand collision geometry");}
  }
  const auto ids = node->get_parameter("shared_grasp_ids").as_string_array();
  const auto values = node->get_parameter("shared_grasp_pose_values").as_double_array();
  const auto candidates = shared_grasp_candidates(ids, values);
  std::ostringstream report;
  report << std::setprecision(17) << std::boolalpha;
  report << "{\"schema_version\":1,\"scope\":\"isolated_relative_hand_object_geometry\","
         << "\"controller_execution\":false,\"physics_verified\":false,\"model_frame\":\"world\","
         << "\"box_dimensions_m\":[0.05,0.05,0.08],\"contact_limit\":64,\"rows\":[";
  bool first = true;
  for (std::size_t index = 0; index < candidates.size(); ++index) {
    for (const auto finger : {0.035, 0.04}) {
      auto source = std::make_shared<planning_scene::PlanningScene>(model);
      auto & state = source->getCurrentStateNonConst();
      state.setToDefaultValues();
      const std::vector<double> arm{0, -0.785, 0, -2.356, 0, 1.571, 0.785};
      for (int joint = 1; joint <= 7; ++joint) {
        state.setVariablePosition("panda_joint" + std::to_string(joint), arm[joint - 1]);
      }
      state.setVariablePosition("panda_finger_joint1", finger);
      state.setVariablePosition("panda_finger_joint2", finger);
      state.update();
      if (!state.satisfiesBounds()) {throw std::runtime_error("unbounded fixture state");}
      moveit_msgs::msg::RobotState seed;
      moveit::core::robotStateToRobotStateMsg(state, seed);
      prediction_joint_values(seed);
      // Hold FK fixed and move the box to reproduce each exact object-to-hand transform.
      const auto hand_from_object = readback_pose(candidates[index].pose).inverse();
      const auto world_from_object = state.getGlobalLinkTransform("panda_hand") * hand_from_object;
      moveit_msgs::msg::CollisionObject payload;
      payload.id = "target_cube";
      payload.header.frame_id = "world";
      payload.operation = payload.ADD;
      payload.pose = message_pose(world_from_object);
      shape_msgs::msg::SolidPrimitive shape;
      shape.type = shape.BOX;
      shape.dimensions = {0.05, 0.05, 0.08};
      payload.primitives = {shape};
      geometry_msgs::msg::Pose identity;
      identity.orientation.w = 1;
      payload.primitive_poses = {identity};
      if (!source->processCollisionObjectMsg(payload)) {throw std::runtime_error("box insertion failed");}
      auto & acm = source->getAllowedCollisionMatrixNonConst();
      acm.setEntry("target_cube", "panda_leftfinger", true);
      acm.setEntry("target_cube", "panda_rightfinger", true);
      acm.setEntry("target_cube", "table", false);
      moveit_msgs::msg::PlanningScene before;
      source->getPlanningSceneMsg(before);
      for (const auto & phase : {"READY_WORLD", "APPROACH_WORLD"}) {
        auto predicted = payload_prediction_scene(source, seed, payload, "APPROACH_WORLD", phase);
        collision_detection::CollisionRequest request;
        request.contacts = true;
        request.max_contacts = 64;
        request.max_contacts_per_pair = 64;
        collision_detection::CollisionResult result;
        predicted->checkCollision(request, result, predicted->getCurrentState());
        moveit_msgs::msg::PlanningScene unchanged;
        source->getPlanningSceneMsg(unchanged);
        if (unchanged != before) {throw std::runtime_error("private prediction mutated source");}
        if (!first) {report << ',';}
        first = false;
        report << "{\"candidate_id\":" << quoted(ids[index]) << ",\"finger_position_m\":" << finger
               << ",\"measured_fixture_fingers_m\":[" << state.getVariablePosition("panda_finger_joint1")
               << ',' << state.getVariablePosition("panda_finger_joint2") << "],\"phase\":" << quoted(phase)
               << ",\"collision\":" << result.collision << ",\"contact_count\":" << result.contact_count
               << ",\"source_unchanged\":true,\"contacts\":[";
        bool first_contact = true;
        for (const auto & pair : result.contacts) {
          for (const auto & contact : pair.second) {
            if (!std::isfinite(contact.depth)) {throw std::runtime_error("nonfinite contact depth");}
            if (!first_contact) {report << ',';}
            first_contact = false;
            report << "{\"body1\":" << quoted(contact.body_name_1) << ",\"body2\":"
                   << quoted(contact.body_name_2) << ",\"depth_m\":" << contact.depth << '}';
          }
        }
        report << "]}";
      }
    }
  }
  report << "]}";
  return report.str();
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  {
    auto node = std::make_shared<rclcpp::Node>("preclose_geometry_audit",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    try {std::cout << "PRECLOSE_GEOMETRY_RESULT " << audit(node) << std::endl;}
    catch (const std::exception & error) {RCLCPP_ERROR(node->get_logger(), "%s", error.what()); code = 1;}
  }
  rclcpp::shutdown();
  return code;
}
