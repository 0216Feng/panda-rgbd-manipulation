#include <panda_manipulation_cpp/trajectory_quality.hpp>
#include <panda_manipulation_cpp/srv/evaluate_payload_prediction.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <cmath>
#include <iostream>

int main()
{
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names={"panda_joint1"};
  trajectory_msgs::msg::JointTrajectoryPoint first,last;
  first.positions={0.};last.positions={.1};last.time_from_start.sec=1;
  trajectory.points={first,last};
  const auto quality=panda_manipulation_cpp::compute_trajectory_quality(trajectory);
  if (quality.point_count!=2 || std::abs(quality.joint_path_length_rad-.1)>1e-12) {return 1;}
  using Request=panda_manipulation_cpp::srv::EvaluatePayloadPrediction::Request;
  Request input,output;input.source_phase="READY_WORLD";input.phase="ATTACHED_TRANSFER";
  rclcpp::SerializedMessage data;rclcpp::Serialization<Request> serializer;
  serializer.serialize_message(&input,&data);serializer.deserialize_message(&data,&output);
  if (input!=output || data.size()==0) {return 2;}
  std::cout<<"installed trajectory library and generated service consumer passed"<<std::endl;
  return 0;
}
