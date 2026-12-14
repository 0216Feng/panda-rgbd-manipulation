#pragma once
#include <rclcpp/rclcpp.hpp>
#include <boost/lexical_cast.hpp>
#include <map>
#include <stdexcept>
#include <string>

namespace panda_manipulation_cpp
{
inline constexpr const char * private_orientation_space_parameter="ompl.panda_arm.enforce_joint_model_state_space";
inline void declare_private_orientation_space(rclcpp::Node & node)
{
  if (!node.has_parameter(private_orientation_space_parameter)) {
    node.declare_parameter(private_orientation_space_parameter,true);
  }
}
inline void verify_private_orientation_parameter(const rclcpp::Node & node)
{
  if (!node.get_parameter(private_orientation_space_parameter).as_bool()) {
    throw std::invalid_argument("private orientation planning requires explicit joint model state space");
  }
}
inline std::string verify_private_orientation_manager(const std::map<std::string,std::string> & config)
{
  const auto joint=config.find("enforce_joint_model_state_space");
  if (joint==config.end() || !boost::lexical_cast<bool>(joint->second)) {
    throw std::invalid_argument("OMPL manager does not enforce joint model state space");
  }
  const auto projected=config.find("enforce_constrained_state_space");
  if (projected!=config.end() && boost::lexical_cast<bool>(projected->second)) {
    throw std::invalid_argument("projected state space would override joint model selection");
  }
  return joint->second;
}
}
