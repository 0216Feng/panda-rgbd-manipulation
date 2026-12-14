#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <memory>
#include <stdexcept>
#include <string>

namespace panda_manipulation_cpp
{
// Task-thread access only. The owner must outlive callback-group collection;
// stop/join its executor before destroying this slot.
template<class Action>
class NodeOwnedActionClient
{
public:
  using Client = rclcpp_action::Client<Action>;
  typename Client::SharedPtr get(const rclcpp::Node::SharedPtr & node, const std::string & name)
  {
    if (!node || name.empty()) {throw std::invalid_argument("action client needs a node and endpoint");}
    if (client_) {
      const auto original = node_.lock();
      if (!original || original.get() != node.get() || name != name_) {
        throw std::invalid_argument("node-owned action client cannot change node or endpoint");
      }
      return client_;
    }
    auto created = rclcpp_action::create_client<Action>(node, name);
    name_ = name;
    node_ = node;
    client_ = std::move(created);
    ++creations_;
    return client_;
  }
  std::size_t creations() const {return creations_;}

private:
  typename Client::SharedPtr client_;
  rclcpp::Node::WeakPtr node_;
  std::string name_;
  std::size_t creations_{0};
};
}  // namespace panda_manipulation_cpp
