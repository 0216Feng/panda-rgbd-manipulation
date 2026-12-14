#pragma once
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <cmath>
#include <memory>

#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
class EndpointFk
{
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> solver_;

public:
  explicit EndpointFk(const std::string & urdf)
  {
    KDL::Tree tree;
    if (!kdl_parser::treeFromString(urdf, tree) ||
      !tree.getChain("panda_link0", "panda_hand", chain_) || chain_.getNrOfJoints() != 7)
    {throw std::invalid_argument("unexpected Panda hand chain");}
    unsigned int n = 0;
    for (unsigned int i = 0; i < chain_.getNrOfSegments(); ++i) {
      const auto & joint = chain_.getSegment(i).getJoint();
      if (joint.getType() != KDL::Joint::None && joint.getName() != "panda_joint" + std::to_string(++n)) {
        throw std::invalid_argument("unexpected Panda joint order");
      }
    }
    solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  }

  KDL::Frame frame(const std::vector<double> & q, int segments = -1)
  {
    if (q.size() != 7) {throw std::invalid_argument("expected seven joint positions");}
    KDL::JntArray joints(7);
    for (unsigned int i = 0; i < 7; ++i) {
      if (!std::isfinite(q[i])) {throw std::invalid_argument("nonfinite input");}
      joints(i) = q[i];
    }
    KDL::Frame value;
    if (solver_->JntToCart(joints, value, segments) < 0) {throw std::runtime_error("FK failed");}
    return value;
  }

  std::vector<double> link_matrix(const std::vector<double> & q, const std::string & link)
  {
    for (unsigned int i = 0; i < chain_.getNrOfSegments(); ++i) {
      if (chain_.getSegment(i).getName() != link) {continue;}
      const auto f = frame(q, static_cast<int>(i + 1));
      std::vector<double> values;
      for (unsigned int row = 0; row < 3; ++row) {
        for (unsigned int col = 0; col < 3; ++col) {values.push_back(f.M(row, col));}
        values.push_back(f.p(row));
      }
      return values;
    }
    throw std::invalid_argument("link outside Panda hand chain");
  }

  std::vector<double> pose(const std::vector<double> & q)
  {
    const auto value = frame(q);
    double x, y, z, w;
    value.M.GetQuaternion(x,y,z,w);
    return {value.p.x(),value.p.y(),value.p.z(),x,y,z,w};
  }

  std::vector<double> residual(const std::vector<double> & q, const std::vector<double> & goal)
  {
    if (goal.size() != 7) {throw std::invalid_argument("expected seven goal values");}
    for (const auto x : goal) {if (!std::isfinite(x)) {throw std::invalid_argument("nonfinite goal");}}
    const KDL::Frame target(KDL::Rotation::Quaternion(goal[3], goal[4], goal[5], goal[6]),
      KDL::Vector(goal[0], goal[1], goal[2]));
    const auto difference = KDL::diff(frame(q), target);
    return {difference.vel.x(), difference.vel.y(), difference.vel.z(),
      difference.rot.x(), difference.rot.y(), difference.rot.z()};
  }
};
}  // namespace panda_manipulation_cpp
