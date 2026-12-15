// Independent check of the cost-bound assumptions using the MoveIt RobotModel.
#include "panda_manipulation_cpp/conditioning_robot_state.hpp"
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>

namespace
{
std::string read_text(const char * path)
{
  std::ifstream stream(path);
  if (!stream) {throw std::runtime_error("missing model");}
  std::ostringstream data;
  data << stream.rdbuf();
  return data.str();
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3) {return 2;}
  auto urdf = urdf::parseURDF(read_text(argv[1]));
  auto srdf = std::make_shared<srdf::Model>();
  if (!urdf || !srdf->initString(*urdf, read_text(argv[2]))) {return 3;}
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  const auto * group = model->getJointModelGroup("panda_arm");
  const auto * tip = model->getLinkModel("panda_link8");
  if (!group || !group->isChain() || !tip || group->getVariableCount() != 7) {return 4;}
  std::vector<double> lower, upper;
  for (const auto & name : group->getVariableNames()) {
    const auto & bounds = model->getVariableBounds(name);
    if (!bounds.position_bounded_) {return 5;}
    lower.push_back(bounds.min_position_);
    upper.push_back(bounds.max_position_);
    std::cout << std::setprecision(17) << "LIMIT " << name << " " <<
      lower.back() << " " << upper.back() << "\n";
  }
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  auto last = state, sample = state;
  std::mt19937 gen(20261215);
  std::vector<double> q(7), p(7), v;
  const panda_manipulation_cpp::ConditioningPolicy policy;
  double maximum = 0.0;
  for (int n = 0; n < 10000; ++n) {
    double deviation = 0.0;
    for (int i = 0; i < 7; ++i) {
      const double t = n < 128 ? (n >> i) & 1 : std::generate_canonical<double, 53>(gen);
      q[i] = lower[i] * (1 - t) + upper[i] * t;
      p[i] = lower[i] * t + upper[i] * (1 - t);
      deviation = std::max(deviation, std::abs(2 * t - 1));
    }
    state.setJointGroupPositions(group, q);
    last.setJointGroupPositions(group, p);
    state.interpolate(last, 0.375, sample);
    sample.copyJointGroupPositions(group, v);
    for (int i = 0; i < 7; ++i) {
      if (std::abs(v[i] - (0.625 * q[i] + 0.375 * p[i])) > 1e-12) {return 6;}
    }
    const auto ref = panda_manipulation_cpp::evaluate_local_conditioning_state(
      state, group, tip, lower, upper, policy);
    const auto & m = ref.metrics;
    if (!ref.jacobian_available || !m.finite || m.sigma_min > 0.285 ||
      std::abs(m.density - (1.0 + 0.1 / (0.05 + m.sigma_min) + deviation)) > 1e-12)
    {
      return 7;
    }
    maximum = std::max(maximum, m.sigma_min);
  }
  std::cout << "CHECKED 10000 " << maximum << "\n";
}
