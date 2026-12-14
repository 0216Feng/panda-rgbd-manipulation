// Independent ROS subscriber with the same sensor-data QoS as the Python witness.
#include <fstream>
#include <iostream>
#include <cstdlib>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

int main(int argc, char **argv)
{
  if (argc != 2) {
    return 2;
  }
  std::ofstream output(argv[1]);
  if (!output) {
    return 2;
  }
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("independent_depth_probe");
  using Cloud = sensor_msgs::msg::PointCloud2;
  const bool compare = std::getenv("PANDA_DEPTH_QOS_COMPARE") != nullptr;
  std::ofstream reliable_output;
  if (compare) {
    reliable_output.open(std::string(argv[1]) + ".reliable");
    if (!reliable_output) {
      return 2;
    }
  }
  auto subscribe = [&](const char *topic, std::ofstream &stream, bool reliable) {
      auto qos = rclcpp::SensorDataQoS();
      if (reliable) {
        qos.reliable();
      }
      return node->create_subscription<Cloud>(topic, qos,
          [&stream, topic](Cloud::ConstSharedPtr message) {
            const auto &stamp = message->header.stamp;
            const auto ns = stamp.sec * 1000000000LL + stamp.nanosec;
            stream << topic << ',' << ns << ',' << message->data.size() << std::endl;
          });
    };
  auto oblique = subscribe("/side_metric/points", output, false);
  auto near_top = subscribe("/near_top_metric/points", output, false);
  auto reliable_oblique = compare ? subscribe("/side_metric/points", reliable_output, true) : nullptr;
  auto reliable_top = compare ? subscribe("/near_top_metric/points", reliable_output, true) : nullptr;
  std::cout << "SUBSCRIBED" << std::endl;
  rclcpp::spin(node);
}
