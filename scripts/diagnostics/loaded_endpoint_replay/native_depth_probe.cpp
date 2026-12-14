// Record the original Gazebo Transport message stamps without logging cloud payloads.
#include <chrono>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>

#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/Node.hh>

int main(int argc, char **argv)
{
  if (argc != 2) {
    return 2;
  }
  std::ofstream output(argv[1]);
  if (!output) {
    return 2;
  }
  std::mutex mutex;
  gz::transport::Node node;
  auto log = [&](const gz::msgs::PointCloudPacked &message,
      const gz::transport::MessageInfo &info) {
      if (!message.has_header() || !message.header().has_stamp()) {
        return;
      }
      const auto &stamp = message.header().stamp();
      const auto ns = stamp.sec() * 1000000000LL + stamp.nsec();
      std::lock_guard<std::mutex> lock(mutex);
      output << info.Topic() << ',' << ns << ',' << message.data().size() << std::endl;
    };
  if (!node.Subscribe<gz::msgs::PointCloudPacked>("/side_metric/points", log) ||
    !node.Subscribe<gz::msgs::PointCloudPacked>("/near_top_metric/points", log))
  {
    return 3;
  }
  std::cout << "SUBSCRIBED" << std::endl;
  // The parent normally stops this observer after the two recorded windows.
  std::this_thread::sleep_for(std::chrono::minutes(5));
}
