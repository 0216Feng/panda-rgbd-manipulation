// Linux-only diagnostic interposer for the two isolated depth bridges.
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <unistd.h>

#include <rcl/publisher.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

extern "C" rcl_ret_t rcl_publish(
  const rcl_publisher_t *publisher, const void *message,
  rmw_publisher_allocation_t *allocation)
{
  static auto publish = reinterpret_cast<decltype(&rcl_publish)>(dlsym(RTLD_NEXT, "rcl_publish"));
  if (!publish) {
    return RCL_RET_ERROR;
  }
  const auto result = publish(publisher, message, allocation);
  const char *topic = publisher ? rcl_publisher_get_topic_name(publisher) : nullptr;
  if (topic && message &&
    (!std::strcmp(topic, "/side_metric/points") || !std::strcmp(topic, "/near_top_metric/points")))
  {
    const auto &stamp = static_cast<const sensor_msgs::msg::PointCloud2 *>(message)->header.stamp;
    const auto ns = stamp.sec * 1000000000LL + stamp.nanosec;
    char line[200];
    const auto size = std::snprintf(line, sizeof(line), "DEPTH_PUBLISH %s %lld %d\n", topic, ns, result);
    if (size > 0 && size < static_cast<int>(sizeof(line))) {
      const auto written = write(STDERR_FILENO, line, size);
      (void)written;
    }
  }
  return result;
}
