#include <chrono>
#include <cstdlib>
#include <iostream>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/server_control.pb.h>
#include <gz/transport/Node.hh>

namespace
{
using Clock = std::chrono::steady_clock;
constexpr int kBudgetMs = 2000;

struct Receipt
{
  bool sent = false;
  bool received = false;
  bool handled = false;
  bool data = false;
};

Receipt request(gz::transport::Node &node, bool stop, Clock::time_point deadline)
{
  Receipt result;
  const auto remaining =
    std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
  if (remaining <= 0)
    return result;
  gz::msgs::ServerControl query;
  query.set_stop(stop);
  gz::msgs::Boolean reply;
  result.sent = true;
  result.received = node.Request("/server_control", query,
    static_cast<unsigned int>(remaining), reply, result.handled);
  result.data = reply.data();
  return result;
}

void print(const char *name, const Receipt &r)
{
  std::cout << "\"" << name << "\":{\"sent\":" << r.sent
            << ",\"received\":" << r.received << ",\"handled\":" << r.handled
            << ",\"data\":" << r.data << "}";
}
}  // namespace

int main(int argc, char **)
{
  const auto *partition = std::getenv("GZ_PARTITION");
  if (argc != 1 || partition == nullptr || *partition == '\0')
    return 2;
  gz::transport::Node node;
  const auto start = Clock::now();
  const auto deadline = start + std::chrono::milliseconds(kBudgetMs);
  // Warm the same reply connection before the mutating request can tear it down.
  const auto warmup = request(node, false, deadline);
  const auto stop = (warmup.received && warmup.handled && !warmup.data)
    ? request(node, true, deadline) : Receipt{};
  const auto elapsed =
    std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start).count();
  std::cout << std::boolalpha << "{\"protocol\":\"panda_sdk_stop_same_client_v1\","
            << "\"total_budget_ms\":" << kBudgetMs << ",\"elapsed_us\":" << elapsed << ",";
  print("warmup", warmup);
  std::cout << ",";
  print("stop", stop);
  std::cout << "}\n";
  return stop.received && stop.handled && stop.data && elapsed <= kBudgetMs * 1000 ? 0 : 1;
}
