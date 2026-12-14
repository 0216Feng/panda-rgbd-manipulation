#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <poll.h>
#include <string_view>
#include <unistd.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/server_control.pb.h>
#include <gz/transport/Node.hh>

namespace
{
using Clock = std::chrono::steady_clock;

auto now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

bool call(gz::transport::Node & node, bool stop, std::int64_t deadline)
{
  gz::msgs::ServerControl query;
  query.set_stop(stop);
  gz::msgs::Boolean reply;
  bool handled = false;
  const auto start = now_ns();
  const auto remaining_ms = (deadline-start)/1000000;
  const bool sent = remaining_ms > 0;
  const bool received = sent && node.Request("/server_control",query,static_cast<unsigned>(remaining_ms),reply,handled);
  const auto returned = now_ns();
  std::cout << std::boolalpha << "{\"phase\":\"" << (stop ? "stop" : "warmup") << "\",\"sent\":" << sent
            << ",\"received\":" << received << ",\"handled\":" << handled << ",\"data\":" << reply.data()
            << ",\"start_ns\":" << start << ",\"return_ns\":" << returned << "}" << std::endl;
  return sent && received && handled && reply.data()==stop && returned<=deadline;
}

bool permits_stop(std::int64_t deadline)
{
  // Only one byte on the private parent pipe can authorize the mutating call.
  for (;;) {
    const auto ms = (deadline-now_ns())/1000000;
    if (ms<=0) return false;
    pollfd permit{STDIN_FILENO, POLLIN, 0};
    const auto ready = ::poll(&permit,1,static_cast<int>(ms));
    if (ready<0 && errno==EINTR) continue;
    char value = 0;
    return ready>0 && (permit.revents&POLLIN) && ::read(STDIN_FILENO,&value,1)==1 && value=='G' && now_ns()<deadline;
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  const auto * partition = std::getenv("GZ_PARTITION");
  if (argc!=2 || !partition || *partition=='\0') return 2;

  const std::string_view arg(argv[1]);
  std::int64_t deadline = 0;
  const auto parsed = std::from_chars(arg.data(),arg.data()+arg.size(),deadline);
  const auto entry = now_ns();
  if (parsed.ec!=std::errc{} || parsed.ptr!=arg.data()+arg.size() || deadline<=entry || deadline-entry>2000000000) return 2;

  gz::transport::Node node;
  if (!call(node,false,deadline) || !permits_stop(deadline)) return 1;
  return call(node,true,deadline) ? 0 : 1;
}
