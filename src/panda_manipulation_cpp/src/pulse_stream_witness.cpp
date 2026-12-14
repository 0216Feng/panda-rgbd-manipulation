#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rmw/types.h>
#include <std_msgs/msg/string.hpp>
#include <rapidjson/document.h>
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using Msg = rclcpp::SerializedMessage;
using Writer = rapidjson::Writer<rapidjson::StringBuffer>;
constexpr int64_t pre_ns = 250000000, post_ns = 2000000000;
constexpr size_t max_rows = 8192, max_bytes = 32 * 1024 * 1024;
int64_t monotonic_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::string hex(const uint8_t * data, size_t size)
{
  constexpr char alphabet[] = "0123456789abcdef";
  std::string out(2 * size, '0');
  for (size_t i = 0; i < size; ++i) {
    out[2 * i] = alphabet[data[i] >> 4]; out[2 * i + 1] = alphabet[data[i] & 15];
  }
  return out;
}
struct Row {
  size_t channel; int64_t wall, ros; rmw_message_info_t info; std::shared_ptr<const Msg> msg;
};
const std::vector<std::pair<std::string, std::string>> channels = {
  {"/joint_states", "sensor_msgs/msg/JointState"},
  {"/gazebo/target_cube/contacts", "ros_gz_interfaces/msg/Contacts"},
  {"/gazebo/target_pose", "geometry_msgs/msg/Pose"},
  {"/physical_disturbance_event", "std_msgs/msg/String"}};
const std::vector<std::pair<std::string, std::string>> lift_channels = {
  {"/joint_states", "sensor_msgs/msg/JointState"},
  {"/gazebo/target_cube/contacts", "ros_gz_interfaces/msg/Contacts"},
  {"/gazebo/target_pose_acquired", "geometry_msgs/msg/TransformStamped"},
  {"/pick_demo_state", "std_msgs/msg/String"}};
const std::vector<std::pair<std::string, std::string>> finger_channels = {
  {"/joint_states", "sensor_msgs/msg/JointState"},
  {"/gazebo/target_cube/contacts", "ros_gz_interfaces/msg/Contacts"},
  {"/panda_hand_controller/controller_state", "control_msgs/msg/JointTrajectoryControllerState"},
  {"/pick_demo_state", "std_msgs/msg/String"}};
const std::vector<std::pair<std::string, std::string>> carry_channels = {
  lift_channels[0], lift_channels[1], lift_channels[2], lift_channels[3], finger_channels[2]};
constexpr int64_t lift_pre_ns = 500000000, lift_limit_ns = 16000000000, lift_after_ns = 350000000;
constexpr int64_t finger_after_ns = 1400000000;
constexpr size_t lift_max_rows = 16384, lift_max_bytes = 48 * 1024 * 1024;

class Witness : public rclcpp::Node
{
public:
  Witness() : Node("pulse_stream_witness")
  {
    const auto path = declare_parameter<std::string>("output", "");
    const auto mode = declare_parameter<std::string>("capture_mode", "pulse");
    if (mode != "pulse" && mode != "lift" && mode != "finger_hold" && mode != "carry") {
      throw std::runtime_error("unsupported witness capture mode");
    }
    finger_ = mode == "finger_hold";
    carry_ = mode == "carry";
    lift_ = mode != "pulse";
    if (!std::filesystem::path(path).is_absolute()) {throw std::runtime_error("absolute output required");}
    file_.reset(std::fopen(path.c_str(), "wbx"));
    if (!file_) {throw std::runtime_error("cannot create new witness file");}
    const auto & topics = carry_ ? carry_channels : (finger_ ? finger_channels : (lift_ ? lift_channels : channels));
    line([&](Writer & w) {
      w.Key("schema"); w.String(carry_ ? "first_carry_native_cdr_v1" :
        (finger_ ? "finger_hold_native_cdr_v1" : (lift_ ? "lift_native_cdr_v2" : "pulse_native_cdr_v1")));
      w.Key("channels"); w.StartArray();
      for (const auto & ch : topics) {
        w.StartArray(); w.String(ch.first.c_str()); w.String(ch.second.c_str()); w.EndArray();
      }
      w.EndArray();
    });
    for (size_t i = 0; i < topics.size(); ++i) {
      const auto qos = i == 3 ? rclcpp::QoS(10) : rclcpp::QoS(rclcpp::KeepLast(256)).best_effort();
      subs_.push_back(create_generic_subscription(topics[i].first, topics[i].second, qos,
        [this,i](std::shared_ptr<const Msg> msg, const rclcpp::MessageInfo & info) {
          observe(i, std::move(msg), info);
        }));
    }
    if (lift_) {
      terminal_ = create_subscription<std_msgs::msg::String>("/pick_plan_result",
        rclcpp::QoS(1).transient_local(), [this](const std_msgs::msg::String & msg) {
          rapidjson::Document d;
          d.Parse(msg.data.c_str());
          if (!d.HasParseError() && d.IsObject() && d.HasMember("final_state") && d["final_state"].IsString()) {
            const std::string state = d["final_state"].GetString();
            if (state == "SUCCESS" || state == "FAILED") {
              terminal_ns_ = monotonic_ns(); terminal_state_ = state;
              if (sealed_ns_) {finish();}
            }
          }
        });
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(25), [this]() {
        if (!finished_ && !sealed_ns_ && trigger_ && monotonic_ns() > until()) {seal();}
      });
  }
private:
  int64_t until() const
  {
    if (!lift_) {return trigger_ + post_ns;}
    if (finger_) {return trigger_ + finger_after_ns;}
    return end_ ? std::min(trigger_ + lift_limit_ns, end_ + lift_after_ns) : trigger_ + lift_limit_ns;
  }
  std::string lift_marker(const Msg & msg)
  {
    std_msgs::msg::String text;
    rclcpp::Serialization<std_msgs::msg::String>().deserialize_message(&msg, &text);
    rapidjson::Document d;
    d.Parse(text.data.c_str());
    if (d.HasParseError() || !d.IsObject() || !d.HasMember("step") || !d["step"].IsString() ||
      !d.HasMember("mode") || !d["mode"].IsString() || std::string(d["step"].GetString()) !=
      (carry_ ? "cartesian_pre_place_transfer_stage_1_of_4" : "cartesian_lift"))
    {return {};}
    return d["mode"].GetString();
  }
  template<class F> void line(F fill)
  {
    rapidjson::StringBuffer buffer; Writer w(buffer); w.StartObject(); fill(w); w.EndObject();
    if (std::fwrite(buffer.GetString(), 1, buffer.GetSize(), file_.get()) != buffer.GetSize() ||
      std::fputc('\n', file_.get()) == EOF) {throw std::runtime_error("witness write failed");}
  }
  void observe(size_t i, std::shared_ptr<const Msg> msg, const rclcpp::MessageInfo & info)
  {
    if (finished_ || sealed_ns_) {return;}
    const auto wall = monotonic_ns();
    if (trigger_ && wall > until()) {seal(); return;}
    const auto marker = lift_ && i == 3 ? lift_marker(*msg) : "";
    if (!trigger_) {
      while (!rows_.empty() && rows_.front().wall < wall-(lift_ ? lift_pre_ns : pre_ns)) {
        bytes_ -= rows_.front().msg->size(); rows_.pop_front();
      }
      if (i == 3 && (!lift_ || marker == (finger_ ? "executed" : "executing"))) {trigger_ = wall;}
    }
    if (trigger_ && lift_ && marker == "executed" && !end_) {end_ = wall;}
    if (rows_.size() >= (lift_ ? lift_max_rows : max_rows) ||
      msg->size() > (lift_ ? lift_max_bytes : max_bytes)-bytes_) {
      last_overflow_ = wall; return;
    }
    bytes_ += msg->size();
    rows_.push_back({i,wall,now().nanoseconds(),info.get_rmw_message_info(),std::move(msg)});
  }
  void seal()
  {
    if (!lift_) {finish(); return;}
    sealed_ns_ = monotonic_ns();
    timer_->cancel();
    for (auto & sub : subs_) {sub.reset();}
    if (terminal_ns_) {finish();}
  }
  void finish()
  {
    if (finished_) {return;}
    finished_ = true;
    const auto flush_start = monotonic_ns();
    for (const auto & r : rows_) {
      const auto & serial = r.msg->get_rcl_serialized_message();
      line([&](Writer & w) {
        w.Key("k"); w.Uint(static_cast<unsigned>(r.channel)); w.Key("wall"); w.Int64(r.wall);
        w.Key("ros"); w.Int64(r.ros); w.Key("seq"); w.Uint64(r.info.publication_sequence_number);
        w.Key("gid"); w.String(hex(r.info.publisher_gid.data,RMW_GID_STORAGE_SIZE).c_str());
        w.Key("source_ns"); w.Int64(r.info.source_timestamp);
        w.Key("cdr"); w.String(hex(serial.buffer,serial.buffer_length).c_str());
      });
    }
    line([&](Writer & w) {
      w.Key("rows"); w.Uint64(rows_.size()); w.Key("bytes"); w.Uint64(bytes_);
      w.Key("trigger_ns"); w.Int64(trigger_); w.Key("last_overflow_ns"); w.Int64(last_overflow_);
      if (lift_) {
        w.Key("end_ns"); w.Int64(end_);
        w.Key("captured_until_ns"); w.Int64(sealed_ns_);
        w.Key("terminal_ns"); w.Int64(terminal_ns_);
        w.Key("terminal_state"); w.String(terminal_state_.c_str());
        w.Key("flush_start_ns"); w.Int64(flush_start);
      }
    });
    if (std::fflush(file_.get()) != 0) {throw std::runtime_error("witness flush failed");}
    file_.reset(); rows_.clear(); timer_->cancel();
    for (auto & sub : subs_) {sub.reset();}
  }
  std::unique_ptr<std::FILE, decltype(&std::fclose)> file_{nullptr,&std::fclose};
  std::vector<rclcpp::GenericSubscription::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr terminal_;
  std::deque<Row> rows_;
  std::string terminal_state_;
  int64_t sealed_ns_{0}, terminal_ns_{0};
  size_t bytes_{0}; int64_t trigger_{0}, end_{0}, last_overflow_{0};
  bool finished_{false}, lift_{false}, finger_{false}, carry_{false};
};
}
int main(int argc,char ** argv)
{
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<Witness>());}
  catch (const std::exception & e) {std::fprintf(stderr,"witness: %s\n",e.what()); rclcpp::shutdown(); return 1;}
  rclcpp::shutdown(); return 0;
}
