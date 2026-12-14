#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmw/types.h>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>

#include <chrono>
#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "panda_manipulation_cpp/grasp_contact_surfaces.hpp"

namespace
{
using Writer = rapidjson::Writer<rapidjson::StringBuffer>;
using Contacts = ros_gz_interfaces::msg::Contacts;
using Pose = geometry_msgs::msg::TransformStamped;
using Trigger = std_srvs::srv::Trigger;
constexpr int64_t retention_ns = 300000000;
int64_t monotonic_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::string gid_string(const rmw_gid_t & gid)
{
  constexpr char hex[] = "0123456789abcdef";
  std::string out;
  for (auto b : gid.data) {out += hex[b >> 4]; out += hex[b & 15];}
  return out;
}
struct Symbols
{
  void write(Writer & w, const std::string & value)
  {
    const auto item = index.try_emplace(value, values.size());
    if (item.second) {values.push_back(value);}
    w.Uint64(item.first->second);
  }
  std::unordered_map<std::string, size_t> index;
  std::vector<std::string> values;
};
void string_or_symbol(Writer & w, const std::string & value, Symbols * symbols)
{
  if (symbols) {symbols->write(w,value);} else {w.String(value.c_str());}
}
struct Receipt
{
  int64_t wall_ns, ros_ns;
  rmw_message_info_t middleware;
  void write(Writer & w, const builtin_interfaces::msg::Time & stamp, Symbols * symbols) const
  {
    w.Key("wall_ns"); w.Int64(wall_ns);
    w.Key("received_ros_ns"); w.Int64(ros_ns);
    w.Key("stamp_ns"); w.Int64(static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec);
    w.Key("valid_stamp"); w.Bool(stamp.sec >= 0 && stamp.nanosec < 1000000000u);
    w.Key("sequence"); w.Uint64(middleware.publication_sequence_number);
    w.Key("source_time_ns"); w.Int64(middleware.source_timestamp);
    w.Key("publisher"); string_or_symbol(w,gid_string(middleware.publisher_gid),symbols);
  }
};

template<class Message, size_t Limit>
class Window
{
public:
  struct Entry {Receipt receipt; typename Message::ConstSharedPtr message;};
  void add(Receipt r, typename Message::ConstSharedPtr m)
  {
    trim(r.wall_ns);
    if (rows_.size() == Limit) {
      dropped_until_ = rows_.front().receipt.wall_ns;
      rows_.pop_front();
    }
    rows_.push_back({r, std::move(m)});
  }
  void trim(int64_t now)
  {
    while (!rows_.empty() && rows_.front().receipt.wall_ns < now - retention_ns) {rows_.pop_front();}
  }
  const std::deque<Entry> & rows() const {return rows_;}
  int64_t dropped_until() const {return dropped_until_;}

private:
  std::deque<Entry> rows_;
  int64_t dropped_until_{0};
};

class HeldStateReader : public rclcpp::Node
{
public:
  HeldStateReader() : Node("held_state_reader")
  {
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(128)).best_effort();
    if (declare_parameter<bool>("tail_only",false)) {
      flat_pad_only_ = declare_parameter<bool>("flat_pad_only",false);
      tail_pub_ = create_publisher<std_msgs::msg::String>("/held_contact_tail",10);
      contacts_ = create_subscription<Contacts>("/gazebo/target_cube/contacts", qos,
        [this](const Contacts & msg, const rclcpp::MessageInfo & meta) {observe_tail(msg,meta);});
      if (flat_pad_only_) {
        clock_ = create_subscription<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS(),
          [this](const rosgraph_msgs::msg::Clock & msg, const rclcpp::MessageInfo & meta) {
            observe_clock(msg, meta);
          });
      }
      tail_timer_ = create_wall_timer(std::chrono::milliseconds(4),[this](){publish_tail();});
      return;
    }
    contacts_ = create_subscription<Contacts>("/gazebo/target_cube/contacts", qos,
      [this](Contacts::ConstSharedPtr msg, const rclcpp::MessageInfo & meta) {
        touching_.add(receipt(meta), std::move(msg));
      });
    pose_ = create_subscription<Pose>("/gazebo/target_pose_acquired", qos,
      [this](Pose::ConstSharedPtr msg, const rclcpp::MessageInfo & meta) {
        measured_.add(receipt(meta), std::move(msg));
      });
    service_ = create_service<Trigger>("read_held_state",
      [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {reply(*response,false);});
    compact_service_ = create_service<Trigger>("read_held_state_compact",
      [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {reply(*response,true);});
  }

private:
  struct TailRow {Receipt observed; builtin_interfaces::msg::Time stamp; bool bilateral;};
  void observe_clock(const rosgraph_msgs::msg::Clock & msg, const rclcpp::MessageInfo & meta)
  {
    if (clock_invalid_) {return;}
    const auto observed = monotonic_ns();
    const auto stamp = static_cast<int64_t>(msg.clock.sec) * 1000000000 + msg.clock.nanosec;
    if (stamp == 0 && clock_stamp_ns_ == 0) {return;}
    const auto & gid = meta.get_rmw_message_info().publisher_gid;
    if (msg.clock.sec < 0 || msg.clock.nanosec >= 1000000000u || stamp <= 0 ||
      std::all_of(std::begin(gid.data), std::end(gid.data), [](auto b) {return b == 0;}) ||
      (clock_stamp_ns_ != 0 && (stamp < clock_stamp_ns_ ||
      !std::equal(std::begin(gid.data), std::end(gid.data), std::begin(clock_gid_.data)))))
    {
      clock_invalid_ = true;
      return;
    }
    clock_gid_ = gid;
    clock_stamp_ns_ = stamp;
    clock_received_ns_ = observed;
  }
  void observe_tail(const Contacts & msg, const rclcpp::MessageInfo & meta)
  {
    if (tail_.size()>=128) {tail_overflow_=true;return;}
    bool l=false,r=false,complete=msg.contacts.size()<=32;
    for (const auto & contact:msg.contacts) {
      const auto & a=contact.collision1.name;
      const auto & b=contact.collision2.name;
      const auto side = panda_manipulation_cpp::grasp_contact_side(a, b, flat_pad_only_);
      if (side==0) {l=true;}
      else if (side==1) {r=true;}
      else {complete=false;}
    }
    tail_.push_back({receipt(meta),msg.header.stamp,complete && l && r});
  }
  void publish_tail()
  {
    if (tail_.empty()) {return;}
    rapidjson::StringBuffer buffer;
    Writer w(buffer);w.StartObject();
    w.Key("schema");w.String("held_contact_tail_batch_v1");
    if (flat_pad_only_) {w.Key("finger_contact_profile");w.String("flat_pad_v1");}
    w.Key("batch");w.Uint64(++tail_batch_);
    w.Key("overflow");w.Bool(tail_overflow_);
    w.Key("emitted_ns");w.Int64(monotonic_ns());
    if (flat_pad_only_) {
      w.Key("clock_invalid"); w.Bool(clock_invalid_);
      w.Key("clock");
      if (clock_stamp_ns_ == 0 || clock_invalid_) {
        w.Null();
      } else {
        w.StartObject();
        w.Key("publisher"); w.String(gid_string(clock_gid_).c_str());
        w.Key("stamp_ns"); w.Int64(clock_stamp_ns_);
        w.Key("received_ns"); w.Int64(clock_received_ns_);
        w.EndObject();
      }
    }
    w.Key("rows");w.StartArray();
    for (const auto & row:tail_) {
      w.StartObject();row.observed.write(w,row.stamp,nullptr);
      w.Key("bilateral");w.Bool(row.bilateral);w.EndObject();
    }
    w.EndArray();w.EndObject();
    std_msgs::msg::String msg;msg.data.assign(buffer.GetString(),buffer.GetSize());
    tail_pub_->publish(msg);tail_.clear();tail_overflow_=false;
  }
  Receipt receipt(const rclcpp::MessageInfo & meta)
  {
    return {monotonic_ns(), now().nanoseconds(), meta.get_rmw_message_info()};
  }
  void reply(Trigger::Response & response, bool compact)
  {
    const auto captured = monotonic_ns();
    touching_.trim(captured); measured_.trim(captured);
    rapidjson::StringBuffer buffer;
    Symbols table;
    auto * symbols = compact ? &table : nullptr;
    Writer w(buffer); w.StartObject();
    w.Key("schema"); w.String(compact ? "gazebo_held_state_symbols_v1" : "gazebo_held_state_receipts_v1");
    w.Key("read_ns"); w.Int64(captured);
    w.Key("contact_dropped_until_ns"); w.Int64(touching_.dropped_until());
    w.Key("pose_dropped_until_ns"); w.Int64(measured_.dropped_until());
    w.Key("contacts"); w.StartArray();
    for (const auto & e : touching_.rows()) {
      w.StartObject(); e.receipt.write(w,e.message->header.stamp,symbols);
      const auto & list=e.message->contacts;
      bool complete=list.size()<=32;
      w.Key("pairs"); w.StartArray();
      if (complete) {
        for (const auto & c : list) {
          if (c.collision1.name.size()>256 || c.collision2.name.size()>256) {complete=false;break;}
          w.StartArray();string_or_symbol(w,c.collision1.name,symbols);string_or_symbol(w,c.collision2.name,symbols);w.EndArray();
        }
      }
      w.EndArray();
      w.Key("complete"); w.Bool(complete);w.EndObject();
    }
    w.EndArray();
    w.Key("poses"); w.StartArray();
    for (const auto & e : measured_.rows()) {
      w.StartObject();e.receipt.write(w,e.message->header.stamp,symbols);
      w.Key("frame");string_or_symbol(w,e.message->header.frame_id,symbols);
      w.Key("child");string_or_symbol(w,e.message->child_frame_id,symbols);
      auto number=[&](double value){if (std::isfinite(value)) {w.Double(value);} else {w.Null();}};
      const auto & t=e.message->transform.translation;
      const auto & q=e.message->transform.rotation;
      w.Key("xyz");w.StartArray();number(t.x);number(t.y);number(t.z);w.EndArray();
      w.Key("xyzw");w.StartArray();number(q.x);number(q.y);number(q.z);number(q.w);w.EndArray();
      w.EndObject();
    }
    w.EndArray();
    if (compact) {
      w.Key("symbols");w.StartArray();
      for (const auto & symbol : table.values) {w.String(symbol.c_str());}
      w.EndArray();
    }
    w.Key("encode_ns");w.Int64(monotonic_ns()-captured);
    w.EndObject();
    response.success=true;
    response.message.assign(buffer.GetString(),buffer.GetSize());
  }
  Window<Contacts,512> touching_;
  Window<Pose,32> measured_;
  rclcpp::Subscription<Contacts>::SharedPtr contacts_;
  rclcpp::Subscription<Pose>::SharedPtr pose_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Service<Trigger>::SharedPtr service_;
  rclcpp::Service<Trigger>::SharedPtr compact_service_;
  std::vector<TailRow> tail_;
  bool flat_pad_only_{false};
  bool tail_overflow_{false};
  bool clock_invalid_{false};
  int64_t clock_stamp_ns_{0};
  int64_t clock_received_ns_{0};
  rmw_gid_t clock_gid_{};
  uint64_t tail_batch_{0};
  rclcpp::TimerBase::SharedPtr tail_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tail_pub_;
};
}

int main(int argc,char ** argv)
{
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<HeldStateReader>());
  rclcpp::shutdown();
}
