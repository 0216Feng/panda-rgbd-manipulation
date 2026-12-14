#include "panda_manipulation_cpp/recovery_source_rpc.hpp"
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>
#include <atomic>
#include <iomanip>
#include <sstream>
#include <thread>
#include <unistd.h>

namespace
{
double clock_s()
{return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}

std::string yaml(const moveit_msgs::msg::PlanningScene & scene)
{
  std::ostringstream text;
  text << std::setprecision(17);
  moveit_msgs::msg::to_block_style_yaml(scene, text, 0);
  return text.str();
}
}

class NativeSourceFaultFixture : public rclcpp::Node
{
public:
  using Service = moveit_msgs::srv::GetPlanningScene;
  NativeSourceFaultFixture() : Node("native_source_fault_fixture")
  {
    profile_ = declare_parameter<std::string>("profile", "none");
    if (profile_ == "none" || panda_manipulation_cpp::source_fault_reason(profile_).empty())
    {throw std::invalid_argument("source fault fixture requires a declared fault profile");}
    source_ = create_client<Service>("/get_planning_scene");
    if (profile_ != "source_absent_v1") {
      group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
      service_ = create_service<Service>("/native_recovery_source_fault",
        [this](std::shared_ptr<rmw_request_id_t> header, Service::Request::SharedPtr request,
          Service::Response::SharedPtr response) {respond(*header, *request, *response);},
        rclcpp::ServicesQoS(), group_);
    }
    emit("READY");
  }

private:
  void emit(const std::string & event, const rmw_request_id_t * header = nullptr,
    const moveit_msgs::msg::PlanningScene * raw = nullptr,
    const moveit_msgs::msg::PlanningScene * response = nullptr, const std::string & error = "")
  {
    rapidjson::StringBuffer buffer;
    rapidjson::Writer<rapidjson::StringBuffer> output(buffer);
    output.StartObject();
    const auto str = [&](const char * key, const std::string & value) {
        output.Key(key); output.String(value.c_str(), value.size());
      };
    str("policy", "native_source_rpc_fault_v1");
    str("event", event);
    str("profile", profile_);
    str("service", "/native_recovery_source_fault");
    output.Key("pid"); output.Int(getpid());
    output.Key("monotonic_s"); output.Double(clock_s());
    output.Key("components"); output.Uint(header ? 1023 : 0);
    output.Key("server_created"); output.Bool(profile_ != "source_absent_v1");
    output.Key("authority_modified"); output.Bool(false);
    output.Key("request_sequence"); output.Int64(header ? header->sequence_number : 0);
    str("request_header_gid", header ? panda_manipulation_cpp::source_guid(header->writer_guid) : "");
    str("source_yaml", raw ? yaml(*raw) : "");
    str("response_yaml", response ? yaml(*response) : "");
    str("error", error);
    output.EndObject();
    RCLCPP_INFO(get_logger(), "%s", buffer.GetString());
  }

  void respond(const rmw_request_id_t & header, const Service::Request & request, Service::Response & response)
  {
    emit("REQUEST", &header);
    try {
      if (++calls_ != 1 || request.components.components != 1023)
      {throw std::runtime_error("source fixture requires exactly one owned full-component request");}
      if (!source_->wait_for_service(std::chrono::seconds(2)))
      {throw std::runtime_error("authoritative fixture source unavailable");}
      auto query = std::make_shared<Service::Request>();
      query->components.components = 1023;
      auto future = source_->async_send_request(query);
      if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
        source_->remove_pending_request(future);
        throw std::runtime_error("authoritative fixture source timed out");
      }
      const auto raw = future.get()->scene;
      if (raw.is_diff || raw.robot_state.is_diff ||
        !panda_manipulation_cpp::payload_phase_errors(raw, "ATTACHED_LIFT").empty())
      {throw std::runtime_error("fixture authoritative source is not the actual attached lift phase");}
      emit("AUTHORITY", &header, &raw);
      response.scene = raw;
      if (profile_ == "source_timeout_v1") {std::this_thread::sleep_for(std::chrono::milliseconds(2500));}
      if (profile_ == "source_diff_v1") {response.scene.is_diff = true;}
      if (profile_ == "source_acm_v1") {
        auto & acm = response.scene.allowed_collision_matrix;
        const auto a = std::find(acm.entry_names.begin(), acm.entry_names.end(), "target_cube");
        const auto b = std::find(acm.entry_names.begin(), acm.entry_names.end(), "panda_link1");
        if (a == acm.entry_names.end() || b == acm.entry_names.end())
        {throw std::runtime_error("fixture source lacks the declared ACM pair");}
        const auto i = std::distance(acm.entry_names.begin(), a), j = std::distance(acm.entry_names.begin(), b);
        if (acm.entry_values.at(i).enabled.at(j) || acm.entry_values.at(j).enabled.at(i))
        {throw std::runtime_error("fixture source already permits the forbidden pair");}
        acm.entry_values.at(i).enabled.at(j) = true;
        acm.entry_values.at(j).enabled.at(i) = true;
      }
      emit("RESPONSE", &header, &raw, &response.scene);
    } catch (const std::exception & error) {
      emit("ERROR", &header, nullptr, nullptr, error.what());
    }
  }

  std::string profile_;
  std::atomic<int> calls_{0};
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Service<Service>::SharedPtr service_;
  rclcpp::Client<Service>::SharedPtr source_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<NativeSourceFaultFixture>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
