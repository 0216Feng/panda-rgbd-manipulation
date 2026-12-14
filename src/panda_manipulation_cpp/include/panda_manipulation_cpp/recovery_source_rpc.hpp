#pragma once

#include "panda_manipulation_cpp/payload_prediction_scene.hpp"
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <future>
#include <rmw/rmw.h>
#include <rmw_fastrtps_shared_cpp/custom_client_info.hpp>
#include <rmw_fastrtps_shared_cpp/guid_utils.hpp>
#include <cstring>

namespace panda_manipulation_cpp
{
struct RecoverySourceSnapshot
{
  moveit_msgs::msg::PlanningScene message;
  planning_scene::PlanningScenePtr reconstructed;
  double wall_s;
};

inline std::string source_guid(const uint8_t * bytes)
{
  constexpr char hex[] = "0123456789abcdef";
  std::string value;
  for (std::size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i) {
    value += hex[bytes[i] >> 4];
    value += hex[bytes[i] & 15];
  }
  return value;
}

inline std::string source_fault_reason(const std::string & profile)
{
  if (profile == "none") {return "";}
  if (profile == "source_absent_v1") {return "native rollback source service unavailable";}
  if (profile == "source_timeout_v1") {return "native rollback source acquisition timed out";}
  if (profile == "source_diff_v1") {return "authoritative prediction source requires a full matching robot scene";}
  if (profile == "source_acm_v1") {return "native rollback source owner/ACM differs";}
  throw std::invalid_argument("unknown native source fault profile");
}

inline bool source_fault_identity_supported()
{
  return std::strcmp(rmw_get_implementation_identifier(), "rmw_fastrtps_cpp") == 0 &&
    std::strcmp(PANDA_SOURCE_FAULT_FASTDDS_VERSION, "8.4.3") == 0;
}

struct RecoverySourceTrace
{
  double started_monotonic_s{0.}, response_monotonic_s{0.}, wall_s{0.};
  std::string client_gid, request_header_gid;
  int64_t request_sequence{0};
  bool available{false}, submitted{false}, pending_removed{false};
};

// Read only. Failure never applies a scene or submits any controller goal.
inline RecoverySourceSnapshot acquire_recovery_source(
  const rclcpp::Node::SharedPtr & node, const moveit::core::RobotModelConstPtr & model,
  const moveit_msgs::msg::PlanningScene & expected,
  const std::string & service = "/get_planning_scene", RecoverySourceTrace * trace = nullptr)
{
  const auto started = std::chrono::steady_clock::now();
  auto client = node->create_client<moveit_msgs::srv::GetPlanningScene>(service);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  auto elapsed = [&]() {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    };
  if (trace) {
    if (!source_fault_identity_supported())
    {throw std::runtime_error("native source fault identity requires verified rmw_fastrtps_cpp/shared 8.4.3");}
    *trace = RecoverySourceTrace();
    trace->started_monotonic_s = std::chrono::duration<double>(started.time_since_epoch()).count();
    rmw_gid_t gid{};
    if (rmw_get_gid_for_client(rcl_client_get_rmw_handle(client->get_client_handle().get()), &gid) != RMW_RET_OK)
    {throw std::runtime_error("native rollback source client identity unavailable");}
    trace->client_gid = source_guid(gid.data);
    // Fast DDS puts its response reader GUID in the request's related sample identity.
    const auto info = static_cast<const CustomClientInfo *>(
      rcl_client_get_rmw_handle(client->get_client_handle().get())->data);
    if (!info) {throw std::runtime_error("native rollback source backend identity missing");}
    uint8_t reader[RMW_GID_STORAGE_SIZE]{};
    rmw_fastrtps_shared_cpp::copy_from_fastrtps_guid_to_byte_array(info->reader_guid_, reader);
    trace->request_header_gid = source_guid(reader);
  }
  if (!client->wait_for_service(std::chrono::seconds(2)))
  {
    if (trace) {trace->wall_s = elapsed();}
    throw std::runtime_error("native rollback source service unavailable");
  }
  if (trace) {trace->available = true;}
  auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  query->components.components = prediction_source_components();
  auto response = client->async_send_request(query);
  if (trace) {trace->submitted = true; trace->request_sequence = response.request_id;}
  if (response.wait_until(deadline) != std::future_status::ready) {
    const bool removed = client->remove_pending_request(response);
    if (trace) {trace->pending_removed = removed; trace->wall_s = elapsed();}
    throw std::runtime_error("native rollback source acquisition timed out");
  }
  const double wall = elapsed();
  if (trace) {
    trace->wall_s = wall;
    trace->response_monotonic_s = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  if (wall > 2.05)
  {throw std::runtime_error("native rollback source acquisition exceeded budget");}
  auto reply = response.get();
  if (!reply) {throw std::runtime_error("native rollback source response missing");}
  auto reconstructed = prediction_source_scene(model, reply->scene);
  if (!execution_scene_errors(execution_scene_scope(expected), execution_scene_scope(reply->scene)).empty())
  {throw std::runtime_error("native rollback source owner/ACM differs");}
  return {reply->scene, std::move(reconstructed), wall};
}
}
