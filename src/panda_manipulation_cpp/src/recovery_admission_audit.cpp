#include "panda_manipulation_cpp/payload_recovery_admission.hpp"
#include "panda_manipulation_cpp/native_lift_probe.hpp"
#include <rapidjson/document.h>
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>
#include <iostream>

using namespace panda_manipulation_cpp;
namespace
{
using Json = rapidjson::Value;
const Json & field(const Json & value, const char * key)
{
  recovery_require(value.IsObject() && value.HasMember(key), "recovery JSON field missing");
  return value[key];
}
double number(const Json & value)
{
  recovery_require(value.IsNumber(), "recovery JSON number type differs");
  return recovery_number(value.GetDouble());
}
std::string string(const Json & value)
{
  recovery_require(value.IsString(), "recovery JSON string type differs");
  return std::string(value.GetString(), value.GetStringLength());
}
int integer(const Json & value)
{
  recovery_require(value.IsInt(), "recovery JSON integer type differs");
  return value.GetInt();
}
bool boolean(const Json & value)
{
  recovery_require(value.IsBool(), "recovery JSON boolean type differs");
  return value.GetBool();
}
std::vector<std::string> strings(const Json & value)
{
  recovery_require(value.IsArray(), "recovery JSON string array missing");
  std::vector<std::string> result;
  for (const auto & entry : value.GetArray()) {result.push_back(string(entry));}
  return result;
}
std::vector<double> numbers(const Json & value)
{
  recovery_require(value.IsArray(), "recovery JSON number array missing");
  std::vector<double> result;
  for (const auto & entry : value.GetArray()) {result.push_back(number(entry));}
  return result;
}
RecoveryPose pose(const Json & value)
{
  RecoveryPose result;
  result.frame_id = string(field(value, "frame_id"));
  const auto & p = field(value, "position");
  const auto & q = field(value, "orientation");
  result.pose.position.x = number(field(p, "x"));
  result.pose.position.y = number(field(p, "y"));
  result.pose.position.z = number(field(p, "z"));
  result.pose.orientation.x = number(field(q, "x"));
  result.pose.orientation.y = number(field(q, "y"));
  result.pose.orientation.z = number(field(q, "z"));
  result.pose.orientation.w = number(field(q, "w"));
  return result;
}
RecoveryHandFeedback feedback(const Json & value)
{
  return {strings(field(value, "joint_names")), numbers(field(value, "positions")), numbers(field(value, "velocities")),
    number(field(value, "header_age_s")), number(field(value, "receipt_age_s"))};
}
RecoveryAdmissionEvidence evidence(const Json & value)
{
  rapidjson::Document expected;
  expected.Parse(payload_recovery_admission_spec_json());
  const auto & contract = field(value, "contract");
  recovery_require(contract.IsObject() && contract.MemberCount() == expected.MemberCount(), "recovery contract differs");
  for (const auto & member : expected.GetObject()) {
    const auto & actual = field(contract, member.name.GetString());
    recovery_require(actual == member.value &&
      (member.value.IsDouble() ? actual.IsDouble() : member.value.IsInt() ? actual.IsInt() :
      member.value.IsBool() ? actual.IsBool() : actual.IsString()), "recovery contract value or type differs");
  }
  RecoveryAdmissionEvidence result;
  result.opened_monotonic_s = number(field(value, "opened_monotonic_s"));
  result.admitted_monotonic_s = number(field(value, "admitted_monotonic_s"));
  const auto & open = field(value, "open_result");
  result.open_result = {string(field(open, "stage")), integer(field(open, "action_status")), integer(field(open, "error_code")),
    boolean(field(open, "success")), boolean(field(open, "action_failure_promoted")), feedback(field(open, "measured_feedback"))};
  result.hand_feedback = feedback(field(value, "hand_feedback"));
  result.reference_pose = pose(field(value, "reference_pose"));
  const auto & contacts = field(value, "released_contacts");
  result.released_contacts = {number(field(contacts, "received_monotonic_s")), strings(field(contacts, "left")), strings(field(contacts, "right"))};
  const auto & samples = field(value, "samples");
  recovery_require(samples.IsArray() && samples.Size() <= 32, "recovery JSON sample array missing or oversized");
  for (const auto & sample : samples.GetArray()) {
    const auto & sequence = field(sample, "sequence");
    recovery_require(sequence.IsUint64(), "recovery JSON sample sequence type differs");
    result.samples.push_back({sequence.GetUint64(), number(field(sample, "received_monotonic_s")), pose(field(sample, "pose"))});
  }
  return result;
}
void write_pose(rapidjson::Writer<rapidjson::StringBuffer> & writer, const RecoveryPose & value)
{
  writer.StartObject();
  writer.Key("frame_id"); writer.String(value.frame_id.c_str());
  writer.Key("position"); writer.StartObject();
  writer.Key("x"); writer.Double(value.pose.position.x);
  writer.Key("y"); writer.Double(value.pose.position.y);
  writer.Key("z"); writer.Double(value.pose.position.z); writer.EndObject();
  writer.Key("orientation"); writer.StartObject();
  writer.Key("x"); writer.Double(value.pose.orientation.x);
  writer.Key("y"); writer.Double(value.pose.orientation.y);
  writer.Key("z"); writer.Double(value.pose.orientation.z);
  writer.Key("w"); writer.Double(value.pose.orientation.w); writer.EndObject(); writer.EndObject();
}
}

int main()
{
  std::vector<std::string> errors;
  std::optional<RecoveryPose> admitted;
  try {
    std::string input;
    char buffer[8192];
    while (std::cin.read(buffer, sizeof(buffer)) || std::cin.gcount()) {
      recovery_require(input.size() + static_cast<std::size_t>(std::cin.gcount()) <= 500000,
        "recovery JSON input exceeds byte bound");
      input.append(buffer, std::cin.gcount());
    }
    rapidjson::Document document;
    recovery_require(input.find('\0') == std::string::npos, "embedded NUL in recovery JSON input");
    document.Parse<rapidjson::kParseFullPrecisionFlag | rapidjson::kParseIterativeFlag>(input.data(), input.size());
    recovery_require(!document.HasParseError(), "malformed recovery JSON input");
    recovery_require(document.IsObject(), "recovery JSON object required");
    std::vector<std::pair<const Json *, std::size_t>> pending{{&document, 0}};
    std::size_t nodes = 0;
    while (!pending.empty()) {
      const auto entry = pending.back();
      pending.pop_back();
      recovery_require(++nodes <= 8000 && entry.second <= 64, "recovery JSON structure exceeds bound");
      if (entry.first->IsObject()) {
        std::set<std::string> names;
        for (const auto & member : entry.first->GetObject()) {
          recovery_require(names.insert(string(member.name)).second, "duplicate recovery JSON key");
          pending.emplace_back(&member.value, entry.second + 1);
        }
      } else if (entry.first->IsArray()) {
        for (const auto & child : entry.first->GetArray()) {pending.emplace_back(&child, entry.second + 1);}
      }
    }
    if (document.HasMember("before")) {
      const auto & before = field(document, "before");
      const auto & after = field(document, "after");
      errors = unchanged_recovery_release_errors(evidence(before), evidence(after));
      // Preserve complete raw release/reference identity, including extension fields.
      if (errors.empty() && (!(field(before, "open_result") == field(after, "open_result")) ||
        !(field(before, "reference_pose") == field(after, "reference_pose"))))
      {errors.push_back("recovery release/reference identity changed during scene update");}
    } else {
      const auto parsed = evidence(document);
      errors = recovery_admission_errors(parsed);
      if (errors.empty()) {
        const double now = document.HasMember("scene_transaction_now_s") ? number(document["scene_transaction_now_s"]) :
          parsed.admitted_monotonic_s;
        admitted = admitted_recovery_scene_pose(parsed, now);
      }
    }
  } catch (const std::exception & error) {errors.push_back(error.what());}
  rapidjson::StringBuffer output;
  rapidjson::Writer<rapidjson::StringBuffer> writer(output);
  writer.StartObject();
  writer.Key("scope"); writer.String("native_recovery_admission_component_v1");
  writer.Key("valid"); writer.Bool(errors.empty());
  writer.Key("errors"); writer.StartArray();
  for (const auto & error : errors) {writer.String(error.c_str());}
  writer.EndArray();
  writer.Key("canonical_scene_pose"); if (admitted) {write_pose(writer, *admitted);} else {writer.Null();}
  writer.Key("world_pose_projection_policy"); writer.String(native_world_pose_projection_policy());
  writer.Key("projected_world_scene_pose");
  if (admitted) {write_pose(writer, native_world_pose_projection(*admitted));} else {writer.Null();}
  writer.Key("controller_command"); writer.Bool(false);
  writer.Key("scene_write"); writer.Bool(false);
  writer.Key("native_runtime_recovery_completed"); writer.Bool(false);
  writer.EndObject();
  std::cout << output.GetString() << '\n';
  return errors.empty() ? 0 : 2;
}
