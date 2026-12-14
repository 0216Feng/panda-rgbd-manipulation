#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <sstream>
#include <string>

namespace panda_manipulation_cpp
{
inline constexpr char native_clock_reenrollment_policy[] = "precommand_native_clock_node_reenrollment_v1";

struct NativeRawClockEvidence
{
  std::int64_t first_stamp_ns{0};
  std::int64_t last_stamp_ns{0};
  std::int64_t first_receipt_ns{0};
  std::int64_t last_receipt_ns{0};
  std::size_t samples{0};
  bool intact{false};
  bool native_positive_seen{false};

  bool progressing_at(std::int64_t at_ns) const
  {
    constexpr std::int64_t freshness_ns = 150'000'000;
    return intact && !native_positive_seen && samples >= 5 &&
           first_receipt_ns > 0 && first_receipt_ns <= last_receipt_ns &&
           at_ns >= last_receipt_ns && at_ns - last_receipt_ns <= freshness_ns &&
           last_receipt_ns - first_receipt_ns >= 250'000'000 &&
           first_stamp_ns > 0 && last_stamp_ns >= first_stamp_ns && last_stamp_ns - first_stamp_ns >= 100'000'000;
  }
};

class NativeClockReenrollment
{
public:
  static constexpr std::int64_t vision_wait_ns = 15'000'000'000;

  std::int64_t open_vision_window(std::int64_t now_ns)
  {
    if (!started_ns_ && now_ns > 0 && now_ns <= std::numeric_limits<std::int64_t>::max() - vision_wait_ns) {
      started_ns_ = now_ns;
    }
    return deadline_ns();
  }

  std::int64_t deadline_ns() const {return started_ns_ ? started_ns_ + vision_wait_ns : 0;}
  bool replacement_started() const {return replacement_ns_ > 0;}
  bool recovery_requested() const {return request_.has_value();}
  std::int64_t accepted_now_ns() const {return accepted_now_ns_;}

  bool may_reenroll(std::int64_t now_ns) const
  {
    // Reserve the second half of the original window for rebuilding and a fresh pose.
    return !request_ && !accepted_steady_ns_ && started_ns_ > 0 &&
           started_ns_ <= now_ns && now_ns < started_ns_ + vision_wait_ns / 2;
  }

  bool request(std::int64_t now_ns, std::int64_t native_now_ns, const NativeRawClockEvidence & raw,
    bool authoritative_writer, bool unchanged_clock_qos, bool before_dispatch)
  {
    if (!may_reenroll(now_ns) || native_now_ns != 0 || !raw.progressing_at(now_ns) ||
        !authoritative_writer || !unchanged_clock_qos || !before_dispatch)
    {
      return false;
    }
    request_ = Request{now_ns, raw};
    return true;
  }

  bool start_replacement(std::int64_t now_ns)
  {
    if (!request_ || replacement_started() || now_ns < request_->requested_at_ns ||
        now_ns >= deadline_ns())
    {
      return false;
    }
    replacement_ns_ = now_ns;
    return true;
  }

  bool record_validated_pose(std::int64_t checked_steady_ns, std::int64_t native_now_ns,
    std::int64_t pose_stamp_ns)
  {
    if (!started_ns_ || accepted_steady_ns_ || native_now_ns <= 0 || pose_stamp_ns <= 0 ||
        checked_steady_ns < started_ns_ || checked_steady_ns >= deadline_ns() ||
        (request_ && (!replacement_started() || checked_steady_ns < replacement_ns_)))
    {
      return false;
    }
    accepted_steady_ns_ = checked_steady_ns;
    accepted_now_ns_ = native_now_ns;
    accepted_pose_stamp_ns_ = pose_stamp_ns;
    return true;
  }

  std::string receipt() const
  {
    std::ostringstream out;
    out << "{\"policy\":\"" << native_clock_reenrollment_policy << "\""
        << ",\"original_started_ns\":" << started_ns_ << ",\"original_deadline_ns\":" << deadline_ns()
        << ",\"replacement_started_ns\":" << replacement_ns_
        << ",\"validated_steady_ns\":" << accepted_steady_ns_
        << ",\"validated_native_ros_ns\":" << accepted_now_ns_
        << ",\"validated_pose_stamp_ns\":" << accepted_pose_stamp_ns_
        << ",\"request\":";
    if (request_) {
      const auto & evidence=request_->raw;
      out << "{\"requested_steady_ns\":" << request_->requested_at_ns
          << ",\"native_ros_ns\":0,\"raw_first_stamp_ns\":" << evidence.first_stamp_ns
          << ",\"raw_last_stamp_ns\":" << evidence.last_stamp_ns
          << ",\"raw_first_receipt_ns\":" << evidence.first_receipt_ns
          << ",\"raw_last_receipt_ns\":" << evidence.last_receipt_ns
          << ",\"raw_samples\":" << evidence.samples
          << ",\"authority\":\"/gazebo_bridge\",\"raw_writer_matched\":true"
          << ",\"before_dispatch\":true,\"configured_clock_qos_unchanged\":true}";
    } else {
      out << "null";
    }
    out << '}';
    return out.str();
  }

private:
  struct Request
  {
    std::int64_t requested_at_ns;
    NativeRawClockEvidence raw;
  };
  std::int64_t started_ns_{0};
  std::int64_t replacement_ns_{0};
  std::int64_t accepted_steady_ns_{0}, accepted_now_ns_{0}, accepted_pose_stamp_ns_{0};
  std::optional<Request> request_;
};

struct NativeClockReenrollmentRequested {};
}  // namespace panda_manipulation_cpp
