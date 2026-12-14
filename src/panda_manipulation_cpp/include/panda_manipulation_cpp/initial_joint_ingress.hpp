#pragma once

#include <cstddef>
#include <cstdint>

namespace panda_manipulation_cpp
{
class InitialJointIngress
{
public:
  static constexpr const char * policy = "single_initial_joint_reenrollment_v1";
  static constexpr std::int64_t check_after_ns = 5000000000LL;
  static constexpr std::int64_t deadline_ns = 10000000000LL;

  enum class Receipt {current, wrong_lease, before_watermark};

  bool begin_check(std::int64_t elapsed_ns, bool received)
  {
    if (checked_ || received || elapsed_ns < check_after_ns || elapsed_ns >= deadline_ns) {
      return false;
    }
    checked_ = true;
    return true;
  }

  bool activate(std::int64_t elapsed_ns, std::int64_t ros_ns, bool received,
    std::size_t graph_publishers, bool expected_broadcaster)
  {
    if (!checked_ || activation_considered_) {
      return false;
    }
    activation_considered_ = true;
    if (received || elapsed_ns < check_after_ns || elapsed_ns >= deadline_ns || ros_ns <= 0 ||
      graph_publishers != 1 || !expected_broadcaster)
    {
      return false;
    }
    ++lease_;
    watermark_ns_ = ros_ns;
    return true;
  }

  Receipt classify(unsigned owner, std::int64_t stamp_ns) const
  {
    if (owner != lease_) {
      return Receipt::wrong_lease;
    }
    return lease_ == 1 || stamp_ns > watermark_ns_ ? Receipt::current : Receipt::before_watermark;
  }

  unsigned lease() const {return lease_;}
  std::int64_t watermark_ns() const {return watermark_ns_;}

private:
  bool checked_{false};
  bool activation_considered_{false};
  unsigned lease_{1};
  std::int64_t watermark_ns_{0};
};
}  // namespace panda_manipulation_cpp
