#pragma once
#include "panda_manipulation_cpp/payload_calibration.hpp"

namespace panda_manipulation_cpp
{
struct ContactLossFrame {
  uint64_t sequence; double receipt; int32_t sec; uint32_t nanosec;
  bool left,right,foreign; size_t count;
  std::vector<std::pair<std::string,std::string>> pairs;
};

// Access under the existing contact mutex; keep a bounded copy, never a ROS message pointer.
class PostplanLossWitness
{
public:
  template<class Contacts>
  void observe(const Contacts & contacts,double receipt,int32_t sec,uint32_t ns,bool l,bool r,bool foreign)
  {
    ++sequence_;
    if (l && r && !foreign) {return;}
    ContactLossFrame frame{sequence_,receipt,sec,ns,l,r,foreign,contacts.size(),{}};
    for (const auto & c:contacts) {
      if (frame.pairs.size()==32) {break;}
      if (c.collision1.name.size()>256 || c.collision2.name.size()>256) {continue;}
      frame.pairs.emplace_back(c.collision1.name,c.collision2.name);
    }
    last_=std::move(frame);
  }
  const std::optional<ContactLossFrame> & last() const {return last_;}
private:
  uint64_t sequence_{0};
  std::optional<ContactLossFrame> last_;
};

struct PostplanObservation
{
  int64_t stamp_ns;
  double received,checked,contact_received;
  bool left,right;
  RecoveryPoseSample object;
  RecoveryHandFeedback feedback;
};

class PostplanHold
{
public:
  PostplanHold(double start,const RecoveryHandFeedback & joints,const RecoveryPoseSample & object)
  :start_(recovery_number(start)),reference_(joints),object_(object) {calibration_hand_feedback(reference_);}

  bool observe(const PostplanObservation & s)
  {
    const auto & f=s.feedback;
    recovery_require(!accepted_ && recovery_number(s.checked)>=start_ && s.checked-start_<=.15 &&
      s.stamp_ns>0 && s.received<=s.checked && s.checked-recovery_number(s.received)<=.15 &&
      s.contact_received<=s.checked && s.checked-recovery_number(s.contact_received)<=.15 && s.left && s.right,
      "postplan held contact missing, stale or deadline exceeded");
    recovery_require(s.object.pose.frame_id=="world" && s.object.sequence>=object_.sequence &&
      s.object.received_monotonic_s>=object_.received_monotonic_s && s.object.received_monotonic_s<=s.checked &&
      s.checked-s.object.received_monotonic_s<=.15, "postplan held pose missing, stale or reversed");
    validate_calibration_pose_stability(object_.pose.pose,s.object.pose.pose);
    recovery_require(f.joint_names==panda_start_joint_names() && f.positions.size()==9 && f.velocities.size()==9 &&
      recovery_number(f.header_age_s)>=0. && f.header_age_s<=.15 &&
      recovery_number(f.receipt_age_s)>=0. && f.receipt_age_s<=.15,"postplan feedback incomplete or stale");
    bool stationary=true;
    for (size_t i=0;i<9;++i) {
      const auto q=recovery_number(f.positions[i]),v=std::abs(recovery_number(f.velocities[i]));
      recovery_require(std::abs(q-reference_.positions[i])<=(i<7?.001:.0001),"postplan joint drift exceeds calibrated pose limit");
      if (i<7) {recovery_require(v<=.02,"postplan arm moving");}
      else {
        recovery_require(std::abs(q-.024)<=.004,"postplan finger outside holding aperture");
        stationary=stationary && v<=.002;
      }
    }
    recovery_require(std::abs(f.positions[7]-f.positions[8])<=.001,"postplan fingers asymmetric");
    recovery_require(s.stamp_ns>=last_stamp_ && s.received>=last_receipt_,"postplan joint clock reversed");
    if (s.stamp_ns==last_stamp_) {
      recovery_require(previous_q_==f.positions && previous_v_==f.velocities,"postplan repeated stamp changed");
      return false;
    }
    last_stamp_=s.stamp_ns;last_receipt_=s.received;previous_q_=f.positions;previous_v_=f.velocities;
    if (!stationary || s.received<start_) {first_.reset();return false;}
    if (!first_) {first_=s;return false;}
    if (s.stamp_ns-first_->stamp_ns<10000000 || s.received<=first_->received ||
        s.contact_received<start_ || s.object.received_monotonic_s<start_ ||
        s.contact_received<=first_->contact_received || s.object.sequence<=first_->object.sequence ||
        s.object.received_monotonic_s<=first_->object.received_monotonic_s) {return false;}
    calibration_hand_feedback(f);accepted_=true;return true;
  }
private:
  double start_;RecoveryHandFeedback reference_;RecoveryPoseSample object_;
  int64_t last_stamp_{0};double last_receipt_{0.};bool accepted_{false};
  std::vector<double> previous_q_,previous_v_;
  std::optional<PostplanObservation> first_;
};
}
