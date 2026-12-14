#pragma once

#include "panda_manipulation_cpp/bounded_hand_effort.hpp"
#include "panda_manipulation_cpp/bounded_hand_effort_observation.hpp"
#include "panda_manipulation_cpp/computation_budget.hpp"

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/types.hpp>

#include <chrono>
#include <cstdint>
#include <future>
#include <mutex>
#include <optional>
#include <sstream>
#include <thread>

namespace panda_manipulation_cpp
{
inline constexpr char bounded_hand_policy[] = "shared_hand_effort_execution_v2";

class NativeBoundedHandRuntime
{
  using State = control_msgs::msg::JointTrajectoryControllerState;
  using Goal = control_msgs::action::FollowJointTrajectory::Goal;
  using Get = rcl_interfaces::srv::GetParameters;
  using Set = rcl_interfaces::srv::SetParametersAtomically;
  using List = controller_manager_msgs::srv::ListControllers;

public:
  explicit NativeBoundedHandRuntime(rclcpp::Node & node, bool quintic_release=false):
    node_(node),quintic_release_(quintic_release)
  {
    get_ = node_.create_client<Get>("/panda_hand_controller/get_parameters");
    set_ = node_.create_client<Set>("/panda_hand_controller/set_parameters_atomically");
    list_ = node_.create_client<List>("/controller_manager/list_controllers");
    reader_ = node_.create_subscription<State>("/panda_hand_controller/controller_state", 10,
      [this](State::ConstSharedPtr msg) {
        const auto received = steady_ns();
        std::lock_guard<std::mutex> lock(mutex_);
        if (monitor_ && latest_) {
          const auto old = stamp_of(*latest_), incoming = stamp_of(*msg);
          if (incoming < old || (incoming == old && *msg != *latest_)) {
            fault_ = "hand controller source timestamp reordered or changed at identical stamp";
          }
          if (incoming == old && *msg == *latest_) {return;}
        }
        latest_ = std::move(msg);
        received_ = received;
        if (monitor_ && fault_.empty() && stamp_of(*latest_) <= node_.now().nanoseconds()) {
          try {observe_locked("subscription");} catch (const std::exception & error) {fault_ = error.what();}
        }
      });
  }

  struct Prepared
  {
    Goal goal;
    std::vector<double> reference;
    std::vector<std::vector<double>> samples;
    double target;
  };

  Prepared prepare(const std::vector<double> & measured, double target, ComputationBudget & budget, bool release=false)
  {
    check_controller(budget);
    if (!reservation_written_) {
      check_parameters(false, budget);
      write_limits(17., budget);
      reservation_written_ = true;
      check_parameters(true, budget);
      std::lock_guard<std::mutex> lock(mutex_);
      monitor_ = true;
      record("reserved_and_verified");
    } else {
      check_parameters(true, budget);
    }
    const auto current = wait_snapshot();
    const auto & reference = current.state.reference.positions;
    return {bounded_hand_effort_goal({measured.at(7), measured.at(8)}, target, held_, reference,release && quintic_release_),
      reference, bounded_hand_reference_samples(measured, reference, target), target};
  }

  void await_first_open_clock_alignment(const Prepared & prepared, const Goal & actual, ComputationBudget & budget)
  {
    if (actual != prepared.goal || prepared.target != .035 || budget.paused()) {
      throw std::runtime_error("first-open clock alignment has no unchanged open goal and active computation budget");
    }
    budget.check();
    const auto rejected = [this,&prepared]() -> std::optional<BoundedHandEffortReceipt> {
        std::lock_guard<std::mutex> lock(mutex_);
        require_hold_state_locked();
        if (first_open_checked_ || !holds_.empty() || !pending_goal_id_.empty() || held_!=0.) {
          throw std::runtime_error("bounded hand clock alignment is only available for the first open");
        }
        first_open_checked_=true;
        const auto receipt=live_receipt_locked();
        if (!briefly_ahead_for_first_open(receipt)) {
          verify_dispatch_receipt_locked(receipt,prepared,"before_first_open");
          return std::nullopt;
        }
        verify_quarantined_receipt_locked(receipt,prepared);
        first_open_alignment_.emplace(FirstOpenAlignment{receipt,std::nullopt,std::nullopt});
        return receipt;
      }();
    if (!rejected) {return;}
    const auto end=rejected->observed_steady_ns+initial_open_window_ns;
    auto last_ros=rejected->observed_ros_ns;
    while (rclcpp::ok()) {
      budget.check();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        require_hold_state_locked();
        const auto receipt=live_receipt_locked();
        if (receipt.observed_steady_ns>=end) {break;}
        if (receipt.observed_ros_ns<last_ros) {
          throw std::runtime_error("ROS clock rewound during first-open alignment");
        }
        last_ros=receipt.observed_ros_ns;
        if (briefly_ahead_for_first_open(receipt)) {
          verify_quarantined_receipt_locked(receipt,prepared);
        } else {
          verify_dispatch_receipt_locked(receipt,prepared,"first_open_alignment");
          // A clock catching up to the rejected receipt alone does not establish fresh feedback.
          if (stamp_of(receipt.state)>stamp_of(rejected->state) &&
            receipt.received_steady_ns>rejected->observed_steady_ns)
          {
            first_open_alignment_->replacement=receipt;
            return;
          }
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    throw std::runtime_error("no later clock-aligned first-open feedback within 150 ms");
  }

  void before_hand_send(const Prepared & prepared, const Goal & actual)
  {
    if (actual != prepared.goal) {throw std::runtime_error("bounded hand dispatch differs from audited command");}
    std::lock_guard<std::mutex> lock(mutex_);
    if (inflight_ || !fault_.empty()) {throw std::runtime_error("bounded hand action conflicts with current state");}
    require_hold_state_locked();
    const auto receipt=live_receipt_locked();
    verify_dispatch_receipt_locked(receipt,prepared,"before_hand_send");
    if (first_open_alignment_ && holds_.empty()) {
      auto & alignment=*first_open_alignment_;
      if (prepared.target!=.035 || !alignment.replacement ||
        receipt.observed_steady_ns>=alignment.rejected.observed_steady_ns+initial_open_window_ns ||
        receipt.observed_ros_ns<alignment.replacement->observed_ros_ns ||
        stamp_of(receipt.state)<stamp_of(alignment.replacement->state) ||
        receipt.received_steady_ns<alignment.replacement->received_steady_ns)
      {
        throw std::runtime_error("first-open feedback changed or expired during dispatch revalidation");
      }
      alignment.admitted=receipt;
    }
    pending_target_ = prepared.target;
    pending_goal_id_.clear();
    inflight_ = true;
    record("hand_command_dispatched");
  }

  static std::string goal_uuid_hex(const rclcpp_action::GoalUUID & id)
  {
    constexpr char hex[]="0123456789abcdef";
    std::string result;
    for (const auto octet:id) {
      result+=hex[octet>>4];result+=hex[octet&15];
    }
    return result;
  }

  void accepted_hand(const rclcpp_action::GoalUUID & id)
  {
    if (!inflight_ || !pending_goal_id_.empty()) {throw std::runtime_error("unexpected or repeated hand action acceptance");}
    pending_goal_id_=goal_uuid_hex(id);
    record("hand_command_acknowledged");
  }

  void check_live()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!monitor_) {return;}
    if (!fault_.empty()) {throw std::runtime_error(fault_);}
    if (!latest_ || steady_ns()-received_>500000000) {
      throw std::runtime_error("bounded hand controller stopped reporting fresh feedback");
    }
    if (stamp_of(*latest_)<=node_.now().nanoseconds()) {
      observe_locked("live_monitor");
    } else if (stamp_of(*latest_)-node_.now().nanoseconds()>500000000) {
      throw std::runtime_error("bounded hand controller feedback is far ahead of the simulation clock");
    }
  }

  void verify_terminal(ComputationBudget & budget)
  {
    const auto terminal_steady = steady_ns();
    const auto terminal_ros = node_.now().nanoseconds();
    const auto end = terminal_steady+5000000000LL;
    if (!inflight_ || pending_goal_id_.empty()) {throw std::runtime_error("hand terminal without an acknowledged effort command");}
    const auto target = pending_target_, effort = target==.024 ? -3. : 0.;
    std::vector<BoundedHandEffortReceipt> samples;
    int64_t previous=0;
    while (rclcpp::ok() && steady_ns()<end) {
      budget.check();
      check_live();
      auto row = snapshot_if_aligned();
      if (row && row->received_steady_ns>=terminal_steady && stamp_of(row->state)>=terminal_ros &&
        stamp_of(row->state)>previous) {
        previous=stamp_of(row->state);
        const auto observed=observe_bounded_hand_effort(*row);
        std::array<unsigned,2> violations{};
        for (std::size_t i=0;i<2;++i) {
          violations[i] = (std::abs(row->state.reference.positions[i]-target)>1e-9 ? 1u : 0u) |
            (std::abs(row->state.reference.velocities[i])>1e-8 ? 2u : 0u) |
            (std::abs(row->state.feedback.positions[i]-target)>.004 ? 4u : 0u) |
            (std::abs(row->state.feedback.velocities[i])>.002 ? 8u : 0u) |
            (std::abs(observed.reconstructed_feedforward_n[i]-effort)>1e-6 ? 16u : 0u);
        }
        const bool aligned=violations[0]==0 && violations[1]==0;
        if (!samples.empty() || aligned) {
          if (!aligned || samples.size()>=4096) {
            std::lock_guard<std::mutex> lock(mutex_);
            interruption_.emplace(HoldInterruption{target,effort,terminal_ros,terminal_steady,pending_goal_id_,
              samples.size(),violations,samples.front(),samples.back(),*row});
            throw std::runtime_error("bounded hand terminal hold was interrupted");
          }
          samples.push_back(std::move(*row));
        }
        if (!samples.empty() && previous-stamp_of(samples.front().state)>=1000000000) {
          verify_bounded_hand_effort_hold(samples,target,effort,terminal_ros,terminal_steady);
          if (steady_ns()>=end) {break;}
          std::lock_guard<std::mutex> lock(mutex_);
          held_=effort;
          inflight_=false;
          require_hold_locked("post_terminal_hold");
          holds_.push_back({target,effort,terminal_ros,terminal_steady,pending_goal_id_,std::move(samples)});
          record("post_terminal_hold_verified");
          return;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    throw std::runtime_error("bounded hand hold exceeded the original five-second endpoint limit");
  }

  void finish(ComputationBudget & budget, bool actions_terminal)
  {
    if (!reservation_written_) {return;}
    if (!actions_terminal || inflight_ || held_ != 0.) {
      throw std::runtime_error("cannot restore hand clamp with held effort or unconfirmed motion");
    }
    check_controller(budget);
    check_parameters(true,budget);
    const auto fresh=wait_snapshot();
    for (const auto v:fresh.state.feedback.velocities) {
      if (std::abs(v)>.002) {throw std::runtime_error("restoring hand clamp requires fresh stationary zero-effort feedback");}
    }
    write_limits(20.,budget);
    check_parameters(false,budget);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!fault_.empty()) {throw std::runtime_error(fault_);}
    restored_=true;
    monitor_=false;
    record("restored_after_zero");
  }

  void retain_for_arm_stop()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!reservation_written_ || restored_ || held_!=0. || holds_.size()!=1 ||
      holds_.front().target!=.035 || holds_.front().effort!=0.)
    {
      throw std::runtime_error("bounded arm stop lacks the single verified open-hand hold");
    }
    require_hold_locked("arm_stop_hold");
    record("reservation_retained_for_arm_stop");
  }

  std::string report()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream out;
    out.precision(17);
    out << "{\"policy\":\"" << bounded_hand_policy << "\",\"reservation_applied\":"
        << (reservation_written_?"true":"false") << ",\"restoration_verified\":" << (restored_?"true":"false")
        << ",\"release_waveform\":\"" << (quintic_release_?"quintic_release_v1":"linear") << '"'
        << ",\"contact_force_measured\":false,\"maximum_command_output_n\":" << maximum_output_
        << ",\"holding_feedforward_n\":" << held_ << ",\"events\":[";
    for (std::size_t i=0;i<events_.size();++i) {
      if (i) {out << ',';}
      out << events_[i];
    }
    out << "],\"holds\":[";
    for (std::size_t i=0;i<holds_.size();++i) {
      if (i) {out << ',';}
      const auto & h=holds_[i];
      out << "{\"target_m\":" << h.target << ",\"feedforward_n\":" << h.effort
          << ",\"terminal_ros_ns\":" << h.terminal_ros << ",\"terminal_steady_ns\":" << h.terminal_steady
          << ",\"goal_uuid_hex\":\"" << h.goal_id << '"'
          << ",\"samples\":[";
      for (std::size_t j=0;j<h.samples.size();++j) {
        if (j) {out << ',';}
        write_sample(out,h.samples[j]);
      }
      out << "]}";
    }
    out << "],\"hold_interruption\":";
    if (interruption_) {
      const auto & f=*interruption_;
      out << "{\"target_m\":" << f.target << ",\"feedforward_n\":" << f.effort
          << ",\"terminal_ros_ns\":" << f.terminal_ros << ",\"terminal_steady_ns\":" << f.terminal_steady
          << ",\"goal_uuid_hex\":\"" << f.goal_id << "\",\"accepted_samples\":" << f.count
          << ",\"violation_masks\":[" << f.violations[0] << ',' << f.violations[1] << "],\"first\":";
      write_sample(out,f.first);
      out << ",\"previous\":";
      write_sample(out,f.previous);
      out << ",\"rejected\":";
      write_sample(out,f.rejected);
      out << '}';
    } else {out << "null";}
    if (first_open_alignment_) {
      const auto & a=*first_open_alignment_;
      out << ",\"first_open_clock_alignment\":{\"window_ns\":" << initial_open_window_ns << ",\"quarantined\":";
      write_clock_receipt(out,a.rejected);
      out << ",\"replacement\":";
      if (a.replacement) {write_clock_receipt(out,*a.replacement);} else {out << "null";}
      out << ",\"admitted\":";
      if (a.admitted) {write_clock_receipt(out,*a.admitted);} else {out << "null";}
      out << '}';
    }
    if (timing_rejection_) {
      const auto & t=*timing_rejection_;
      out << ",\"timing_rejection\":{\"checkpoint\":\"" << t.checkpoint
          << "\",\"cause\":\"" << t.receipt.cause
          << "\",\"header_sec\":" << t.receipt.header_sec
          << ",\"header_nanosec\":" << t.receipt.header_nanosec
          << ",\"observed_ros_ns\":" << t.receipt.observed_ros_ns
          << ",\"received_steady_ns\":" << t.receipt.received_steady_ns
          << ",\"observed_steady_ns\":" << t.receipt.observed_steady_ns << '}';
    }
    out << '}';
    return out.str();
  }

private:
  struct Hold
  {
    double target,effort;
    int64_t terminal_ros,terminal_steady;
    std::string goal_id;
    std::vector<BoundedHandEffortReceipt> samples;
  };
  struct HoldInterruption
  {
    double target,effort;
    int64_t terminal_ros,terminal_steady;
    std::string goal_id;
    std::size_t count;
    std::array<unsigned,2> violations;
    BoundedHandEffortReceipt first,previous,rejected;
  };
  struct TimingRejection
  {
    const char * checkpoint;
    BoundedHandEffortTimingRejection receipt;
  };
  struct FirstOpenAlignment
  {
    BoundedHandEffortReceipt rejected;
    std::optional<BoundedHandEffortReceipt> replacement,admitted;
  };
  static constexpr int64_t initial_open_window_ns=150000000;

  static int64_t steady_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  static int64_t stamp_of(const State & msg)
  {
    return static_cast<int64_t>(msg.header.stamp.sec)*1000000000LL+msg.header.stamp.nanosec;
  }

  void record(const char * kind)
  {
    if (events_.size()>=128) {throw std::runtime_error("native hand-effort runtime evidence capacity exceeded");}
    events_.push_back(std::string("{\"kind\":\"")+kind+"\",\"steady_ns\":"+std::to_string(steady_ns())+"}");
  }

  BoundedHandEffortReceipt live_receipt_locked()
  {
    if (!latest_) {throw std::runtime_error("bounded hand has no controller feedback");}
    return {*latest_,node_.now().nanoseconds(),received_,steady_ns()};
  }

  BoundedHandEffortObservation observe_receipt_locked(const BoundedHandEffortReceipt & receipt,const char * checkpoint)
  {
    BoundedHandEffortObservation result;
    try {
      result=observe_bounded_hand_effort(receipt);
    } catch (const BoundedHandEffortTimingRejection & error) {
      if (!timing_rejection_) {timing_rejection_.emplace(TimingRejection{checkpoint,error});}
      throw;
    }
    for (double e:receipt.state.output.effort) {maximum_output_=std::max(maximum_output_,std::abs(e));}
    verify_hold_observation_locked(receipt.state,result);
    return result;
  }

  BoundedHandEffortObservation observe_locked(const char * checkpoint)
  {
    return observe_receipt_locked(live_receipt_locked(),checkpoint);
  }

  void verify_hold_observation_locked(const State & state,const BoundedHandEffortObservation & result)
  {
    if (!inflight_) {
      for (std::size_t i=0;i<2;++i) {
        if (std::abs(result.reconstructed_feedforward_n[i]-held_)>1e-6 ||
          std::abs(state.reference.velocities[i])>1e-8)
        {
          throw std::runtime_error("bounded hand reference or feedforward unacknowledged");
        }
      }
    }
  }

  void require_hold_state_locked()
  {
    if (!fault_.empty() || !monitor_ || inflight_) {throw std::runtime_error("bounded hand hold state is not verified");}
  }

  void require_hold_locked(const char * checkpoint)
  {
    require_hold_state_locked();
    observe_locked(checkpoint);
  }

  static bool briefly_ahead_for_first_open(const BoundedHandEffortReceipt & receipt)
  {
    const auto & header=receipt.state.header.stamp;
    const auto stamp=stamp_of(receipt.state);
    return header.sec>=0 && header.nanosec<1000000000U && receipt.observed_ros_ns>0 &&
      stamp>receipt.observed_ros_ns && stamp-receipt.observed_ros_ns<=initial_open_window_ns &&
      receipt.received_steady_ns>=0 && receipt.observed_steady_ns>=receipt.received_steady_ns &&
      receipt.observed_steady_ns-receipt.received_steady_ns<=initial_open_window_ns;
  }

  static void verify_dispatch_reference(const State & state,const Prepared & prepared)
  {
    if (state.reference.positions!=prepared.reference) {
      throw std::runtime_error("latest bounded hand reference differs at dispatch");
    }
  }

  void verify_quarantined_receipt_locked(const BoundedHandEffortReceipt & receipt,const Prepared & prepared)
  {
    verify_hold_observation_locked(receipt.state,
      detail::bounded_hand_effort_values(receipt.state,stamp_of(receipt.state)));
    verify_dispatch_reference(receipt.state,prepared);
  }

  void verify_dispatch_receipt_locked(const BoundedHandEffortReceipt & receipt,const Prepared & prepared,
    const char * checkpoint)
  {
    observe_receipt_locked(receipt,checkpoint);
    verify_dispatch_reference(receipt.state,prepared);
  }

  std::optional<BoundedHandEffortReceipt> snapshot_if_aligned()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!fault_.empty()) {throw std::runtime_error(fault_);}
    const auto now=node_.now().nanoseconds();
    if (!latest_ || stamp_of(*latest_)>now) {return std::nullopt;}
    observe_locked("aligned_snapshot");
    return BoundedHandEffortReceipt{*latest_,now,received_,steady_ns()};
  }

  BoundedHandEffortReceipt wait_snapshot()
  {
    const auto end=steady_ns()+500000000;
    while (rclcpp::ok() && steady_ns()<end) {
      if (auto snapshot=snapshot_if_aligned()) {return std::move(*snapshot);}
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    throw std::runtime_error("fresh clock-aligned hand controller feedback unavailable");
  }

  template<class Client, class Request>
  auto rpc(const Client & client,const Request & request,const std::string & label,ComputationBudget & budget)
  {
    using namespace std::chrono_literals;
    budget.admit("hand_effort_"+label);
    const auto end=std::chrono::steady_clock::now()+1s;
    if (!client->wait_for_service(1s)) {throw std::runtime_error("hand effort service unavailable: "+label);}
    if (std::chrono::steady_clock::now()>=end) {throw std::runtime_error("hand effort service deadline: "+label);}
    auto f=client->async_send_request(request);
    if (f.wait_until(end)!=std::future_status::ready) {
      client->remove_pending_request(f);
      throw std::runtime_error("hand effort service deadline: "+label);
    }
    budget.check();
    return f.get();
  }

  void check_controller(ComputationBudget & budget)
  {
    const auto result=rpc(list_,std::make_shared<List::Request>(),"active_controller",budget);
    std::size_t matches=0;
    for (const auto & c:result->controller) {
      if (c.name!="panda_hand_controller") {continue;}
      ++matches;
      auto claimed=c.claimed_interfaces;
      std::sort(claimed.begin(),claimed.end());
      if (c.state!="active" || c.type!="joint_trajectory_controller/JointTrajectoryController" ||
        claimed!=std::vector<std::string>{"panda_finger_joint1/effort","panda_finger_joint2/effort"})
      {
        throw std::runtime_error("native bounded hand controller identity or claimed effort interfaces differ");
      }
    }
    if (matches!=1) {throw std::runtime_error("native bounded hand controller missing or ambiguous");}
    record("controller_identity_verified");
  }

  static std::vector<rclcpp::Parameter> parameters(bool reserved)
  {
    std::vector<rclcpp::Parameter> values{
      {"joints",std::vector<std::string>{"panda_finger_joint1","panda_finger_joint2"}},
      {"command_interfaces",std::vector<std::string>{"effort"}},
      {"state_interfaces",std::vector<std::string>{"position","velocity"}},
      {"interpolation_method","splines"},{"open_loop_control",false},{"interpolate_from_desired_state",false}};
    const auto cap=reserved ? 17. : 20.;
    for (const auto * joint:{"panda_finger_joint1","panda_finger_joint2"}) {
      const auto key=std::string("gains.")+joint+'.';
      values.emplace_back(key+"p",1200.);values.emplace_back(key+"i",0.);values.emplace_back(key+"d",4.);
      values.emplace_back(key+"u_clamp_min",-cap);values.emplace_back(key+"u_clamp_max",cap);
      values.emplace_back(key+"ff_velocity_scale",0.);values.emplace_back(key+"error_deadband",0.);
      values.emplace_back(key+"antiwindup_strategy","legacy");
    }
    return values;
  }

  void check_parameters(bool reserved,ComputationBudget & budget)
  {
    const auto expected=parameters(reserved);
    auto req=std::make_shared<Get::Request>();
    for (const auto & value:expected) {req->names.push_back(value.get_name());}
    const auto result=rpc(get_,req,reserved?"read_reserved":"read_original",budget);
    if (result->values.size()!=expected.size()) {throw std::runtime_error("hand parameter reply is incomplete");}
    for (std::size_t i=0;i<expected.size();++i) {
      const auto wanted=expected[i].get_parameter_value().to_value_msg();
      if (wanted!=result->values[i]) {throw std::runtime_error("hand controller parameter differs: "+req->names[i]);}
    }
    record(reserved?"reserved_parameters_verified":"original_parameters_verified");
  }

  void write_limits(double cap,ComputationBudget & budget)
  {
    auto req=std::make_shared<Set::Request>();
    for (const auto * joint:{"panda_finger_joint1","panda_finger_joint2"}) {
      const auto key=std::string("gains.")+joint+'.';
      req->parameters.push_back(rclcpp::Parameter(key+"u_clamp_min",-cap).to_parameter_msg());
      req->parameters.push_back(rclcpp::Parameter(key+"u_clamp_max",cap).to_parameter_msg());
    }
    if (!rpc(set_,req,cap==17.?"reserve":"restore",budget)->result.successful) {
      throw std::runtime_error("hand controller rejected atomic clamp change");
    }
    record(cap==17.?"reservation_acknowledged":"restoration_acknowledged");
  }

  static void write_clock_receipt(std::ostream & out,const BoundedHandEffortReceipt & r)
  {
    out << "{\"stamp_ns\":" << stamp_of(r.state) << ",\"observed_ros_ns\":" << r.observed_ros_ns
        << ",\"received_steady_ns\":" << r.received_steady_ns << ",\"observed_steady_ns\":" << r.observed_steady_ns << '}';
  }

  static void write_sample(std::ostream & out,const BoundedHandEffortReceipt & r)
  {
    out << "{\"stamp_ns\":" << stamp_of(r.state) << ",\"observed_ros_ns\":" << r.observed_ros_ns
        << ",\"received_steady_ns\":" << r.received_steady_ns << ",\"observed_steady_ns\":" << r.observed_steady_ns;
    const auto write=[&](const char * key,const auto & v) {out << ",\"" << key << "\":[" << v[0] << ',' << v[1] << ']';};
    write("reference_positions_m",r.state.reference.positions);write("reference_velocities_m_s",r.state.reference.velocities);
    write("feedback_positions_m",r.state.feedback.positions);write("feedback_velocities_m_s",r.state.feedback.velocities);
    write("error_positions_m",r.state.error.positions);write("error_velocities_m_s",r.state.error.velocities);
    write("commanded_output_effort_n",r.state.output.effort);
    out << '}';
  }

  rclcpp::Node & node_;
  const bool quintic_release_;
  rclcpp::Client<Get>::SharedPtr get_;
  rclcpp::Client<Set>::SharedPtr set_;
  rclcpp::Client<List>::SharedPtr list_;
  std::mutex mutex_;
  State::ConstSharedPtr latest_;
  int64_t received_{0};
  bool monitor_{false},reservation_written_{false},restored_{false},inflight_{false};
  double held_{0.},pending_target_{.035},maximum_output_{0.};
  std::string fault_,pending_goal_id_;
  std::vector<std::string> events_;
  std::vector<Hold> holds_;
  std::optional<HoldInterruption> interruption_;
  std::optional<TimingRejection> timing_rejection_;
  bool first_open_checked_{false};
  std::optional<FirstOpenAlignment> first_open_alignment_;
  rclcpp::Subscription<State>::SharedPtr reader_;
};
}  // namespace panda_manipulation_cpp
