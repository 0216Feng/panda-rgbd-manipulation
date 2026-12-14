#pragma once
#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
inline constexpr const char * computation_budget_policy="shared_task_computation_budget_v1";
struct ComputationBudgetEvent {std::string kind,label;double at,consumed;bool request_completed=false;};
class ComputationBudget
{
public:
  using Clock=std::function<double()>;
  explicit ComputationBudget(Clock clock=[](){return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();}):clock_(std::move(clock)) {}
  void start() {
    if (started_ || terminal_) {throw std::runtime_error("computation budget cannot restart");}
    tick();started_=true;record("start","shared_initial_admission");
  }
  double check() {
    if (!started_ || terminal_) {throw std::runtime_error("computation budget not running");}
    tick();
    if (consumed_>=40.) {
      if (!exhausted_) {exhausted_=true;record("exhausted","");}
      throw std::runtime_error("shared computation budget exhausted; controller admission closed");
    }
    return 40.-consumed_;
  }
  double admit(const std::string & label) {
    if (events_.size()>=1019) {throw std::runtime_error("computation budget evidence capacity reached");}
    const double remaining=check();
    if (!paused_.empty()) {throw std::runtime_error("work admission during controller wait");}
    record("admission",label);return remaining;
  }
  void pause_controller(const std::string & label) {admit(label);paused_=label;record("controller_wait_begin",label);}
  void resume_controller(const std::string & label,bool completed) {
    if (terminal_) {return;}
    if (paused_!=label) {throw std::runtime_error("controller wait identity differs");}
    tick();paused_.clear();record("controller_wait_end",label);events_.back().request_completed=completed;
  }
  void finish(bool success) {
    if (terminal_) {
      if (success && (exhausted_ || events_.back().kind!="finish_success")) {throw std::runtime_error("late budget success");}
      return;
    }
    if (success) {check();if (!paused_.empty()) {throw std::runtime_error("unresolved controller wait");}}
    else if (started_) {tick();}
    record(success ? "finish_success" : "finish_failed","");terminal_=true;
  }
  void observe() {if (started_ && !terminal_) {tick();record("observation","");}}
  const std::vector<ComputationBudgetEvent> & events() const {return events_;}
  double consumed() const {return consumed_;}
  double last_observed_monotonic_s() const {return last_;}
  bool started() const {return started_;}
  bool terminal() const {return terminal_;}
  bool exhausted() const {return exhausted_;}
  bool paused() const {return !paused_.empty();}
private:
  void tick() {
    const double now=clock_();
    if (!std::isfinite(now) || (has_time_ && now<last_)) {throw std::runtime_error("computation budget clock invalid");}
    if (started_ && !terminal_ && paused_.empty()) {consumed_+=now-last_;}
    last_=now;has_time_=true;
  }
  void record(const std::string & kind,const std::string & label) {
    if (events_.size()>=1024) {throw std::runtime_error("computation budget evidence capacity exceeded");}
    events_.push_back({kind,label,last_,consumed_});
  }
  Clock clock_;std::vector<ComputationBudgetEvent> events_;std::string paused_;
  double consumed_=0.,last_=0.;bool has_time_=false,started_=false,terminal_=false,exhausted_=false;
};
}
