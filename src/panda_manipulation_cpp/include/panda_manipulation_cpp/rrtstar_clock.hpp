#pragma once

#include <ompl/util/Console.h>
#include <charconv>
#include <chrono>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <string_view>

namespace panda_manipulation_cpp
{
// One plan-only process owns one synchronous pipeline call. Never infer the
// first exact solution from the end of a solve or from an approximate path.
class RrtStarClock final : public ompl::msg::OutputHandler
{
public:
  using Clock = std::chrono::steady_clock;
  explicit RrtStarClock(bool enabled, bool connect = false)
  : enabled_(enabled), connect_(connect), previous_(ompl::msg::getOutputHandler()),
    level_(ompl::msg::getLogLevel())
  {
    if (enabled_) {
      ompl::msg::useOutputHandler(this);
      if (level_ > ompl::msg::LOG_INFO) {ompl::msg::setLogLevel(ompl::msg::LOG_INFO);}
    }
  }

  ~RrtStarClock() override
  {
    if (enabled_) {
      if (ompl::msg::getOutputHandler() == this) {ompl::msg::restorePreviousOutputHandler();}
      ompl::msg::setLogLevel(level_);
    }
  }

  void log(const std::string & text, ompl::msg::LogLevel level, const char * file, int line) override
  {
    const auto now = Clock::now();
    if (connect_ && text.find("[RRTConnectkConfigDefault]") != std::string::npos) {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (text.find("Adding approximate solution from planner ") != std::string::npos) {
        approximate_ = true;
      } else if (file && std::string_view(file).find("RRTConnect.cpp") != std::string_view::npos) {
        if (text.find(": Starting planning with ") != std::string::npos ||
          text.find(": Started planning with ") != std::string::npos)
        {
          if (++starts_ == 1) {start_ = now;}
        } else if (text.find(": Created ") != std::string::npos) {
          if (++ends_ == 1) {end_ = now;}
        }
      }
    }
    if (text.find("Adding approximate solution from planner ") != std::string::npos &&
      text.find("[RRTstarkConfigDefault]") != std::string::npos)
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      approximate_ = true;
    }
    if (file && std::string_view(file).find("RRTstar.cpp") != std::string_view::npos &&
      text.find("[RRTstarkConfigDefault]: ") != std::string::npos)
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (text.find(": Started planning with ") != std::string::npos) {
        if (++starts_ == 1) {start_ = now;}
      } else if (text.find(": Found an initial solution with a cost of ") != std::string::npos) {
        if (++hits_ == 1) {first_ = now;}
      } else if (text.find(": Created ") != std::string::npos &&
        text.find(" goal states in tree.") != std::string::npos)
      {
        if (++ends_ == 1) {
          end_ = now;
          const auto pos = text.find(" goal states in tree.");
          const auto begin = text.rfind(' ', pos - 1);
          if (begin != std::string::npos) {
            unsigned count = 0;
            const auto parsed = std::from_chars(text.data() + begin + 1, text.data() + pos, count);
            count_valid_ = parsed.ec == std::errc{} && parsed.ptr == text.data() + pos;
            exact_ = count != 0;
          }
        }
      }
    }
    if (previous_ && level >= level_) {previous_->log(text, level, file, line);}
  }

  // Standard RRTConnect terminates at its first connection. Report the
  // measured search interval separately and require successful adapters.
  std::string connection() const
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (starts_ != 1 || ends_ != 1 || end_ < start_) {return "{\"valid\":false}";}
    std::ostringstream out;
    out << std::setprecision(17) << "{\"valid\":true,\"search_s\":"
        << std::chrono::duration<double>(end_ - start_).count()
        << ",\"approximate\":" << (approximate_ ? "true" : "false") << "}";
    return out.str();
  }

  std::string result() const
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream out;
    out << std::setprecision(17);
    if (starts_ != 1 || ends_ != 1 || !count_valid_ || (exact_ && approximate_) ||
      hits_ != static_cast<int>(exact_) ||
      end_ < start_ || (hits_ && (first_ < start_ || first_ > end_)))
    {
      out << "{\"valid\":false,\"starts\":" << starts_ << ",\"ends\":" << ends_
          << ",\"hits\":" << hits_ << "}";
    } else {
      out << "{\"valid\":true,\"search_s\":" << std::chrono::duration<double>(end_ - start_).count()
          << ",\"approximate\":" << (approximate_ ? "true" : "false") << ",\"first_s\":";
      if (hits_) {out << std::chrono::duration<double>(first_ - start_).count();}
      else {out << "null";}
      out << "}";
    }
    return out.str();
  }

private:
  bool enabled_, connect_;
  ompl::msg::OutputHandler * previous_;
  ompl::msg::LogLevel level_;
  mutable std::mutex mutex_;
  int starts_{0}, hits_{0}, ends_{0};
  bool exact_{false}, count_valid_{false}, approximate_{false};
  Clock::time_point start_, first_, end_;
};
}  // namespace panda_manipulation_cpp
