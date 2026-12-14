#ifndef PANDA_GAZEBO_SENSOR_WAIT_TRACE_HH_
#define PANDA_GAZEBO_SENSOR_WAIT_TRACE_HH_

#include <gz/sim/System.hh>

#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <fcntl.h>
#include <string>
#include <unistd.h>
#include <vector>

namespace panda_sensor_diagnostics
{
class WaitTrace
{
  static constexpr std::size_t capacity = 524288;
  using Clock = std::chrono::steady_clock;

  static int64_t Nanoseconds(Clock::duration time)
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(time).count();
  }

  struct Row
  {
    uint64_t iteration{};
    int64_t sim{}, begin{}, locked{}, returned{};
    int kind{};
  };

  FILE *output{nullptr};
  std::vector<Row> rows;
  std::size_t rejected{0};

  void Store(const Row &row)
  {
    if (!row.returned || rows.size() >= capacity) {++rejected;return;}
    rows.push_back(row);
  }

public:
  WaitTrace() = default;
  WaitTrace(const WaitTrace &) = delete;
  WaitTrace &operator=(const WaitTrace &) = delete;

  void Open(const std::string &path)
  {
    if (output || path.empty() || path.front() != '/') {return;}
    const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0) {return;}
    output = fdopen(fd, "w");
    if (!output) {close(fd);return;}
    rows.reserve(capacity);
  }

  class Span
  {
    WaitTrace *trace;
    Row row;

  public:
    Span(WaitTrace *owner, const gz::sim::UpdateInfo &info, int kind)
    : trace(owner)
    {
      if (trace)
      {
        row = {info.iterations, Nanoseconds(info.simTime), Nanoseconds(Clock::now().time_since_epoch()), 0, 0, kind};
      }
    }
    Span(const Span &) = delete;
    Span &operator=(const Span &) = delete;
    void Locked() {if (trace) {row.locked = Nanoseconds(Clock::now().time_since_epoch());}}
    void Returned() {if (trace) {row.returned = Nanoseconds(Clock::now().time_since_epoch());}}
    ~Span() {if (trace) {trace->Store(row);}}
  };

  Span Watch(const gz::sim::UpdateInfo &info, int kind)
  {
    return Span(output && !info.paused && info.dt.count() > 0 ? this : nullptr, info, kind);
  }

  ~WaitTrace()
  {
    if (!output) {return;}
    std::fputs("iteration,sim_ns,wait,begin_ns,locked_ns,returned_ns\n", output);
    for (const auto &r : rows)
    {
      std::fprintf(output, "%" PRIu64 ",%" PRId64 ",%d,%" PRId64 ",%" PRId64 ",%" PRId64 "\n",
        r.iteration, r.sim, r.kind, r.begin, r.locked, r.returned);
    }
    std::fprintf(output, "#status,%ld,%zu,%zu\n", static_cast<long>(getpid()), rows.size(), rejected);
    const bool good = !std::ferror(output);
    const int status = std::fclose(output);
    std::fprintf(stderr, "PANDA_SENSOR_WAIT_WITNESS finalized=%d\n", static_cast<int>(good && !status));
  }
};
}

#endif
