#ifndef PANDA_PERIODIC_RENDER_DEFERRAL_HH_
#define PANDA_PERIODIC_RENDER_DEFERRAL_HH_

#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <optional>

namespace panda_sensor_diagnostics
{
#ifdef PANDA_BOUNDED_RENDER_RUNTIME_IDENTITY
[[gnu::used]] static constexpr char kBoundedRenderRuntime[] =
    "panda_serialized_bounded_periodic_render_20ms_v1";
#endif

class PeriodicRenderDeferral
{
  using Duration = std::chrono::steady_clock::duration;
  static constexpr auto limit = std::chrono::milliseconds(20);
  std::optional<Duration> firstDue;
  uint64_t deferred{0}, expired{0};
  int64_t maxDeferredAgeNs{0};

public:
  void Reset() {this->firstDue.reset();}

  bool ShouldDefer(Duration simTime, bool periodicOnly, bool runningFrame, bool advancing)
  {
    if (!periodicOnly || !runningFrame || !advancing)
    {
      this->Reset();
      return false;
    }
    if (!this->firstDue)
      this->firstDue = simTime;
    const auto age = simTime - *this->firstDue;
    if (age < Duration::zero() || age >= limit)
    {
      ++this->expired;
      this->Reset();
      return false;
    }
    ++this->deferred;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(age).count();
    if (ns > this->maxDeferredAgeNs)
      this->maxDeferredAgeNs = ns;
    return true;
  }

#ifdef PANDA_RENDER_DEFERRAL_REPORT_STATS
  ~PeriodicRenderDeferral()
  {
    std::fprintf(stderr, "PANDA_PERIODIC_RENDER_DEFER deferred=%" PRIu64
        " expired=%" PRIu64 " max_deferred_age_ns=%" PRId64 "\n",
        this->deferred, this->expired, this->maxDeferredAgeNs);
  }
#endif
};
}

#endif
