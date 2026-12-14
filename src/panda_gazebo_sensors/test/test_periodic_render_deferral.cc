#include "periodic_render_deferral.hh"

int main()
{
  using namespace std::chrono_literals;
  panda_sensor_diagnostics::PeriodicRenderDeferral policy;
  if (policy.ShouldDefer(10ms, false, true, true) ||
      policy.ShouldDefer(10ms, true, false, true) ||
      policy.ShouldDefer(10ms, true, true, false))
    return 1;

  for (auto age = 0ms; age < 20ms; age += 1ms)
    if (!policy.ShouldDefer(100ms + age, true, true, true))
      return 2;
  if (policy.ShouldDefer(120ms, true, true, true))
    return 3;

  if (!policy.ShouldDefer(200ms, true, true, true) ||
      policy.ShouldDefer(207ms, true, false, true) ||
      !policy.ShouldDefer(224ms, true, true, true) ||
      policy.ShouldDefer(223ms, true, true, true))
    return 4;
  if (!policy.ShouldDefer(240ms, true, true, true))
    return 5;
  policy.Reset();
  if (!policy.ShouldDefer(1ms, true, true, true))
    return 6;
}
