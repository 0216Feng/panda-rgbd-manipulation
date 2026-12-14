function(panda_replace_sensor_anchor source anchor replacement)
  set(text "${${source}}")
  string(FIND "${text}" "${anchor}" position)
  if(position LESS 0)
    message(FATAL_ERROR "Pinned Sensors patch anchor is missing")
  endif()
  string(REPLACE "${anchor}" "${replacement}" changed "${text}")
  string(LENGTH "${changed}" changed_size)
  string(LENGTH "${text}" size)
  string(LENGTH "${replacement}" replacement_size)
  string(LENGTH "${anchor}" anchor_size)
  math(EXPR expected_size "${size} + ${replacement_size} - ${anchor_size}")
  if(NOT changed_size EQUAL expected_size)
    message(FATAL_ERROR "Pinned Sensors patch anchor is not unique")
  endif()
  set(${source} "${changed}" PARENT_SCOPE)
endfunction()

# Used by both the installed opt-in plugin and the uninstalled timing observer.
function(panda_apply_periodic_render_deferral source)
  set(patched "${${source}}")
  panda_replace_sensor_anchor(patched [=[#include "Sensors.hh"]=] [=[#include "Sensors.hh"
#include "periodic_render_deferral.hh"]=])
  panda_replace_sensor_anchor(patched [=[  public: std::mutex renderUtilMutex;]=] [=[  public: std::mutex renderUtilMutex;
  public: panda_sensor_diagnostics::PeriodicRenderDeferral periodicDeferral;]=])
  panda_replace_sensor_anchor(patched [=[  GZ_PROFILE("Sensors::Reset");]=] [=[  GZ_PROFILE("Sensors::Reset");
  this->dataPtr->periodicDeferral.Reset();]=])
  panda_replace_sensor_anchor(patched [=[    // notify the render thread if updates are available
    if (hasRenderConnections ||
        this->dataPtr->nextUpdateTime <= _info.simTime ||
        this->dataPtr->renderUtil.PendingSensors() > 0 ||]=] [=[    const bool pendingSensors = this->dataPtr->renderUtil.PendingSensors() > 0;
    // notify the render thread if updates are available
    if (hasRenderConnections ||
        this->dataPtr->nextUpdateTime <= _info.simTime ||
        pendingSensors ||]=])
  panda_replace_sensor_anchor(patched [=[      if (this->dataPtr->disableOnDrainedBattery)
        this->dataPtr->UpdateBatteryState(_ecm);]=] [=[      const bool periodicOnly = !hasRenderConnections && !pendingSensors &&
          !this->dataPtr->forceUpdate && !this->dataPtr->disableOnDrainedBattery &&
          sensorsWithPendingTriggers.empty();
      // UpdateFromECM already ran. Keep sensor selection and the due time
      // unchanged so the next advancing step can schedule the latest scene.
      if (this->dataPtr->periodicDeferral.ShouldDefer(_info.simTime,
          periodicOnly, this->dataPtr->updateAvailable, !_info.paused && _info.dt.count() > 0))
      {
        return;
      }

      if (this->dataPtr->disableOnDrainedBattery)
        this->dataPtr->UpdateBatteryState(_ecm);]=])
  set(${source} "${patched}" PARENT_SCOPE)
endfunction()
