cmake_minimum_required(VERSION 3.16)
project(panda_sensor_wait_diagnostic LANGUAGES CXX)
include(CTest)
option(PANDA_DEFER_PERIODIC_RENDER "Build the private bounded render-deferral treatment" OFF)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Threads REQUIRED)
find_package(gz-sim8 8.11.0 EXACT REQUIRED COMPONENTS rendering)
find_package(gz-common5 REQUIRED)
find_package(gz-rendering8 REQUIRED)
find_package(gz-sensors8 REQUIRED COMPONENTS boundingbox_camera camera depth_camera gpu_lidar lidar rgbd_camera segmentation_camera thermal_camera wide_angle_camera)

set(sensor_package "${CMAKE_CURRENT_SOURCE_DIR}/../../../src/panda_gazebo_sensors")
set(vendor "${sensor_package}/third_party/gz_sim8")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${vendor}/Sensors.cc" "${vendor}/Sensors.hh")
file(SHA256 "${vendor}/Sensors.cc" source_hash)
file(SHA256 "${vendor}/Sensors.hh" header_hash)
if(NOT source_hash STREQUAL "e2ada7cacf385a0397d63557ea8203524c7e057d721e5ae21401a540ed691374" OR
   NOT header_hash STREQUAL "f9fc3a237d77c7b2ab2402f27652c51a2c1a4017c00c2b9ee5d32528e69f9f50")
  message(FATAL_ERROR "Expected the pinned serialized Sensors implementation")
endif()

include("${sensor_package}/cmake/PeriodicRenderDeferral.cmake")
# The observer is not installed or part of the release executable manifest.
file(READ "${vendor}/Sensors.cc" witness)
if(PANDA_DEFER_PERIODIC_RENDER)
  panda_apply_periodic_render_deferral(witness)
endif()
panda_replace_sensor_anchor(witness [=[#include "Sensors.hh"]=] [=[#include "Sensors.hh"
#include "sensor_wait_trace.hh"]=])
panda_replace_sensor_anchor(witness "  public: std::mutex renderUtilMutex;" [=[  public: std::mutex renderUtilMutex;
  public: panda_sensor_diagnostics::WaitTrace waitTrace;]=])
panda_replace_sensor_anchor(witness [=[  gzdbg << "Configuring Sensors system" << std::endl;]=] [=[  gzdbg << "Configuring Sensors system" << std::endl;
  if (_sdf && _sdf->HasElement("panda_wait_trace"))
    this->dataPtr->waitTrace.Open(_sdf->Get<std::string>("panda_wait_trace"));]=])
panda_replace_sensor_anchor(witness [=[      std::unique_lock<std::mutex> lock(this->dataPtr->renderUtilMutex);
      this->dataPtr->updateTimeCv.wait]=] [=[      auto watched = this->dataPtr->waitTrace.Watch(_info, 0);
      std::unique_lock<std::mutex> lock(this->dataPtr->renderUtilMutex);
      watched.Locked();
      this->dataPtr->updateTimeCv.wait]=])
panda_replace_sensor_anchor(witness [=[      this->dataPtr->renderUtil.UpdateFromECM(_info, _ecm);]=] [=[      watched.Returned();
      this->dataPtr->renderUtil.UpdateFromECM(_info, _ecm);]=])
panda_replace_sensor_anchor(witness [=[        std::unique_lock<std::mutex> cvLock(this->dataPtr->renderMutex);
        this->dataPtr->renderCv.wait(cvLock, [this] {
          return !this->dataPtr->running || !this->dataPtr->updateAvailable; });]=] [=[        auto watched = this->dataPtr->waitTrace.Watch(_info, 1);
        std::unique_lock<std::mutex> cvLock(this->dataPtr->renderMutex);
        watched.Locked();
        this->dataPtr->renderCv.wait(cvLock, [this] {
          return !this->dataPtr->running || !this->dataPtr->updateAvailable; });
        watched.Returned();]=])

set(generated "${CMAKE_CURRENT_BINARY_DIR}/Sensors_wait_witness.cc")
file(WRITE "${generated}" "${witness}")
add_library(panda_sensor_wait_witness SHARED "${generated}")
target_include_directories(panda_sensor_wait_witness PRIVATE "${vendor}" "${CMAKE_CURRENT_SOURCE_DIR}" "${sensor_package}/include")
if(PANDA_DEFER_PERIODIC_RENDER)
  target_compile_definitions(panda_sensor_wait_witness PRIVATE PANDA_RENDER_DEFERRAL_REPORT_STATS)
endif()
target_link_libraries(panda_sensor_wait_witness PRIVATE Threads::Threads
  gz-sim8::gz-sim8 gz-sim8::rendering gz-common5::gz-common5 gz-rendering8::gz-rendering8
  gz-sensors8::boundingbox_camera gz-sensors8::camera gz-sensors8::depth_camera gz-sensors8::gpu_lidar
  gz-sensors8::gz-sensors8 gz-sensors8::lidar gz-sensors8::rgbd_camera gz-sensors8::segmentation_camera
  gz-sensors8::thermal_camera gz-sensors8::wide_angle_camera)

if(BUILD_TESTING)
  add_executable(test_periodic_render_deferral "${sensor_package}/test/test_periodic_render_deferral.cc")
  target_include_directories(test_periodic_render_deferral PRIVATE "${sensor_package}/include")
  add_test(NAME periodic_render_deferral COMMAND test_periodic_render_deferral)
endif()
