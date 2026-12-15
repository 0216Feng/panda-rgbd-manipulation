cmake_minimum_required(VERSION 3.16)
project(panda_manipulation_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_planners_ompl REQUIRED)
# Jazzy 2.12.4 binaries can export moveit_planners_ompl while shipping moveit_planners.
get_filename_component(moveit_ompl_prefix "${moveit_planners_ompl_DIR}/../../.." ABSOLUTE)
if(moveit_planners_ompl_VERSION VERSION_EQUAL "2.12.4" AND
   NOT EXISTS "${moveit_ompl_prefix}/include/moveit_planners_ompl" AND
   EXISTS "${moveit_ompl_prefix}/include/moveit_planners/moveit/ompl_interface/ompl_interface.hpp")
  foreach(ompl_target moveit_planners_ompl::moveit_ompl_interface moveit_planners_ompl::moveit_ompl_planner_plugin)
    get_target_property(ompl_includes ${ompl_target} INTERFACE_INCLUDE_DIRECTORIES)
    list(REMOVE_ITEM ompl_includes "${moveit_ompl_prefix}/include/moveit_planners_ompl")
    list(APPEND ompl_includes "${moveit_ompl_prefix}/include/moveit_planners")
    set_target_properties(${ompl_target} PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "${ompl_includes}")
  endforeach()
  message(WARNING "Using verified MoveIt 2.12.4 OMPL header layout compatibility")
endif()
find_package(pluginlib REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_move_group REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)
find_package(rmw_fastrtps_shared_cpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/EvaluateTrajectoryClearance.srv"
  "srv/EvaluatePayloadPrediction.srv"
  "srv/RetimeArmTrajectory.srv"
  "srv/VerifyStationaryAlignment.srv"
  "srv/ReadSceneOrigin.srv"
  "msg/ConditionedPlanReport.msg"
  DEPENDENCIES moveit_msgs geometry_msgs std_msgs
)

add_library(trajectory_quality src/trajectory_quality.cpp)
target_compile_features(trajectory_quality PUBLIC cxx_std_17)
target_include_directories(
  trajectory_quality
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(trajectory_quality trajectory_msgs)

add_executable(trajectory_metrics_node src/trajectory_metrics_node.cpp)
target_link_libraries(trajectory_metrics_node trajectory_quality)
ament_target_dependencies(
  trajectory_metrics_node
  moveit_msgs
  rclcpp
  std_msgs
  trajectory_msgs
)

add_executable(trajectory_clearance_server src/trajectory_clearance_server.cpp)
ament_target_dependencies(
  trajectory_clearance_server
  geometric_shapes
  moveit_core
  moveit_msgs
  moveit_ros_planning
  rclcpp
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(trajectory_clearance_server "${cpp_typesupport_target}")
target_include_directories(trajectory_clearance_server PRIVATE include)

add_executable(payload_prediction_server src/payload_prediction_server.cpp src/velocity_limited_descent.cpp src/transfer_spline_guard.cpp src/reachable_pre_place.cpp)
target_include_directories(payload_prediction_server PRIVATE include)
ament_target_dependencies(payload_prediction_server moveit_core moveit_msgs moveit_ros_planning rclcpp trajectory_msgs)
target_link_libraries(payload_prediction_server "${cpp_typesupport_target}")

add_executable(check_loaded_endpoint src/check_loaded_endpoint.cpp src/transfer_spline_guard.cpp)
set(ik_vendor_dir "${CMAKE_CURRENT_SOURCE_DIR}/third_party/franka_analytical_ik")
file(SHA256 "${ik_vendor_dir}/franka_ik_He.hpp" ik_header_hash)
file(SHA256 "${ik_vendor_dir}/LICENSE" ik_license_hash)
if(NOT ik_header_hash STREQUAL "7bab69f0c43bfb3bb640a52b244585368d10c8dd0f251d683b3be4f03f94e3a1"
   OR NOT ik_license_hash STREQUAL "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4")
  message(FATAL_ERROR "Panda analytical IK source or license does not match the pinned revision")
endif()
add_library(panda_hand_ik STATIC src/analytical_ik.cpp)
set_target_properties(panda_hand_ik PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(panda_hand_ik PRIVATE "${ik_vendor_dir}"
  PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>" "$<INSTALL_INTERFACE:include>")
target_link_libraries(panda_hand_ik PRIVATE Eigen3::Eigen)
ament_export_dependencies(Eigen3)
install(DIRECTORY "${ik_vendor_dir}" DESTINATION share/${PROJECT_NAME}/third_party)
pybind11_add_module(endpoint_fk src/endpoint_fk_bindings.cpp)
target_link_libraries(endpoint_fk PRIVATE panda_hand_ik)
target_compile_definitions(endpoint_fk PRIVATE PANDA_INSTALLED_ANALYTICAL_IK)
target_include_directories(endpoint_fk PRIVATE include)
ament_target_dependencies(endpoint_fk PUBLIC kdl_parser orocos_kdl)
ament_get_python_install_dir(panda_python_install_dir)
install(TARGETS endpoint_fk LIBRARY DESTINATION "${panda_python_install_dir}/${PROJECT_NAME}")
ament_export_dependencies(kdl_parser orocos_kdl_vendor orocos_kdl)
target_include_directories(check_loaded_endpoint PRIVATE include)
ament_target_dependencies(check_loaded_endpoint geometric_shapes moveit_core moveit_msgs moveit_ros_planning rclcpp trajectory_msgs)
target_link_libraries(check_loaded_endpoint "${cpp_typesupport_target}")

add_executable(preclose_geometry_audit src/preclose_geometry_audit.cpp)
target_include_directories(preclose_geometry_audit PRIVATE include)
ament_target_dependencies(preclose_geometry_audit moveit_core moveit_msgs moveit_ros_planning rclcpp shape_msgs)

find_package(RapidJSON REQUIRED)
add_executable(held_state_reader src/held_state_reader.cpp)
target_include_directories(held_state_reader PRIVATE include ${RAPIDJSON_INCLUDE_DIRS})
ament_target_dependencies(held_state_reader rclcpp rmw ros_gz_interfaces rosgraph_msgs geometry_msgs std_msgs std_srvs)
install(TARGETS held_state_reader DESTINATION lib/${PROJECT_NAME})
add_executable(pulse_stream_witness src/pulse_stream_witness.cpp)
target_include_directories(pulse_stream_witness PRIVATE ${RAPIDJSON_INCLUDE_DIRS})
ament_target_dependencies(pulse_stream_witness rclcpp rmw std_msgs)
install(TARGETS pulse_stream_witness DESTINATION lib/${PROJECT_NAME})
add_executable(native_source_fault_fixture src/native_source_fault_fixture.cpp)
target_include_directories(native_source_fault_fixture PRIVATE include ${RAPIDJSON_INCLUDE_DIRS})
ament_target_dependencies(native_source_fault_fixture moveit_core moveit_msgs shape_msgs rclcpp rmw rmw_fastrtps_shared_cpp)
add_executable(recovery_admission_audit src/recovery_admission_audit.cpp)
target_include_directories(recovery_admission_audit PRIVATE include ${RAPIDJSON_INCLUDE_DIRS})
ament_target_dependencies(recovery_admission_audit moveit_core moveit_msgs geometry_msgs sensor_msgs shape_msgs tf2_eigen)

add_library(conditioned_ompl_planner SHARED src/conditioned_ompl_planner.cpp src/private_corridor_ompl_planner.cpp src/typed_totg_adapter.cpp)
target_include_directories(conditioned_ompl_planner PRIVATE include)
ament_target_dependencies(conditioned_ompl_planner moveit_core moveit_planners_ompl pluginlib rclcpp)
target_link_libraries(conditioned_ompl_planner "${cpp_typesupport_target}")
target_link_libraries(conditioned_ompl_planner Boost::headers)
option(PANDA_FAST_SOFT_COST "Experimental seven-axis conditioning cost for planning studies" OFF)
if(PANDA_FAST_SOFT_COST)
  target_sources(conditioned_ompl_planner PRIVATE src/conditioning_chain.cpp)
  target_compile_definitions(conditioned_ompl_planner PRIVATE PANDA_FAST_SOFT_COST)
endif()
option(PANDA_FEASIBLE_FIRST "Experimental RRTConnect seed and cost-guided shortcuts" OFF)
if(PANDA_FEASIBLE_FIRST)
  if(NOT PANDA_FAST_SOFT_COST)
    message(FATAL_ERROR "PANDA_FEASIBLE_FIRST requires PANDA_FAST_SOFT_COST")
  endif()
  target_compile_definitions(conditioned_ompl_planner PRIVATE PANDA_FEASIBLE_FIRST)
endif()
pluginlib_export_plugin_description_file(moveit_core conditioned_ompl_plugin.xml)
install(TARGETS conditioned_ompl_planner LIBRARY DESTINATION lib)
add_library(owned_execute_capability SHARED src/owned_execute_capability.cpp src/scene_origin_capability.cpp)
target_include_directories(owned_execute_capability PRIVATE include)
ament_target_dependencies(owned_execute_capability moveit_ros_move_group moveit_ros_planning moveit_msgs rclcpp rclcpp_action pluginlib std_srvs)
target_link_libraries(owned_execute_capability "${cpp_typesupport_target}")
pluginlib_export_plugin_description_file(moveit_ros_move_group owned_execute_plugin.xml)
install(TARGETS owned_execute_capability LIBRARY DESTINATION lib)

add_executable(mtc_plan_smoke src/mtc_plan_smoke.cpp)
if(PANDA_FEASIBLE_FIRST)
  target_compile_definitions(mtc_plan_smoke PRIVATE PANDA_STAGE_AUDIT)
endif()
target_include_directories(mtc_plan_smoke PRIVATE include)
target_link_libraries(mtc_plan_smoke trajectory_quality)
ament_target_dependencies(
  mtc_plan_smoke
  geometry_msgs
  geometric_shapes
  moveit_core
  moveit_planners_ompl
  moveit_msgs
  moveit_task_constructor_core
  rclcpp
  shape_msgs
  std_msgs
)

option(PANDA_NATIVE_CLOCK_RECOVERY_PROBE "Compile only the isolated pre-command clock recovery path" OFF)
add_executable(mtc_manipulation_smoke src/mtc_manipulation_smoke.cpp)
if(PANDA_NATIVE_CLOCK_RECOVERY_PROBE)
  target_compile_definitions(mtc_manipulation_smoke PRIVATE PANDA_NATIVE_CLOCK_RECOVERY_PROBE=1)
endif()
target_link_libraries(mtc_manipulation_smoke panda_hand_ik)
target_include_directories(mtc_manipulation_smoke PRIVATE include)
ament_target_dependencies(
  mtc_manipulation_smoke
  kdl_parser
  orocos_kdl
  action_msgs
  std_srvs
  control_msgs
  controller_manager_msgs
  geometry_msgs
  geometric_shapes
  moveit_core
  moveit_msgs
  moveit_task_constructor_core
  rclcpp
  rclcpp_action
  rosgraph_msgs
  sensor_msgs
  ros_gz_interfaces
  shape_msgs
  std_msgs
  tf2_eigen
  rmw
  rmw_fastrtps_shared_cpp
)

option(PANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX "Build the isolated MoveIt 2.12.4 entry-point fix" ON)
if(PANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX)
  if(NOT moveit_ros_move_group_VERSION VERSION_EQUAL "2.12.4")
    message(FATAL_ERROR "Lifecycle entry point requires MoveIt 2.12.4; review the pinned source or disable PANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX")
  endif()
  add_executable(move_group_lifecycle third_party/moveit2/move_group.cpp)
  ament_target_dependencies(move_group_lifecycle moveit_ros_move_group)
  install(TARGETS move_group_lifecycle RUNTIME DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY third_party/moveit2 DESTINATION share/${PROJECT_NAME}/third_party)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(conditioned_ompl_planner PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(trajectory_quality PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(trajectory_metrics_node PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(trajectory_clearance_server PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(payload_prediction_server PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(preclose_geometry_audit PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(recovery_admission_audit PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(mtc_plan_smoke PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(mtc_manipulation_smoke PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(native_source_fault_fixture PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  TARGETS trajectory_quality panda_hand_ik
  EXPORT export_trajectory_quality
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(
  TARGETS trajectory_metrics_node trajectory_clearance_server payload_prediction_server check_loaded_endpoint mtc_plan_smoke
    mtc_manipulation_smoke preclose_geometry_audit recovery_admission_audit native_source_fault_fixture
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_analytical_ik test/test_analytical_ik.cpp)
  ament_add_gtest(test_outside_branch_stage test/test_outside_branch_stage.cpp)
  target_link_libraries(test_outside_branch_stage panda_hand_ik)
  ament_target_dependencies(test_outside_branch_stage geometry_msgs moveit_core moveit_ros_planning moveit_task_constructor_core)
  target_link_libraries(test_analytical_ik panda_hand_ik)
  ament_add_gtest(test_admission_fk test/test_admission_fk.cpp)
  target_include_directories(test_admission_fk PRIVATE include)
  ament_target_dependencies(test_admission_fk kdl_parser orocos_kdl)
  find_package(urdf REQUIRED)
  find_package(srdfdom REQUIRED)
  ament_add_gtest(test_command_world_clearance test/test_command_world_clearance.cpp)
  target_include_directories(test_command_world_clearance PRIVATE include)
  ament_target_dependencies(test_command_world_clearance moveit_core moveit_ros_planning geometric_shapes urdf srdfdom moveit_msgs shape_msgs)
  ament_add_gtest(test_native_arm_cancel_probe test/test_native_arm_cancel_probe.cpp)
  target_include_directories(test_native_arm_cancel_probe PRIVATE include)
  ament_target_dependencies(test_native_arm_cancel_probe sensor_msgs)
  ament_add_gtest(test_owned_execute_server test/test_owned_execute_server.cpp)
  target_include_directories(test_owned_execute_server PRIVATE include)
  ament_target_dependencies(test_owned_execute_server rclcpp rclcpp_action moveit_msgs action_msgs)
  ament_add_gtest(test_shared_grasp_candidates test/test_shared_grasp_candidates.cpp)
  target_include_directories(test_shared_grasp_candidates PRIVATE include ${RAPIDJSON_INCLUDE_DIRS})
  ament_target_dependencies(test_shared_grasp_candidates geometry_msgs)
  ament_add_gtest(test_conditioning_quadrature test/test_conditioning_quadrature.cpp)
  target_include_directories(test_conditioning_quadrature PRIVATE include)
  target_link_libraries(test_conditioning_quadrature Boost::headers)
  ament_add_gtest(test_conditioning_reference test/test_conditioning_reference.cpp)
  target_include_directories(test_conditioning_reference PRIVATE include)
  target_link_libraries(test_conditioning_reference Boost::headers)
  ament_add_gtest(test_conditioning_trajectory_metrics test/test_conditioning_trajectory_metrics.cpp)
  target_include_directories(test_conditioning_trajectory_metrics PRIVATE include)
  ament_target_dependencies(test_conditioning_trajectory_metrics moveit_core urdf srdfdom)
  ament_add_gtest(test_conditioning_chain test/test_conditioning_chain.cpp src/conditioning_chain.cpp)
  target_include_directories(test_conditioning_chain PRIVATE include)
  ament_target_dependencies(test_conditioning_chain moveit_core urdf srdfdom)
  ament_add_gtest(test_rrtstar_clock test/test_rrtstar_clock.cpp)
  target_include_directories(test_rrtstar_clock PRIVATE include)
  ament_target_dependencies(test_rrtstar_clock moveit_core moveit_planners_ompl rclcpp)
  ament_add_gtest(test_feasible_first test/test_feasible_first.cpp)
  target_include_directories(test_feasible_first PRIVATE include)
  ament_target_dependencies(test_feasible_first moveit_core moveit_planners_ompl rclcpp)
  ament_add_gtest(test_conditioning_policy test/test_conditioning_policy.cpp)
  target_include_directories(test_conditioning_policy PRIVATE include)
  ament_target_dependencies(test_conditioning_policy moveit_core)
  ament_add_gtest(test_trajectory_quality test/test_trajectory_quality.cpp)
  target_link_libraries(test_trajectory_quality trajectory_quality)
  ament_add_gtest(test_plane_clearance test/test_plane_clearance.cpp)
  target_include_directories(test_plane_clearance PRIVATE include)
  ament_target_dependencies(test_plane_clearance geometric_shapes)
  ament_add_gtest(test_measured_start_state test/test_measured_start_state.cpp)
  target_include_directories(test_measured_start_state PRIVATE include)
  ament_target_dependencies(test_measured_start_state sensor_msgs)
  ament_add_gtest(test_initial_joint_ingress test/test_initial_joint_ingress.cpp)
  target_include_directories(test_initial_joint_ingress PRIVATE include)
  ament_add_gtest(test_native_clock_reenrollment test/test_native_clock_reenrollment.cpp)
  target_include_directories(test_native_clock_reenrollment PRIVATE include)
  ament_add_gtest(test_mtc_execution_contract test/test_mtc_execution_contract.cpp)
  target_include_directories(test_mtc_execution_contract PRIVATE include)
  ament_target_dependencies(test_mtc_execution_contract control_msgs geometry_msgs moveit_msgs trajectory_msgs)
  ament_add_gtest(test_native_bounded_hand_runtime test/test_native_bounded_hand_runtime.cpp)
  target_include_directories(test_native_bounded_hand_runtime PRIVATE include)
  ament_target_dependencies(test_native_bounded_hand_runtime
    control_msgs controller_manager_msgs geometry_msgs moveit_msgs rclcpp rclcpp_action trajectory_msgs)
  ament_add_gtest(test_execution_scene_readback test/test_execution_scene_readback.cpp)
  target_include_directories(test_execution_scene_readback PRIVATE include)
  ament_target_dependencies(test_execution_scene_readback moveit_core moveit_msgs shape_msgs)
  ament_add_gtest(test_shared_payload_contact test/test_shared_payload_contact.cpp)
  target_include_directories(test_shared_payload_contact PRIVATE include)
  ament_target_dependencies(test_shared_payload_contact moveit_core moveit_msgs shape_msgs)
  ament_add_gtest(test_payload_prediction_scene test/test_payload_prediction_scene.cpp)
  target_include_directories(test_payload_prediction_scene PRIVATE include)
  ament_target_dependencies(test_payload_prediction_scene moveit_core moveit_msgs shape_msgs urdf srdfdom rclcpp rmw rmw_fastrtps_shared_cpp)
  ament_add_gtest(test_prediction_validity_audit test/test_prediction_validity_audit.cpp)
  ament_add_gtest(test_ompl_response_timing test/test_ompl_response_timing.cpp)
  target_include_directories(test_ompl_response_timing PRIVATE include)
  ament_target_dependencies(test_ompl_response_timing moveit_core rclcpp)
  target_include_directories(test_prediction_validity_audit PRIVATE include)
  ament_add_gtest(test_ik_consistency test/test_ik_consistency.cpp)
  ament_add_gtest(test_velocity_limited_descent test/test_velocity_limited_descent.cpp src/velocity_limited_descent.cpp)
  target_include_directories(test_velocity_limited_descent PRIVATE include)
  ament_target_dependencies(test_velocity_limited_descent moveit_core urdf srdfdom)
  ament_add_gtest(test_transfer_spline_guard test/test_transfer_spline_guard.cpp src/transfer_spline_guard.cpp)
  target_include_directories(test_transfer_spline_guard PRIVATE include)
  ament_target_dependencies(test_transfer_spline_guard trajectory_msgs)
  target_include_directories(test_ik_consistency PRIVATE include)
  ament_add_gtest(test_planned_open_approach test/test_planned_open_approach.cpp)
  target_include_directories(test_planned_open_approach PRIVATE include)
  ament_target_dependencies(test_planned_open_approach moveit_core moveit_msgs shape_msgs urdf srdfdom moveit_task_constructor_core)
  ament_add_gtest(test_payload_recovery_admission test/test_payload_recovery_admission.cpp)
  target_include_directories(test_payload_recovery_admission PRIVATE include)
  ament_target_dependencies(test_payload_recovery_admission moveit_core moveit_msgs geometry_msgs sensor_msgs shape_msgs tf2_eigen)
  ament_add_gtest(test_owned_controller_cancellation test/test_owned_controller_cancellation.cpp TIMEOUT 60)
  target_include_directories(test_owned_controller_cancellation PRIVATE include)
  ament_target_dependencies(test_owned_controller_cancellation action_msgs control_msgs rclcpp rclcpp_action sensor_msgs)
  ament_add_gtest(test_controller_readiness test/test_controller_readiness.cpp TIMEOUT 90)
  ament_add_gtest(test_scene_origin_count test/test_scene_origin_count.cpp TIMEOUT 20)
  target_include_directories(test_scene_origin_count PRIVATE include)
  ament_target_dependencies(test_scene_origin_count rclcpp std_srvs moveit_core moveit_msgs)
  target_include_directories(test_controller_readiness PRIVATE include)
  ament_target_dependencies(test_controller_readiness controller_manager_msgs rclcpp)
  ament_add_gtest(test_payload_calibration test/test_payload_calibration.cpp)
  target_include_directories(test_payload_calibration PRIVATE include)
  ament_target_dependencies(test_payload_calibration moveit_core moveit_msgs shape_msgs tf2_eigen)
  ament_add_gtest(test_node_owned_action_client test/test_node_owned_action_client.cpp TIMEOUT 30)
  ament_add_gtest(test_computation_budget test/test_computation_budget.cpp)
  ament_add_gtest(test_numeric_pipeline_planner test/test_numeric_pipeline_planner.cpp)
  target_include_directories(test_numeric_pipeline_planner PRIVATE include)
  ament_target_dependencies(test_numeric_pipeline_planner moveit_task_constructor_core moveit_ros_planning moveit_core moveit_msgs rclcpp)
  target_include_directories(test_computation_budget PRIVATE include)
  target_include_directories(test_node_owned_action_client PRIVATE include)
  ament_target_dependencies(test_node_owned_action_client rclcpp rclcpp_action moveit_msgs control_msgs)
endif()

foreach(source_identity_target mtc_manipulation_smoke native_source_fault_fixture)
  target_compile_definitions(${source_identity_target} PRIVATE
    PANDA_SOURCE_FAULT_FASTDDS_VERSION="${rmw_fastrtps_shared_cpp_VERSION}")
endforeach()
if(BUILD_TESTING)
  target_compile_definitions(test_payload_prediction_scene PRIVATE
    PANDA_SOURCE_FAULT_FASTDDS_VERSION="${rmw_fastrtps_shared_cpp_VERSION}")
endif()

ament_export_targets(export_trajectory_quality HAS_LIBRARY_TARGET)
ament_export_dependencies(trajectory_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
