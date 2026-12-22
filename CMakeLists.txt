cmake_minimum_required(VERSION 3.16)
project(demo_1f LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_module(scripts/pour_mcap.py)
find_package(ament_index_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(ffw_vision_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(ruckig REQUIRED)
find_package(rcutils REQUIRED)
find_package(ffw_description REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(sg2_base_model "${ffw_description_DIR}/../urdf/ffw_sg2_rev1_follower/ffw_sg2_follower.urdf")
set(sg2_demo_model "${CMAKE_CURRENT_BINARY_DIR}/sg2_extended_grippers.urdf")
add_custom_command(
  OUTPUT "${sg2_demo_model}"
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_sg2_gripper_model.py"
          --input "${sg2_base_model}" --output "${sg2_demo_model}"
  DEPENDS "${sg2_base_model}" scripts/generate_sg2_gripper_model.py config/sg2_finger.json
  VERBATIM
)
add_custom_target(demo_gripper_model ALL DEPENDS "${sg2_demo_model}")
install(FILES "${sg2_demo_model}" DESTINATION share/${PROJECT_NAME}/urdf)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "action/Handover.action"
  "action/RunDemo.action"
  "action/ApproachCup.action"
  "msg/DemoStatus.msg"
  "msg/CupObservation.msg"
  DEPENDENCIES
  std_msgs
  geometry_msgs
)
rosidl_get_typesupport_target(typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

# Runtime owns ROS feedback, planning and controller execution.
add_library(
  demo_runtime SHARED
  src/runtime/config.cpp
  src/runtime/speeds.cpp
  src/runtime/state/robot_context.cpp
  src/runtime/state/cup_observations.cpp
  src/runtime/state/head_cup_tracker.cpp
  src/runtime/state/joint_feedback.cpp
  src/runtime/state/transforms.cpp
  src/runtime/execution/trajectory_executor.cpp
  src/runtime/execution/path_preparation.cpp
  src/runtime/execution/prepared_sequence.cpp
  src/runtime/execution/moveit_goal.cpp
  src/runtime/execution/gripper.cpp
  src/runtime/execution/completion.cpp
  src/runtime/execution/trajectory_smoother.cpp
  src/runtime/execution/head_commander.cpp
  src/runtime/execution/side_execution.cpp
  src/runtime/geometry/tcp_roll.cpp
)
# Reusable motion modules have no action servers.
add_library(
  demo_motions SHARED
  src/motions/handover/handover_motion.cpp
  src/motions/handover/cup_handover_motion.cpp
  src/motions/pour/cup_pour_motion.cpp
  src/motions/pour/pour_fixed_trajectory.cpp
  src/motions/pour/pour_geometry.cpp
  src/motions/initial/initial_pose_motion.cpp
  src/motions/common/sequence_motion.cpp
  src/motions/common/side_return.cpp
  src/motions/common/cup_motion.cpp
  src/motions/common/head_cup_observer.cpp
  src/motions/pick/pick_geometry.cpp
  src/motions/common/approach_config.cpp
  src/motions/common/approach_scene.cpp
  src/motions/place/approach_cup_motion.cpp
  src/motions/place/refine_cup_motion.cpp
  src/motions/place/place_cup_motion.cpp
  src/motions/pick/pick_cup_motion.cpp
)
# TaskManager owns action routing, arbitration and status reporting.
add_library(demo_tasks SHARED src/tasks/task_manager.cpp src/tasks/cup_actions.cpp src/tasks/demo_runner.cpp src/tasks/demo_server.cpp
  src/tasks/cup_recovery.cpp src/tasks/grasp_check.cpp src/tasks/pick_client.cpp src/tasks/demo_flow.cpp src/tasks/demo_run.cpp
  src/tasks/head_director.cpp src/tasks/grasp_checker.cpp
  src/tasks/side_slot.cpp src/tasks/fault_latch.cpp)
foreach(target demo_runtime demo_motions demo_tasks)
  target_include_directories(
    ${target} PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                     $<INSTALL_INTERFACE:include>
  )
endforeach()
ament_target_dependencies(
  demo_runtime
  rclcpp
  rcutils
  rclcpp_action
  control_msgs
  geometry_msgs
  moveit_msgs
  moveit_core
  sensor_msgs
  shape_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  trajectory_msgs
)
target_link_libraries(demo_runtime "${typesupport_target}" ruckig::ruckig)
target_link_libraries(demo_motions PUBLIC demo_runtime)
target_link_libraries(demo_tasks PUBLIC demo_motions)
ament_target_dependencies(demo_tasks PUBLIC ffw_vision_msgs)
add_library(demo_start_state_adapter SHARED src/moveit_plugins/snap_start_state_bounds.cpp)
target_include_directories(
  demo_start_state_adapter PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                                  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(demo_start_state_adapter moveit_core pluginlib rclcpp)
pluginlib_export_plugin_description_file(moveit_core planning_request_adapters.xml)
add_library(demo_roll_sampler SHARED src/moveit_plugins/roll_constraint_sampler.cpp)
ament_target_dependencies(demo_roll_sampler moveit_core pluginlib rclcpp)
pluginlib_export_plugin_description_file(moveit_core constraint_samplers.xml)

add_executable(demo_manager_node src/nodes/main.cpp)
target_link_libraries(demo_manager_node demo_tasks)
add_executable(check_feedback src/nodes/check_feedback.cpp)
target_link_libraries(check_feedback demo_runtime)
ament_target_dependencies(check_feedback ament_index_cpp)
add_library(pour_mcap_writer STATIC tools/pour_mcap_writer.cpp)
ament_target_dependencies(pour_mcap_writer rosbag2_cpp)
target_link_libraries(pour_mcap_writer demo_motions nlohmann_json::nlohmann_json OpenSSL::Crypto)
add_executable(check_pour_plans tools/check_pour_plans.cpp)
target_link_libraries(check_pour_plans pour_mcap_writer)
install(TARGETS check_pour_plans RUNTIME DESTINATION lib/${PROJECT_NAME})
add_executable(compare_return_paths tools/compare_return_paths.cpp)
target_link_libraries(compare_return_paths demo_motions)
install(TARGETS compare_return_paths RUNTIME DESTINATION lib/${PROJECT_NAME})
add_executable(check_handover_return tools/check_handover_return.cpp)
target_link_libraries(check_handover_return demo_motions)
install(TARGETS check_handover_return RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tools/plot_return_compare.py tools/trajectory_limits.py tools/demo_run_logger.py
                 tools/summarize_runs.py tools/plot_runs.py DESTINATION lib/${PROJECT_NAME})
install(
  TARGETS demo_runtime demo_motions demo_tasks
  EXPORT export_demo_modules
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(
  TARGETS demo_manager_node check_feedback demo_start_state_adapter
          demo_roll_sampler
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/perception_viewer.py scripts/action_runner.py scripts/wrist_perception.py
                 scripts/wrist_cup_init.py scripts/wrist_cup_check.py scripts/wrist_table_init.py
                 scripts/wrist_basket_init.py
        DESTINATION lib/${PROJECT_NAME}
)

install(FILES scripts/wrist_cup_geometry.py scripts/table_geometry.py scripts/initial_pose_check.py
              scripts/basket_observer_state.py
        DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY scripts/demo_perception
  DESTINATION lib/${PROJECT_NAME}
  FILES_MATCHING
  PATTERN "*.py"
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_coordination test/test_arm_coordination.cpp TIMEOUT 30)
  target_include_directories(test_arm_coordination PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  # DemoFlow, Stage, DemoRun and the recovery decisions alone: no ROS node, no library.
  ament_add_gtest(test_demo_flow test/test_demo_flow.cpp test/test_demo_run.cpp test/test_demo_recovery.cpp
    src/tasks/demo_flow.cpp src/tasks/demo_run.cpp TIMEOUT 30)
  target_include_directories(test_demo_flow PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  add_test(NAME test_cup_handover_targets
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_cup_handover_targets.py")
  add_test(NAME test_pour_shake COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_pour_shake.py")
  set_tests_properties(test_pour_shake PROPERTIES ENVIRONMENT "SG2_TEST_URDF=${sg2_demo_model}")
  add_test(NAME test_gripper_model COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_gripper_model.py")
  add_test(NAME test_initial_pose_check
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_initial_pose_check.py")
  add_test(NAME test_basket_observer_state
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_basket_observer_state.py")
  ament_add_gtest(test_demo_task test/test_demo_task.cpp TIMEOUT 120)
  target_link_libraries(test_demo_task demo_tasks)
  # Cases that wait out the real 5 s release or 10 s stop timeouts run as their own ctest.
  set(demo_task_long_tests "DemoLong*:DemoPrepareTest.LateStopAfterPreparedCancelTimeoutCleansOnlyItsRetainedRequest:DemoDeferredReleaseTest.ResultBeforeReleaseTimeoutStillLatchesFaultAndRetainsLateResponse:DemoDeferredProcessingTest.TimeoutCancelsPickButDoesNotCancelRemoteReleaseProcessing")
  # PickClient callback cases (refactoring Phase 2), the demo progress cases (Phase 4c) and
  # the side slot cases (Phase 5c and its follow-up) and the checkpoint and boundary cases (Phase 4d)
  # keep the default target's time as it was.
  set(demo_task_pick_tests "DemoPickClient*:DemoProgress*:DemoOneCell*:DemoCheckpoint*:DemoCupBoundary*:DemoBoundary*:DemoTest.StandaloneRefineDefers*")
  set_tests_properties(test_demo_task PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=151;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;GTEST_FILTER=-${demo_task_long_tests}:${demo_task_pick_tests}")
  ament_add_gtest_test(test_demo_task TEST_NAME test_demo_task_long TIMEOUT 120)
  set_tests_properties(test_demo_task_long PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=153;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;GTEST_FILTER=${demo_task_long_tests}")
  ament_add_gtest_test(test_demo_task TEST_NAME test_demo_task_pick TIMEOUT 60)
  set_tests_properties(test_demo_task_pick PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=154;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;GTEST_FILTER=${demo_task_pick_tests}")
  # PickClient alone against a fake backend; the release timeout waits its real 5 s.
  ament_add_gtest(test_pick_client test/test_pick_client.cpp TIMEOUT 60)
  target_link_libraries(test_pick_client demo_tasks)
  set_tests_properties(test_pick_client PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=155;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  # HeadDirector alone (refactoring Phase 5a).
  ament_add_gtest(test_head_director test/test_head_director.cpp TIMEOUT 60)
  target_link_libraries(test_head_director demo_tasks)
  set_tests_properties(test_head_director PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=156;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  # GraspChecker alone against a fake check_grasp service (refactoring Phase 5b).
  ament_add_gtest(test_grasp_checker test/test_grasp_checker.cpp TIMEOUT 60)
  target_link_libraries(test_grasp_checker demo_tasks)
  set_tests_properties(test_grasp_checker PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=157;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  # The fault latch alone (refactoring Phase 4d-1): no node, no ROS traffic.
  ament_add_gtest(test_fault_latch test/test_fault_latch.cpp TIMEOUT 30)
  target_link_libraries(test_fault_latch demo_tasks)
  # The side slot alone against a scripted port (refactoring Phase 5c).
  ament_add_gtest(test_side_slot test/test_side_slot.cpp TIMEOUT 60)
  target_link_libraries(test_side_slot demo_tasks)
  set_tests_properties(test_side_slot PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=158;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  ament_add_gtest(test_cup test/test_cup.cpp test/test_cup_tf.cpp test/test_tcp_roll.cpp TIMEOUT 60)
  target_link_libraries(test_cup demo_tasks)
  ament_target_dependencies(test_cup pluginlib)
  set_tests_properties(test_cup PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
  ament_add_gtest(test_pour_fixed test/test_pour_fixed.cpp TIMEOUT 30)
  target_include_directories(test_pour_fixed PRIVATE tools)
  target_link_libraries(test_pour_fixed pour_mcap_writer)
  ament_add_gtest(test_handover test/test_handover.cpp test/test_speeds.cpp TIMEOUT 90)
  target_compile_definitions(test_handover PRIVATE DEMO_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  target_link_libraries(test_handover demo_tasks)
  set_tests_properties(test_handover PROPERTIES ENVIRONMENT
    "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=152;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  ament_add_gtest(test_start_state_bounds test/test_start_state_bounds.cpp TIMEOUT 30)
  target_link_libraries(test_start_state_bounds demo_start_state_adapter)
  ament_add_gtest(test_trajectory_smoother test/test_trajectory_smoother.cpp TIMEOUT 90)
  target_link_libraries(test_trajectory_smoother demo_runtime)
  ament_target_dependencies(test_start_state_bounds moveit_core rclcpp)
  # This is an offline RobotModel test. Avoid the base image's Zenoh logger
  # teardown bug; the ROS controller integration test still uses Zenoh.
  set_tests_properties(
    test_start_state_bounds PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
  )
  set_tests_properties(
    test_trajectory_smoother PROPERTIES ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
  )
  add_executable(validate_sg2_targets test/validate_sg2_targets.cpp)
  target_link_libraries(validate_sg2_targets demo_runtime)
  ament_target_dependencies(validate_sg2_targets moveit_core)
endif()
ament_export_include_directories(include)
ament_export_targets(export_demo_modules HAS_LIBRARY_TARGET)
ament_export_dependencies(
  ffw_vision_msgs
  rosidl_default_runtime
  rclcpp
  rcutils
  rclcpp_action
  control_msgs
  geometry_msgs
  moveit_msgs
  moveit_core
  sensor_msgs
  shape_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  trajectory_msgs
  ruckig
)
ament_package()
