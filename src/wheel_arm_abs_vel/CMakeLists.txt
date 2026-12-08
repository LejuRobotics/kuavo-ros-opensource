cmake_minimum_required(VERSION 3.16)
project(wheel_arm_abs_vel LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
find_package(catkin REQUIRED COMPONENTS message_generation roscpp rospy roslib std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs visualization_msgs nodelet pluginlib kuavo_msgs kuavo_assets kuavo_common leju_utils humanoid_controllers humanoid_interface humanoid_interface_drake humanoid_interface_ros humanoid_wheel_interface humanoid_wheel_interface_ros humanoid_wheel_wbc motion_capture_ik noitom_hi5_hand_udp_python leju_mobile_base_msgs ocs2_core ocs2_msgs)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(pybind11 CONFIG REQUIRED)
pybind11_add_module(_mapper_numeric_hands scripts/tools/native/mapper_numeric.cpp)
target_link_libraries(_mapper_numeric_hands PRIVATE Eigen3::Eigen)
target_compile_options(_mapper_numeric_hands PRIVATE -ffp-contract=off -fno-fast-math)
target_compile_definitions(_mapper_numeric_hands PRIVATE EIGEN_DONT_PARALLELIZE)
set_target_properties(_mapper_numeric_hands PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${CATKIN_DEVEL_PREFIX}/${CATKIN_GLOBAL_PYTHON_DESTINATION}")
install(TARGETS _mapper_numeric_hands LIBRARY DESTINATION ${CATKIN_GLOBAL_PYTHON_DESTINATION})

find_package(pinocchio REQUIRED)
find_package(drake REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)
add_message_files(FILES
  DualQuestSample.msg IncrementalTeleopTcpTarget.msg IncrementalVelocityIkMapperStatus.msg
  DirectControllerInput.msg AbsoluteIkCommitDebug.msg QuestTcpMappingDebug.msg TeleopTcpTarget.msg
  VelocityIkFeasibilityDebug.msg VelocityIkInputDebug.msg VelocityIkMapperStatus.msg
  VelocityIkShadow.msg WholeBodyIkReference.msg)
add_service_files(FILES ManualLowerBody.srv)
generate_messages(DEPENDENCIES geometry_msgs std_msgs noitom_hi5_hand_udp_python)
catkin_package(INCLUDE_DIRS include
  LIBRARIES wheel_absolute_controllers wheel_absolute_dynamics
  CATKIN_DEPENDS message_runtime roscpp rospy roslib std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs visualization_msgs nodelet pluginlib kuavo_msgs kuavo_assets kuavo_common leju_utils humanoid_controllers humanoid_interface humanoid_interface_drake humanoid_interface_ros humanoid_wheel_interface humanoid_wheel_interface_ros humanoid_wheel_wbc motion_capture_ik noitom_hi5_hand_udp_python leju_mobile_base_msgs ocs2_core ocs2_msgs)
include_directories(include "${CATKIN_DEVEL_PREFIX}/include" ../manipulation_nodes/motion_capture_ik/include ../kuavo_common/include ${catkin_INCLUDE_DIRS} ${JSONCPP_INCLUDE_DIRS})
# Pinocchio exports MPL arity 30; Boost's preprocessed headers assume 20.
# Set this before all ROS/OCS2 headers, independent of include order.
add_compile_definitions(KUAVO_HAS_DRAKE HUMANOID_CONTROLLERS_HAS_DRAKE
  BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS)
set(VELOCITY_IK_CATKIN_BUILD ON)
set(VELOCITY_IK_MESSAGE_INCLUDE "${CATKIN_DEVEL_PREFIX}/include")
set(VELOCITY_IK_MESSAGE_TARGETS ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
# 发布开源树时只要硬件插件。速度 IK 和仿真留给正常编译，避免发布脚本把整个包编一遍。
if(DEFINED ENV{KUAVO_STAGE_ABSOLUTE_HARDWARE})
  add_subdirectory(hardware)
  return()
endif()
add_subdirectory(velocity_ik)
add_subdirectory(incremental_velocity)
add_library(wheel_absolute_dynamics
  src/absolute/AbsoluteWbcBase.cpp src/absolute/AbsoluteWeightedWbc.cpp
  src/absolute/AbsoluteContactForceWbc.cpp src/RneaBackend.cpp)
target_link_libraries(wheel_absolute_dynamics ${catkin_LIBRARIES} pinocchio::pinocchio nlohmann_json::nlohmann_json)
add_dependencies(wheel_absolute_dynamics ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_library(wheel_absolute_controllers
  src/absolute/humanoidController_wheel_absolute.cpp
  src/absolute/ControlDataManager.cpp src/absolute/ArmTrajReceiver.cpp
  src/absolute/DesiredForceManager.cpp)
target_link_libraries(wheel_absolute_controllers wheel_absolute_dynamics
  ${catkin_LIBRARIES} pinocchio::pinocchio yaml-cpp drake::drake ${JSONCPP_LIBRARIES})
add_dependencies(wheel_absolute_controllers ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_library(nodelet_wheel_absolute_controller src/absolute/controllerNodelet.cpp)
target_link_libraries(nodelet_wheel_absolute_controller wheel_absolute_controllers ${catkin_LIBRARIES})
add_dependencies(nodelet_wheel_absolute_controller ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
# Fail at link time when a private controller callback has no implementation.
foreach(target wheel_absolute_dynamics wheel_absolute_controllers nodelet_wheel_absolute_controller)
  target_link_options(${target} PRIVATE "-Wl,--no-undefined")
endforeach()
add_executable(fixed_ik_reference_services_node src/FixedIkReferenceServicesNode.cpp)
target_link_libraries(fixed_ik_reference_services_node ${catkin_LIBRARIES} pinocchio::pinocchio)
add_dependencies(fixed_ik_reference_services_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_executable(humanoid_quest_absolute_control src/QuestAbsoluteControlFSMNode.cpp)
# Reuse the existing inline utility without copying or editing its implementation.
target_include_directories(humanoid_quest_absolute_control PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../humanoid-control/humanoid_interface_ros/src)
target_link_libraries(humanoid_quest_absolute_control ${catkin_LIBRARIES} drake::drake)
add_dependencies(humanoid_quest_absolute_control ${catkin_EXPORTED_TARGETS})
add_executable(sg100_mapper_bridge src/mapper_bridge.cpp)
target_link_libraries(sg100_mapper_bridge ${catkin_LIBRARIES})
add_dependencies(sg100_mapper_bridge ${catkin_EXPORTED_TARGETS})
install(TARGETS wheel_absolute_dynamics wheel_absolute_controllers nodelet_wheel_absolute_controller
  fixed_ik_reference_services_node humanoid_quest_absolute_control sg100_mapper_bridge
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
install(DIRECTORY config launch plugins docs scripts migration_rules DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  USE_SOURCE_PERMISSIONS PATTERN "__pycache__" EXCLUDE)
file(GLOB runtime_scripts scripts/*.py scripts/*.sh)
install(PROGRAMS ${runtime_scripts} DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  add_executable(end_effector_settings_test test/end_effector_settings_test.cpp)
  target_include_directories(end_effector_settings_test BEFORE PRIVATE test/stubs)
  target_link_libraries(end_effector_settings_test Eigen3::Eigen)
  target_compile_options(end_effector_settings_test PRIVATE -UNDEBUG)
  add_test(NAME end_effector_settings_test COMMAND end_effector_settings_test)
  add_executable(s6_motion_profile_test test/s6_motion_profile_test.cpp)
  target_include_directories(s6_motion_profile_test PRIVATE include)
  target_compile_options(s6_motion_profile_test PRIVATE -UNDEBUG)
  add_test(NAME s6_motion_profile_test COMMAND s6_motion_profile_test)
  add_executable(wheel_arm_gains_test test/wheel_arm_gains_test.cpp)
  target_include_directories(wheel_arm_gains_test PRIVATE include)
  target_compile_options(wheel_arm_gains_test PRIVATE -UNDEBUG)
  add_test(NAME wheel_arm_gains_test COMMAND wheel_arm_gains_test)
  add_executable(whole_body_arm_record_test test/whole_body_arm_record_test.cpp)
  target_include_directories(whole_body_arm_record_test PRIVATE include ${CATKIN_DEVEL_PREFIX}/include)
  target_link_libraries(whole_body_arm_record_test ${catkin_LIBRARIES} gtest_main gtest)
  add_dependencies(whole_body_arm_record_test ${${PROJECT_NAME}_EXPORTED_TARGETS})
  target_compile_options(whole_body_arm_record_test PRIVATE -UNDEBUG)
  add_test(NAME whole_body_arm_record_test COMMAND whole_body_arm_record_test)
  add_test(NAME head_activity_slim_test COMMAND ${PYTHON_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/head_activity_slim_test.py)
  add_test(NAME mapper_scheduling_test COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/mapper_scheduling_test.py)
  add_test(NAME mapper_math_optimization_test COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/mapper_math_optimization_test.py)
  add_test(NAME optical_follow_entry_test COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/optical_follow_entry_test.py)
  add_test(NAME tail_filter_frequency_test COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/tail_filter_frequency_test.py)
  enable_testing()
  find_package(PythonInterp 3 REQUIRED)
  foreach(name runtime_library_path control_clock_step model_forearm_mapping skeleton_filter_alignment startup_gesture_order torso_stick_controls pose_velocity_kalman trunk_rate_sync shared_model_resolution arm_hold_base pico_receive_isolation fixed_pipeline_hold startup_arm_action pico_head_follow arm_torso_hold torso_controls absolute_control_mechanism fixed_follow_operation absolute_sim_source pico_discovery pico_input_parity terminal_initial_start runtime_partition runtime_topology x86_topology model_platform_matrix absolute_robot_version absolute_end_effector wheel_base_command velocity_ik_base_command)
    add_test(NAME ${name}_test COMMAND ${PYTHON_EXECUTABLE}
      -B ${CMAKE_CURRENT_SOURCE_DIR}/test/${name}_test.py)
  endforeach()
  foreach(name clocked_reference_freshness mobile_base_lock execution_handshake_timing)
    add_executable(${name}_test test/${name}_test.cpp)
    target_compile_options(${name}_test PRIVATE -UNDEBUG)
    add_test(NAME ${name}_test COMMAND ${name}_test)
  endforeach()
  add_executable(execution_reference_regression test/execution_reference_regression.cpp)
  target_compile_options(execution_reference_regression PRIVATE -UNDEBUG)
  add_test(NAME execution_reference_regression COMMAND execution_reference_regression)
  add_executable(rnea_backend_test test/rnea_backend_test.cpp)
  target_link_libraries(rnea_backend_test wheel_absolute_dynamics velocity_ik_model)
  target_compile_options(rnea_backend_test PRIVATE -UNDEBUG)
  add_test(NAME rnea_backend_test COMMAND rnea_backend_test ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  foreach(model 63 210062 310062 400062)
    add_test(NAME rnea_backend_s${model}_test COMMAND rnea_backend_test ${CMAKE_CURRENT_SOURCE_DIR}/../.. ${model})
  endforeach()
  add_executable(full_model_contract_test test/full_model_contract_test.cpp)
  add_test(NAME full_model_contract_test COMMAND full_model_contract_test
    ${CMAKE_CURRENT_SOURCE_DIR}/../kuavo_assets)
  add_test(NAME quest_startup_config_test COMMAND ${PYTHON_EXECUTABLE}
    -B ${CMAKE_CURRENT_SOURCE_DIR}/test/quest_startup_config_test.py
    $<TARGET_FILE:humanoid_quest_absolute_control>)
  set_tests_properties(quest_startup_config_test PROPERTIES TIMEOUT 240)
  add_test(NAME launch_model_contract_test COMMAND ${PYTHON_EXECUTABLE}
    -B ${CMAKE_CURRENT_SOURCE_DIR}/test/launch_model_contract_test.py)
  add_test(NAME s63_model_contract_test COMMAND ${PYTHON_EXECUTABLE}
    -B ${CMAKE_CURRENT_SOURCE_DIR}/test/s63_model_contract_test.py)
  foreach(name whole_body_motion_policy whole_body_dof_layout whole_body_recruitment)
    catkin_add_gtest(${name}_test test/${name}_test.cpp)
    if(TARGET ${name}_test)
      target_link_libraries(${name}_test gtest_main)
    endif()
  endforeach()
endif()

include(cmake/absolute_simulation.cmake)

add_subdirectory(hardware)

add_subdirectory(direct_tcp)

if(CATKIN_ENABLE_TESTING)
  foreach(name leg_joint_tui leg_joint_tui_terminal end_effector_machine power_board_diagnostics)
    add_test(NAME ${name}_test COMMAND ${PYTHON_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/test/${name}_test.py)
  endforeach()
endif()
