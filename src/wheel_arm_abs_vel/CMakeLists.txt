cmake_minimum_required(VERSION 3.16)
project(wheel_arm_abs_vel LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
find_package(catkin REQUIRED COMPONENTS message_generation roscpp rospy roslib rosbag std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs visualization_msgs nodelet pluginlib kuavo_msgs kuavo_assets kuavo_common leju_utils humanoid_controllers humanoid_interface humanoid_interface_drake humanoid_interface_ros humanoid_wheel_interface humanoid_wheel_interface_ros humanoid_wheel_wbc motion_capture_ik noitom_hi5_hand_udp_python leju_mobile_base_msgs ocs2_core ocs2_msgs)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(drake REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)
add_message_files(FILES
  VrRigidTeleopFrame.msg RigidTeleopTarget.msg RigidTeleopAnchor.msg RigidDynamicsSample.msg
  VrHapticEvent.msg
  VelocityIkFeasibilityDebug.msg VelocityIkShadow.msg WholeBodyIkReference.msg)
add_service_files(FILES CalibrateRigidArmScale.srv)
generate_messages(DEPENDENCIES geometry_msgs std_msgs kuavo_msgs)
catkin_package(INCLUDE_DIRS include
  LIBRARIES wheel_absolute_controllers wheel_absolute_dynamics
  CATKIN_DEPENDS message_runtime roscpp rospy roslib std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs visualization_msgs nodelet pluginlib kuavo_msgs kuavo_assets kuavo_common leju_utils humanoid_controllers humanoid_interface humanoid_interface_drake humanoid_interface_ros humanoid_wheel_interface humanoid_wheel_interface_ros humanoid_wheel_wbc motion_capture_ik noitom_hi5_hand_udp_python leju_mobile_base_msgs ocs2_core ocs2_msgs)
include_directories(include "\${CATKIN_DEVEL_PREFIX}/include" ../manipulation_nodes/motion_capture_ik/include ../kuavo_common/include ${catkin_INCLUDE_DIRS} ${JSONCPP_INCLUDE_DIRS})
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
find_package(Protobuf REQUIRED)
set(quest_package "${CMAKE_CURRENT_SOURCE_DIR}/../manipulation_nodes/noitom_hi5_hand_udp_python")
set(rigid_proto_dir "${CMAKE_CURRENT_BINARY_DIR}/rigid_proto")
foreach(name hand_pose hand_wrench_srv robot_info robot_state)
  list(APPEND rigid_proto_sources "${rigid_proto_dir}/${name}.pb.cc")
  list(APPEND rigid_proto_inputs "${quest_package}/protos/${name}.proto")
endforeach()
set(qrt1_proto_input "${CMAKE_CURRENT_SOURCE_DIR}/protos/quest_teleop.proto")
set(qrt1_proto_cc "${rigid_proto_dir}/quest_teleop.pb.cc")
set(qrt1_proto_h "${rigid_proto_dir}/quest_teleop.pb.h")
add_custom_command(OUTPUT ${rigid_proto_sources}
  COMMAND ${CMAKE_COMMAND} -E env PROTOC=${Protobuf_PROTOC_EXECUTABLE}
    bash ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_rigid_protos.sh ${quest_package}/protos ${rigid_proto_dir}
  DEPENDS ${rigid_proto_inputs} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_rigid_protos.sh VERBATIM)
add_custom_command(OUTPUT ${qrt1_proto_cc} ${qrt1_proto_h}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${rigid_proto_dir}
  COMMAND ${Protobuf_PROTOC_EXECUTABLE}
    -I ${CMAKE_CURRENT_SOURCE_DIR}/protos --cpp_out=${rigid_proto_dir} ${qrt1_proto_input}
  DEPENDS ${qrt1_proto_input} VERBATIM)
add_library(rigid_quest_proto STATIC ${rigid_proto_sources} ${qrt1_proto_cc})
target_include_directories(rigid_quest_proto PUBLIC ${rigid_proto_dir})
target_link_libraries(rigid_quest_proto PUBLIC protobuf::libprotobuf)
add_executable(wheel_arm_s62_family src/wheel_arm_s62_family.cpp)
add_executable(quest_rigid_monitor_node src/quest_rigid_monitor_node.cpp)
target_link_libraries(quest_rigid_monitor_node rigid_quest_proto Eigen3::Eigen ${catkin_LIBRARIES})
add_executable(rigid_controller_mapper_node src/rigid_controller_mapper_node.cpp)
target_link_libraries(rigid_controller_mapper_node Eigen3::Eigen ${catkin_LIBRARIES})
foreach(node quest_rigid_monitor_node rigid_controller_mapper_node)
  add_dependencies(${node} ${VELOCITY_IK_MESSAGE_TARGETS})
endforeach()
install(TARGETS wheel_arm_s62_family quest_rigid_monitor_node rigid_controller_mapper_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# Optional CycloneDDS bridge for leju-robot-core QRT1 QuestMotionFrame_
# (topic: rt/teleoperation/quest/motion_frame, branch zhongxu/feat/quest-qrt1-protocol).
find_package(CycloneDDS-CXX QUIET)
find_program(CYCLONEDDS_IDLC idlc)
set(_qrt1_ddscxx_target "")
set(_qrt1_ddscxx_extra_inc "")
set(_qrt1_idlc_env "")
if(CycloneDDS-CXX_FOUND AND CYCLONEDDS_IDLC)
  set(_qrt1_ddscxx_target CycloneDDS-CXX::ddscxx)
  set(_qrt1_ddscxx_extra_inc /usr/local/include/ddscxx)
else()
  find_package(leju_dds_mw_3rd_party QUIET)
  if(leju_dds_mw_3rd_party_FOUND AND LEJU_DDS_MW_3RD_PARTY_IDLC)
    set(CYCLONEDDS_IDLC "${LEJU_DDS_MW_3RD_PARTY_IDLC}")
    set(_qrt1_ddscxx_target CycloneDDS::ddscxx)
    get_target_property(_qrt1_ddsc_loc CycloneDDS::ddsc IMPORTED_LOCATION)
    if(_qrt1_ddsc_loc)
      get_filename_component(_qrt1_dds_lib_dir "${_qrt1_ddsc_loc}" DIRECTORY)
      set(_qrt1_idlc_env ${CMAKE_COMMAND} -E env "LD_LIBRARY_PATH=${_qrt1_dds_lib_dir}:$ENV{LD_LIBRARY_PATH}")
    endif()
  endif()
endif()
if(_qrt1_ddscxx_target AND CYCLONEDDS_IDLC)
  set(qrt1_idl_root "${CMAKE_CURRENT_SOURCE_DIR}/idl/leju_qrt1")
  set(qrt1_idl_gen "${CMAKE_CURRENT_BINARY_DIR}/qrt1_idl_gen")
  set(qrt1_idl_rel_files
    builtin_interfaces/msgs/Time.idl
    std_msgs/msgs/Header.idl
    geometry_msgs/msgs/Point.idl
    geometry_msgs/msgs/Quaternion.idl
    geometry_msgs/msgs/Vector3.idl
    low_level/msgs/QuestMotionFrame.idl
    low_level/msgs/QuestHapticCommand.idl)
  set(qrt1_idl_sources "")
  set(qrt1_idl_headers "")
  foreach(rel_idl ${qrt1_idl_rel_files})
    get_filename_component(idl_dir "${rel_idl}" DIRECTORY)
    get_filename_component(idl_stem "${rel_idl}" NAME_WE)
    set(out_dir "${qrt1_idl_gen}/${idl_dir}")
    file(MAKE_DIRECTORY "${out_dir}")
    set(out_hpp "${out_dir}/${idl_stem}.hpp")
    set(out_cpp "${out_dir}/${idl_stem}.cpp")
    add_custom_command(
      OUTPUT "${out_hpp}" "${out_cpp}"
      COMMAND ${_qrt1_idlc_env} "${CYCLONEDDS_IDLC}" -l cxx -I "${qrt1_idl_root}" "${qrt1_idl_root}/${rel_idl}"
      WORKING_DIRECTORY "${out_dir}"
      DEPENDS "${qrt1_idl_root}/${rel_idl}"
      COMMENT "idlc [leju_qrt1] ${rel_idl}")
    list(APPEND qrt1_idl_headers "${out_hpp}")
    list(APPEND qrt1_idl_sources "${out_cpp}")
  endforeach()
  add_custom_target(rigid_quest_dds_idl_gen DEPENDS ${qrt1_idl_headers})
  add_library(rigid_quest_dds_idl STATIC ${qrt1_idl_sources})
  add_dependencies(rigid_quest_dds_idl rigid_quest_dds_idl_gen)
  target_include_directories(rigid_quest_dds_idl PUBLIC
    "${qrt1_idl_gen}"
    ${_qrt1_ddscxx_extra_inc})
  target_link_libraries(rigid_quest_dds_idl PUBLIC ${_qrt1_ddscxx_target})

  add_executable(quest_dds_rigid_bridge_node src/quest_dds_rigid_bridge_node.cpp)
  target_link_libraries(quest_dds_rigid_bridge_node rigid_quest_dds_idl Eigen3::Eigen ${catkin_LIBRARIES})
  add_dependencies(quest_dds_rigid_bridge_node ${VELOCITY_IK_MESSAGE_TARGETS})
  install(TARGETS quest_dds_rigid_bridge_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
else()
  message(STATUS "CycloneDDS-CXX or idlc not found; skipping quest_dds_rigid_bridge_node")
endif()
add_subdirectory(velocity_ik)
add_library(wheel_absolute_dynamics
  src/absolute/AbsoluteWbcBase.cpp src/absolute/AbsoluteWeightedWbc.cpp
  src/absolute/AbsoluteContactForceWbc.cpp src/RneaBackend.cpp)
target_link_libraries(wheel_absolute_dynamics ${catkin_LIBRARIES} pinocchio::pinocchio)
add_dependencies(wheel_absolute_dynamics ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_executable(replay_rigid_rnea src/replay_rigid_rnea.cpp)
target_link_libraries(replay_rigid_rnea wheel_absolute_dynamics yaml-cpp)
add_dependencies(replay_rigid_rnea ${${PROJECT_NAME}_EXPORTED_TARGETS})
install(TARGETS replay_rigid_rnea RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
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
add_executable(sg100_mapper_bridge src/mapper_bridge.cpp)
target_link_libraries(sg100_mapper_bridge ${catkin_LIBRARIES})
add_dependencies(sg100_mapper_bridge ${catkin_EXPORTED_TARGETS})
install(TARGETS wheel_absolute_dynamics wheel_absolute_controllers nodelet_wheel_absolute_controller
  fixed_ik_reference_services_node sg100_mapper_bridge
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
install(DIRECTORY config launch plugins docs scripts DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  USE_SOURCE_PERMISSIONS PATTERN "__pycache__" EXCLUDE)
file(GLOB runtime_scripts scripts/*.py scripts/*.sh)
install(PROGRAMS ${runtime_scripts} DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES scripts/tools/__init__.py scripts/tools/full_model_contract.py scripts/tools/background_fence.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}/tools)
install(DIRECTORY scripts/pico_input DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  PATTERN "__pycache__" EXCLUDE)
if(CATKIN_ENABLE_TESTING)
  enable_testing()
  find_package(PythonInterp 3 REQUIRED)
  # Focal protoc 3.6 does not support proto3 `optional`. Strip leading `optional`
  # keywords in the C++ test build copy only (Python runtime pb2 is generated with
  # full proto3_optional presence via pico-body-tracking-server/gen_proto.sh).
  # rigid_pico_proto uses ::pico_protos::VoicePromptCommand (wire-identical to
  # PICO v248 APK) so it never collides with rigid_quest_proto's ::protos::VoicePromptCommand.
  set(pico_source "${CMAKE_CURRENT_SOURCE_DIR}/../manipulation_nodes/pico-body-tracking-server/protos")
  set(pico_stage "${CMAKE_CURRENT_BINARY_DIR}/pico_proto")
  file(MAKE_DIRECTORY "${pico_stage}")
  foreach(name body_tracking_extended hand_wrench_srv delayed_diagnosis voice_prompt_command)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${pico_source}/${name}.proto")
    file(READ "${pico_source}/${name}.proto" schema)
    string(REGEX REPLACE "(^|\n)([ \t]+)optional[ \t]+([A-Za-z0-9_.]+[ \t]+)" "\\1\\2\\3" schema "${schema}")
    file(GENERATE OUTPUT "${pico_stage}/${name}.proto" CONTENT "${schema}")
    list(APPEND pico_schemas "${pico_stage}/${name}.proto")
    list(APPEND pico_cpp "${pico_stage}/${name}.pb.cc")
    list(APPEND pico_hdr "${pico_stage}/${name}.pb.h")
  endforeach()
  set(_pico_protoc_inc_args -I "${pico_stage}")
  if(Protobuf_INCLUDE_DIRS)
    foreach(_inc ${Protobuf_INCLUDE_DIRS})
      list(APPEND _pico_protoc_inc_args -I "${_inc}")
    endforeach()
  endif()
  add_custom_command(OUTPUT ${pico_cpp} ${pico_hdr} COMMAND ${Protobuf_PROTOC_EXECUTABLE}
    ${_pico_protoc_inc_args} --cpp_out=${pico_stage} ${pico_schemas} DEPENDS ${pico_schemas} VERBATIM)
  add_library(rigid_pico_proto STATIC ${pico_cpp})
  target_include_directories(rigid_pico_proto PUBLIC ${pico_stage})
  target_link_libraries(rigid_pico_proto PUBLIC protobuf::libprotobuf)

  add_executable(rigid_pico_wire test/rigid_pico_wire.cpp)
  target_link_libraries(rigid_pico_wire rigid_pico_proto)
  add_test(NAME rigid_protocol_test COMMAND /usr/bin/python3 -B
    ${CMAKE_CURRENT_SOURCE_DIR}/test/rigid_protocol_test.py $<TARGET_FILE:rigid_pico_wire>)
  set_tests_properties(rigid_protocol_test PROPERTIES ENVIRONMENT "PYTHONNOUSERSITE=1")
  add_test(NAME pico_v248_protocol_test COMMAND /usr/bin/python3 -B
    ${CMAKE_CURRENT_SOURCE_DIR}/test/pico_v248_protocol_test.py)
  set_tests_properties(pico_v248_protocol_test PROPERTIES ENVIRONMENT "PYTHONNOUSERSITE=1")
  add_test(NAME pico_v248_session_end_e2e COMMAND /usr/bin/python3 -B
    ${CMAKE_CURRENT_SOURCE_DIR}/test/pico_v248_session_end_e2e_test.py)
  set_tests_properties(pico_v248_session_end_e2e PROPERTIES TIMEOUT 60 ENVIRONMENT "PYTHONNOUSERSITE=1")
  foreach(input quest pico)
    add_test(NAME rigid_udp_mapper_${input} COMMAND /usr/bin/python3 -B
      ${CMAKE_CURRENT_SOURCE_DIR}/test/run_torso_permission_regression.py
      ${CMAKE_CURRENT_SOURCE_DIR}/test/rigid_udp_mapper_test.py 62 rigid_udp ${input})
    set_tests_properties(rigid_udp_mapper_${input} PROPERTIES TIMEOUT 120 ENVIRONMENT "PYTHONNOUSERSITE=1")
  endforeach()
  foreach(test rigid_calibration_tools rigid_bag_acceptance)
    add_test(NAME ${test} COMMAND /usr/bin/python3 -B ${CMAKE_CURRENT_SOURCE_DIR}/test/${test}_test.py)
  endforeach()
  add_test(NAME rigid_csv_udp_ik COMMAND /usr/bin/python3
    ${CMAKE_CURRENT_SOURCE_DIR}/test/run_torso_permission_regression.py
    ${CMAKE_CURRENT_SOURCE_DIR}/test/rigid_csv_udp_ik_test.py 62 rigid_csv)
  add_test(NAME rigid_peripherals COMMAND /usr/bin/python3 -B ${CMAKE_CURRENT_SOURCE_DIR}/test/rigid_peripherals_test.py)
  add_test(NAME quest_webxr_bridge COMMAND /usr/bin/python3 -B ${CMAKE_CURRENT_SOURCE_DIR}/test/quest_webxr_bridge_test.py)
  add_test(NAME rigid_launch_profiles COMMAND /usr/bin/python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/rigid_launch_test.py)
  add_executable(rigid_bandwidth_test test/rigid_bandwidth_test.cpp)
  target_compile_options(rigid_bandwidth_test PRIVATE -UNDEBUG)
  target_link_libraries(rigid_bandwidth_test Eigen3::Eigen)
  add_test(NAME rigid_bandwidth_test COMMAND rigid_bandwidth_test)
  add_executable(rigid_forearm_roll_test test/rigid_forearm_roll_test.cpp)
  target_compile_options(rigid_forearm_roll_test PRIVATE -UNDEBUG)
  target_link_libraries(rigid_forearm_roll_test Eigen3::Eigen)
  add_test(NAME rigid_forearm_roll_test COMMAND rigid_forearm_roll_test)
  add_executable(rigid_natural_elbow_swivel_test test/rigid_natural_elbow_swivel_test.cpp)
  target_compile_options(rigid_natural_elbow_swivel_test PRIVATE -UNDEBUG)
  target_link_libraries(rigid_natural_elbow_swivel_test Eigen3::Eigen)
  add_test(NAME rigid_natural_elbow_swivel_test COMMAND rigid_natural_elbow_swivel_test)
  add_executable(rigid_dual_mode_keymap_test test/rigid_dual_mode_keymap_test.cpp)
  target_compile_options(rigid_dual_mode_keymap_test PRIVATE -UNDEBUG)
  target_link_libraries(rigid_dual_mode_keymap_test Eigen3::Eigen)
  add_test(NAME rigid_dual_mode_keymap_test COMMAND rigid_dual_mode_keymap_test)
  add_test(NAME rigid_dual_mode_e2e COMMAND /usr/bin/python3 -B ${CMAKE_CURRENT_SOURCE_DIR}/test/rigid_dual_mode_e2e_test.py)
  add_test(NAME rigid_s63_odom_fallback_e2e COMMAND /usr/bin/python3 -B ${CMAKE_CURRENT_SOURCE_DIR}/test/rigid_s63_odom_fallback_e2e_test.py)
  set_tests_properties(rigid_s63_odom_fallback_e2e PROPERTIES TIMEOUT 120)
  add_test(NAME robot_state_server_15170_test COMMAND /usr/bin/python3 -B ${CMAKE_CURRENT_SOURCE_DIR}/test/robot_state_server_15170_test.py)
  add_executable(rigid_quest_dds_bridge_test test/rigid_quest_dds_bridge_test.cpp)
  target_compile_options(rigid_quest_dds_bridge_test PRIVATE -UNDEBUG)
  target_link_libraries(rigid_quest_dds_bridge_test Eigen3::Eigen ${catkin_LIBRARIES})
  add_dependencies(rigid_quest_dds_bridge_test ${VELOCITY_IK_MESSAGE_TARGETS})
  add_test(NAME rigid_quest_dds_bridge_test COMMAND rigid_quest_dds_bridge_test)
  add_executable(quest_handshake_test test/quest_handshake_test.cpp)
  target_compile_options(quest_handshake_test PRIVATE -UNDEBUG)
  target_link_libraries(quest_handshake_test Eigen3::Eigen ${catkin_LIBRARIES})
  add_dependencies(quest_handshake_test ${VELOCITY_IK_MESSAGE_TARGETS})
  add_test(NAME quest_handshake_test COMMAND quest_handshake_test)
  add_test(NAME quest_monitor_reconnect_e2e COMMAND /usr/bin/python3 -B ${CMAKE_CURRENT_SOURCE_DIR}/test/quest_monitor_reconnect_e2e_test.py)
  set_tests_properties(quest_monitor_reconnect_e2e PROPERTIES TIMEOUT 60)
  if(TARGET rigid_quest_dds_idl)
    add_executable(rigid_quest_dds_test_publisher test/rigid_quest_dds_test_publisher.cpp)
    target_link_libraries(rigid_quest_dds_test_publisher rigid_quest_dds_idl)
    add_test(NAME rigid_quest_dds_e2e COMMAND /usr/bin/python3 -B
      ${CMAKE_CURRENT_SOURCE_DIR}/test/rigid_quest_dds_e2e_test.py
      $<TARGET_FILE:rigid_quest_dds_test_publisher>)
    set_tests_properties(rigid_quest_dds_e2e PROPERTIES TIMEOUT 60)
  endif()
  add_executable(rigid_controller_mapper_test test/rigid_controller_mapper_test.cpp)
  target_link_libraries(rigid_controller_mapper_test Eigen3::Eigen)
  add_test(NAME rigid_controller_mapper_test COMMAND rigid_controller_mapper_test)
  add_executable(rigid_pose_jump_guard_test test/rigid_pose_jump_guard_test.cpp)
  target_compile_options(rigid_pose_jump_guard_test PRIVATE -UNDEBUG)
  target_link_libraries(rigid_pose_jump_guard_test Eigen3::Eigen)
  add_test(NAME rigid_pose_jump_guard_test COMMAND rigid_pose_jump_guard_test)
  add_executable(world_18d_torso_ik_test velocity_ik/world_18d_torso_ik_test.cpp)
  target_link_libraries(world_18d_torso_ik_test velocity_ik_model velocity_ik_qp rigid_quest_proto ${catkin_LIBRARIES})
  add_dependencies(world_18d_torso_ik_test ${VELOCITY_IK_MESSAGE_TARGETS})
  foreach(ratio 0.0 0.35)
    add_test(NAME world_18d_torso_ik_${ratio} COMMAND ${PYTHON_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/run_torso_permission_regression.py
      $<TARGET_FILE:world_18d_torso_ik_test> 62 rigid_world ${ratio})
  endforeach()
  add_test(NAME world_18d_torso_ik_floor_pick COMMAND ${PYTHON_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/run_torso_permission_regression.py
    $<TARGET_FILE:world_18d_torso_ik_test> 62 rigid_world_floor_pick)
  add_executable(world_21d_reachability_base_test velocity_ik/world_21d_reachability_base_test.cpp)
  target_link_libraries(world_21d_reachability_base_test velocity_ik_model velocity_ik_qp ${catkin_LIBRARIES})
  add_dependencies(world_21d_reachability_base_test ${VELOCITY_IK_MESSAGE_TARGETS})
  add_test(NAME world_21d_reachability_base_s62 COMMAND ${PYTHON_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/run_torso_permission_regression.py
    $<TARGET_FILE:world_21d_reachability_base_test> 62 rigid_world_21d)
  set_tests_properties(world_21d_reachability_base_s62 PROPERTIES TIMEOUT 120)
  add_test(NAME world_21d_whole_body_synergy_s62 COMMAND ${PYTHON_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/run_torso_permission_regression.py
    $<TARGET_FILE:world_21d_reachability_base_test> 62 rigid_world_21d_synergy)
  set_tests_properties(world_21d_whole_body_synergy_s62 PROPERTIES TIMEOUT 120)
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
  add_test(NAME absolute_head_control_test COMMAND ${PYTHON_EXECUTABLE}
    -B ${CMAKE_CURRENT_SOURCE_DIR}/test/absolute_head_control_test.py)
  foreach(name runtime_library_path control_clock_step shared_model_resolution fixed_pipeline_hold startup_arm_action absolute_sim_source pico_discovery runtime_partition runtime_topology x86_topology model_platform_matrix absolute_robot_version absolute_end_effector velocity_ik_base_command wheel_base_linkage_controller end_effector_machine power_board_diagnostics)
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
  target_link_libraries(rnea_backend_test wheel_absolute_dynamics velocity_ik_model yaml-cpp)
  target_compile_options(rnea_backend_test PRIVATE -UNDEBUG)
  add_test(NAME rnea_backend_test COMMAND rnea_backend_test ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  foreach(model 63 210062 300062 310062 400062 400063)
    add_test(NAME rnea_backend_s${model}_test COMMAND rnea_backend_test ${CMAKE_CURRENT_SOURCE_DIR}/../.. ${model})
  endforeach()
  add_executable(full_model_contract_test test/full_model_contract_test.cpp)
  add_test(NAME full_model_contract_test COMMAND full_model_contract_test
    ${CMAKE_CURRENT_SOURCE_DIR}/../kuavo_assets)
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
