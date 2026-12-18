cmake_minimum_required(VERSION 3.16)
if(NOT VELOCITY_IK_CATKIN_BUILD)
  project(pinocchio_velocity_ik LANGUAGES CXX)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
find_package(pinocchio REQUIRED)
add_subdirectory(
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party_libs/proxsuite
  ${CMAKE_CURRENT_BINARY_DIR}/proxsuite)
if(NOT VELOCITY_IK_CATKIN_BUILD)
  find_package(catkin REQUIRED COMPONENTS roscpp roslib nav_msgs std_msgs std_srvs kuavo_msgs)
  set(VELOCITY_IK_MESSAGE_INCLUDE "" CACHE PATH "Generated message headers")
endif()
add_library(velocity_ik_model STATIC model_pinocchio.cpp)
target_link_libraries(velocity_ik_model PUBLIC pinocchio::pinocchio)
target_include_directories(velocity_ik_model PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
add_library(velocity_ik_qp STATIC weighted_qp.cpp)
target_link_libraries(velocity_ik_qp PUBLIC kuavo_proxsuite)
target_include_directories(velocity_ik_qp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
add_executable(pinocchio_velocity_ik_node ../src/pinocchio_velocity_ik_node.cpp)
target_include_directories(pinocchio_velocity_ik_node PRIVATE ../include ${VELOCITY_IK_MESSAGE_INCLUDE} ${catkin_INCLUDE_DIRS})
target_link_libraries(pinocchio_velocity_ik_node PRIVATE velocity_ik_model velocity_ik_qp ${catkin_LIBRARIES})
if(VELOCITY_IK_CATKIN_BUILD)
  add_dependencies(pinocchio_velocity_ik_node ${VELOCITY_IK_MESSAGE_TARGETS})
  install(TARGETS pinocchio_velocity_ik_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()

find_package(Threads REQUIRED)
target_link_libraries(velocity_ik_qp PUBLIC Threads::Threads)

if(CATKIN_ENABLE_TESTING)
  enable_testing()
  find_package(PythonInterp 3 REQUIRED)

  add_executable(velocity_ik_continuous_torso_orientation_test continuous_torso_orientation_test.cpp)
  target_link_libraries(velocity_ik_continuous_torso_orientation_test Eigen3::Eigen)
  target_compile_options(velocity_ik_continuous_torso_orientation_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_continuous_torso_orientation_test COMMAND velocity_ik_continuous_torso_orientation_test)

  add_executable(velocity_ik_frozen_qp_test frozen_qp_test.cpp)
  target_link_libraries(velocity_ik_frozen_qp_test PRIVATE velocity_ik_qp)
  add_test(NAME velocity_ik_frozen_qp_test COMMAND velocity_ik_frozen_qp_test
    ${CMAKE_CURRENT_SOURCE_DIR}/frozen_qp_regression.json)

  add_executable(velocity_ik_local_regression_test local_regression_test.cpp)
  target_link_libraries(velocity_ik_local_regression_test PRIVATE velocity_ik_qp)

  add_executable(velocity_ik_fixed_prepare_transaction_test fixed_prepare_transaction_test.cpp)
  add_executable(velocity_ik_sample_freshness_test sample_freshness_test.cpp)

  add_executable(velocity_ik_exact_stop_test exact_stop_test.cpp)
  target_link_libraries(velocity_ik_exact_stop_test PRIVATE velocity_ik_model)

  add_executable(velocity_ik_operating_temporal_test operating_temporal_test.cpp)
  target_link_libraries(velocity_ik_operating_temporal_test PRIVATE velocity_ik_qp)

  foreach(test_target velocity_ik_operating_temporal_test velocity_ik_sample_freshness_test
      velocity_ik_fixed_prepare_transaction_test velocity_ik_exact_stop_test
      velocity_ik_local_regression_test)
    target_compile_options(${test_target} PRIVATE -UNDEBUG)
    add_test(NAME ${test_target} COMMAND ${test_target})
  endforeach()

  add_executable(velocity_ik_async_pod_test async_pod_test.cpp)
  target_compile_options(velocity_ik_async_pod_test PRIVATE -UNDEBUG)
  target_link_libraries(velocity_ik_async_pod_test Threads::Threads)
  add_test(NAME velocity_ik_async_pod_test COMMAND velocity_ik_async_pod_test)

  add_executable(velocity_ik_startup_readiness_test startup_readiness_test.cpp)
  target_compile_options(velocity_ik_startup_readiness_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_startup_readiness_test COMMAND velocity_ik_startup_readiness_test)

  add_executable(velocity_ik_innovation_reference_test innovation_reference_test.cpp)
  target_link_libraries(velocity_ik_innovation_reference_test PRIVATE velocity_ik_model)
  target_compile_options(velocity_ik_innovation_reference_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_innovation_reference_test COMMAND velocity_ik_innovation_reference_test)

  add_executable(velocity_ik_reference_dynamics_test reference_dynamics_test.cpp)
  target_link_libraries(velocity_ik_reference_dynamics_test PRIVATE velocity_ik_model)
  target_compile_options(velocity_ik_reference_dynamics_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_reference_dynamics_test COMMAND velocity_ik_reference_dynamics_test)

  add_executable(velocity_ik_continuous_reference_test continuous_reference_test.cpp)
  target_link_libraries(velocity_ik_continuous_reference_test PRIVATE velocity_ik_model)
  target_compile_options(velocity_ik_continuous_reference_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_continuous_reference_test COMMAND velocity_ik_continuous_reference_test)

  add_executable(velocity_ik_teleop_continuity_test teleop_continuity_test.cpp)
  target_compile_options(velocity_ik_teleop_continuity_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_teleop_continuity_test COMMAND velocity_ik_teleop_continuity_test)

  add_executable(velocity_ik_orientation_bandwidth_test orientation_bandwidth_test.cpp)
  target_link_libraries(velocity_ik_orientation_bandwidth_test PRIVATE velocity_ik_model)
  target_compile_options(velocity_ik_orientation_bandwidth_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_orientation_bandwidth_test COMMAND velocity_ik_orientation_bandwidth_test)

  add_executable(velocity_ik_fixed_bandwidth_test fixed_bandwidth_reference_test.cpp)
  target_compile_options(velocity_ik_fixed_bandwidth_test PRIVATE -UNDEBUG)
  target_link_libraries(velocity_ik_fixed_bandwidth_test Eigen3::Eigen)
  add_test(NAME velocity_ik_fixed_bandwidth_test COMMAND velocity_ik_fixed_bandwidth_test)

  add_executable(velocity_ik_joint_jerk_test joint_jerk_test.cpp)
  target_compile_options(velocity_ik_joint_jerk_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_joint_jerk_test COMMAND velocity_ik_joint_jerk_test)

  add_executable(velocity_ik_model_alignment_test model_alignment_test.cpp)
  target_link_libraries(velocity_ik_model_alignment_test PRIVATE velocity_ik_model)
  add_test(NAME velocity_ik_model_alignment_test COMMAND velocity_ik_model_alignment_test
    ${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo_assets ${CMAKE_CURRENT_SOURCE_DIR}/../config/model_s62.json)
  foreach(model 210062 310062)
    add_test(NAME velocity_ik_model_alignment_s${model}_test COMMAND ${PYTHON_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/../test/model_alignment_runner.py
      $<TARGET_FILE:velocity_ik_model_alignment_test> ${model})
  endforeach()
  add_test(NAME velocity_ik_model_alignment_s63_test COMMAND velocity_ik_model_alignment_test
    ${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo_assets ${CMAKE_CURRENT_SOURCE_DIR}/../config/model_s63.json 63)
  add_test(NAME velocity_ik_model_alignment_400062_test COMMAND velocity_ik_model_alignment_test
    ${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo_assets ${CMAKE_CURRENT_SOURCE_DIR}/../config/model_s400062.json 400062)

  add_executable(velocity_ik_runtime_window_test runtime_window_test.cpp)
  target_compile_options(velocity_ik_runtime_window_test PRIVATE -UNDEBUG)
  target_link_libraries(velocity_ik_runtime_window_test pthread)
  add_test(NAME velocity_ik_runtime_window_test COMMAND velocity_ik_runtime_window_test)

  add_executable(velocity_ik_qp_result_acceptance_test qp_result_acceptance_test.cpp)
  target_link_libraries(velocity_ik_qp_result_acceptance_test PRIVATE velocity_ik_qp)
  target_compile_options(velocity_ik_qp_result_acceptance_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_qp_result_acceptance_test COMMAND velocity_ik_qp_result_acceptance_test)

  add_executable(velocity_ik_third_order_position_test third_order_position_reference_test.cpp)
  target_link_libraries(velocity_ik_third_order_position_test Eigen3::Eigen)
  target_compile_options(velocity_ik_third_order_position_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_third_order_position_test COMMAND velocity_ik_third_order_position_test)

  add_executable(velocity_ik_shm_phase_lock_test shm_phase_lock_test.cpp)
  target_compile_options(velocity_ik_shm_phase_lock_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_shm_phase_lock_test COMMAND velocity_ik_shm_phase_lock_test)

  add_executable(velocity_ik_base_reachability_planner_test base_reachability_planner_test.cpp)
  target_link_libraries(velocity_ik_base_reachability_planner_test PRIVATE velocity_ik_model)
  target_compile_options(velocity_ik_base_reachability_planner_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_ik_base_reachability_planner_test COMMAND velocity_ik_base_reachability_planner_test
    ${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo_assets ${CMAKE_CURRENT_SOURCE_DIR}/../config)
  set_tests_properties(velocity_ik_base_reachability_planner_test PROPERTIES TIMEOUT 120)
endif()
