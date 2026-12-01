cmake_minimum_required(VERSION 3.10)
project(humanoid_controllers)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo_common/cmake/kuavo_installed.cmake)

# The unchanged release pipeline builds this public package after source stripping.
get_filename_component(OPENLET_RELEASE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
if(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64"
   AND EXISTS "${OPENLET_RELEASE_ROOT}/src/robot_competition/scripts/release_bundle.py"
   AND NOT EXISTS "${OPENLET_RELEASE_ROOT}/src/humanoid-control/humanoid_interface/package.xml")
    execute_process(COMMAND /usr/bin/python3
        "${OPENLET_RELEASE_ROOT}/src/robot_competition/scripts/release_bundle.py"
        check-public "${OPENLET_RELEASE_ROOT}" RESULT_VARIABLE OPENLET_RELEASE_RESULT)
    if(NOT OPENLET_RELEASE_RESULT EQUAL 0)
        message(FATAL_ERROR "OpenLET 4Pro release dependencies are invalid; rebuild the full-source release install/cache.")
    endif()
endif()

include(${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo_common/cmake/kuavo_arch.cmake)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g")

# Add USE_DDS option
option(USE_DDS "Enable DDS communication" OFF)
if(USE_DDS)
    add_definitions(-DUSE_DDS)
    message(STATUS "DDS communication enabled")
else()
    message(STATUS "DDS communication disabled (compile with -DUSE_DDS=ON to enable)")
endif()

# Add USE_LEJU_DDS option
option(USE_LEJU_DDS "Enable Leju DDS communication" OFF)
if(USE_LEJU_DDS)
    add_definitions(-DUSE_LEJU_DDS)
    message(STATUS "Leju DDS communication enabled")
else()
    message(STATUS "Leju DDS communication disabled (compile with -DUSE_LEJU_DDS=ON to enable)")
endif()

## Find catkin macros and libraries
find_package(catkin REQUIRED
        COMPONENTS
        roscpp
        controller_interface
        humanoid_common
        humanoid_interface
        leju_utils
        humanoid_interface_ros
        humanoid_wheel_interface
        humanoid_wheel_interface_ros
        humanoid_wbc
        humanoid_wheel_wbc
        humanoid_estimation
        ocs2_self_collision_visualization
        # ocs2_biped_robot_ros
        angles
        kuavo_msgs
        leju_mobile_base_msgs
        humanoid_interface_drake
        kuavo_common
        kuavo_solver
        std_srvs
        leju_mobile_base_msgs
        )
if(KUAVO_BUILD_FOR_AARCH64)
    find_package(drake QUIET)
    find_package(OpenVINO QUIET)
else()
    find_package(drake REQUIRED)
    find_package(OpenVINO REQUIRED)
endif()
if(drake_FOUND)
    set(KUAVO_HAS_DRAKE TRUE)
    add_definitions(-DHUMANOID_CONTROLLERS_HAS_DRAKE)
    add_definitions(-DKUAVO_HAS_DRAKE)
    message(STATUS "[humanoid_controllers] drake FOUND")
else()
    set(KUAVO_HAS_DRAKE FALSE)
    message(WARNING "[humanoid_controllers] drake NOT FOUND - wheel-arm stub only (aarch64 without Drake)")
endif()
find_package(PkgConfig REQUIRED)
if(OpenVINO_FOUND)
    add_definitions(-DHUMANOID_CONTROLLERS_HAS_OPENVINO)
    message(STATUS "[humanoid_controllers] OpenVINO FOUND")
elseif(NOT KUAVO_BUILD_FOR_AARCH64)
    message(FATAL_ERROR "[humanoid_controllers] OpenVINO required on x86_64")
else()
    message(WARNING "[humanoid_controllers] OpenVINO NOT FOUND - RL biped disabled (aarch64 wheel-arm)")
endif()
find_package(yaml-cpp REQUIRED)
pkg_check_modules(pinocchio REQUIRED pinocchio)

if (USE_DDS OR USE_LEJU_DDS)
        # Find CycloneDDS-CXX (correct package name based on reference)
        find_package(CycloneDDS-CXX REQUIRED)

        # Set up leju IDL files paths and variables (always available in DDS mode)
        set(LEJU_GENERATED_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo-ros-control-lejulib/hardware_dds_plant/include/leju/idl)

        # leju IDL generated source files (from hardware_dds_plant build)
        set(LEJU_DDS_SOURCES
            ${LEJU_GENERATED_DIR}/JointCmd.cpp
            ${LEJU_GENERATED_DIR}/SensorsData.cpp
            ${LEJU_GENERATED_DIR}/ImuData.cpp
            ${LEJU_GENERATED_DIR}/JointData.cpp
            ${LEJU_GENERATED_DIR}/EndEffectorData.cpp
        )

        set(UNITREE_SDK_INCLUDE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo-ros-control-lejulib/hardware_dds_plant/include)
        set(UNITREE_SDK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../kuavo-ros-control-lejulib/hardware_dds_plant/unitree_sdk2/${KUAVO_UNITREE_SDK_ARCH_SUBDIR})

        # Convert to absolute paths and print them
        get_filename_component(UNITREE_SDK_INCLUDE_PATH_ABS ${UNITREE_SDK_INCLUDE_PATH} ABSOLUTE)
        get_filename_component(UNITREE_SDK_LIB_DIR_ABS ${UNITREE_SDK_LIB_DIR} ABSOLUTE)

        message(WARNING "UNITREE_SDK_INCLUDE_PATH absolute path: ${UNITREE_SDK_INCLUDE_PATH_ABS}")
        message(WARNING "UNITREE_SDK_LIB_DIR absolute path: ${UNITREE_SDK_LIB_DIR_ABS}")

        if(EXISTS ${UNITREE_SDK_INCLUDE_PATH})
        message(STATUS "Found Unitree SDK include at: ${UNITREE_SDK_INCLUDE_PATH}")
        else()
        message(WARNING "Unitree SDK include not found at expected path: ${UNITREE_SDK_INCLUDE_PATH}")
        endif()

        if(EXISTS ${UNITREE_SDK_LIB_DIR})
        message(STATUS "Found Unitree SDK lib dir at: ${UNITREE_SDK_LIB_DIR}")
        else()
        message(WARNING "Unitree SDK lib dir not found at expected path: ${UNITREE_SDK_LIB_DIR}")
        endif()

        # Set up Unitree SDK library path based on reference
        set(UNITREE_SDK_LIB_PATH ${UNITREE_SDK_LIB_DIR}/libunitree_sdk2.a)
        if(EXISTS ${UNITREE_SDK_LIB_PATH})
            message(STATUS "Found Unitree SDK library at: ${UNITREE_SDK_LIB_PATH}")
        else()
            message(WARNING "Unitree SDK library not found at: ${UNITREE_SDK_LIB_PATH}")
        endif()
endif()

find_package(kuavo_estimation)
if(kuavo_estimation_FOUND AND NOT KUAVO_BUILD_FOR_AARCH64)
    add_definitions(-DKUAVO_CONTROL_LIB_FOUND)
    message(STATUS "Found kuavo_estimation")
elseif(kuavo_estimation_FOUND AND KUAVO_BUILD_FOR_AARCH64)
    message(STATUS "[humanoid_controllers] kuavo_estimation stub on aarch64 — inEKF/joint_filter disabled")
else()
    message(WARNING "Could not find kuavo_estimation, disabling kuavo_control library, if you need it, just update submodules")
endif()


catkin_package(
        INCLUDE_DIRS
                include
        LIBRARIES
                ${PROJECT_NAME}
                humanoid_interface_shm
        CATKIN_DEPENDS
                roscpp
                controller_interface
                humanoid_common
                humanoid_interface
                leju_utils
                humanoid_interface_ros
                humanoid_wheel_interface
                humanoid_wheel_interface_ros
                # mujoco_sim
                humanoid_wbc
                humanoid_wheel_wbc
                humanoid_estimation
                kuavo_estimation
                ocs2_self_collision_visualization
                
                # ocs2_biped_robot_ros
                angles
                kuavo_msgs
                leju_mobile_base_msgs
                kuavo_common
                kuavo_solver
                leju_mobile_base_msgs
)

###########
## Build ##
###########

include_directories(
        include
        ${catkin_INCLUDE_DIRS}
        ${pinocchio_INCLUDE_DIRS}
)

# Add include directories based on reference configuration
if(EXISTS ${UNITREE_SDK_INCLUDE_PATH})
    include_directories(${UNITREE_SDK_INCLUDE_PATH})
endif()

# Add DDS include directories
if(USE_DDS OR USE_LEJU_DDS)
    include_directories(${LEJU_GENERATED_DIR})  # For leju IDL generated headers
    include_directories(/usr/local/include/ddscxx)
    message(STATUS "DDS include directories configured for humanoid_controllers")
endif()

# CycloneDDS include directories will be handled by the target_link_libraries with CycloneDDS-CXX::ddscxx
if (kuavo_estimation_FOUND AND NOT KUAVO_BUILD_FOR_AARCH64)
message(STATUS "add kuavo_estimation include")
include_directories(${kuavo_estimation_INCLUDE_DIRS})
endif()

link_directories(
        ${pinocchio_LIBRARY_DIRS}
)

# arm torque controller
add_library(arm_torque_controller SHARED
  src/armTorqueController.cpp
)
target_link_libraries(arm_torque_controller
  ${catkin_LIBRARIES}
  ${pinocchio_LIBRARIES}
)
install(TARGETS arm_torque_controller
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

# 添加共享内存管理库
add_library(humanoid_interface_shm SHARED
  src/shm_manager.cpp
)

target_link_libraries(humanoid_interface_shm PUBLIC
  rt  # 添加rt库用于POSIX共享内存
)

add_dependencies(humanoid_interface_shm ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# 确保其他包能找到这个库
target_include_directories(humanoid_interface_shm PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${catkin_INCLUDE_DIRS}
)

# 设置输出目录
set_target_properties(humanoid_interface_shm
    PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib
)

# 安装规则
install(TARGETS humanoid_interface_shm
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 添加CommonDDS库
if (USE_DDS OR USE_LEJU_DDS)
        add_library(common_dds_lib SHARED
        src/CommonDDS.cpp
        ${LEJU_DDS_SOURCES}
        )

        # 设置C++标准
        set_property(TARGET common_dds_lib PROPERTY CXX_STANDARD 17)

        # CommonDDS库的依赖
        target_link_libraries(common_dds_lib PUBLIC
        CycloneDDS-CXX::ddscxx
        pthread
        ${UNITREE_SDK_LIB_PATH}
        )

        # CommonDDS库的包含目录
        target_include_directories(common_dds_lib PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:/usr/local/include/ddscxx>
        $<BUILD_INTERFACE:${LEJU_GENERATED_DIR}>
        $<INSTALL_INTERFACE:include>
        )

        # 如果Unitree SDK路径存在，添加其包含目录
        if(EXISTS ${UNITREE_SDK_INCLUDE_PATH})
        target_include_directories(common_dds_lib PUBLIC
                $<BUILD_INTERFACE:${UNITREE_SDK_INCLUDE_PATH}>
        )
        endif()

        # 设置CommonDDS库输出目录
        set_target_properties(common_dds_lib
        PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib
        )

        # CommonDDS库安装规则
        install(TARGETS common_dds_lib
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
        )
endif()

## Declare a cpp library
set(${PROJECT_NAME}_SOURCES
        src/humanoidWheelController.cpp
        src/humanoidController_wheel_wbc.cpp
        src/ArmContactForceEstimatorWheel.cpp
        src/DesiredForceManager.cpp
        src/ControlDataManager.cpp
        src/ArmTrajReceiver.cpp
        src/ArmTrajectoryInterpolator.cpp
        src/WaistKinematics.cpp
        src/ControllerCmdBlend.cpp
        src/util/TopicMonitor.cpp
        )
# Full biped controller (RL/OpenVINO) on x86_64; aarch64 uses stub when Drake/OpenVINO absent.
# Wheel WBC uses humanoidController_wheel_wbc.cpp; stub satisfies nodelet link for biped symbols.
if(KUAVO_BUILD_FOR_AARCH64)
  if(drake_FOUND AND OpenVINO_FOUND)
    list(APPEND ${PROJECT_NAME}_SOURCES src/humanoidController.cpp)
  else()
    list(APPEND ${PROJECT_NAME}_SOURCES src/humanoidController_wheel_only_stub.cpp)
  endif()
else()
  list(APPEND ${PROJECT_NAME}_SOURCES src/humanoidController.cpp)
endif()
if(OpenVINO_FOUND)
  list(APPEND ${PROJECT_NAME}_SOURCES
        src/rl/RlGaitReceiver.cpp
        src/rl/RLControllerBase.cpp
        src/rl/FallStandController.cpp
        src/rl/RLControllerManager.cpp
        src/rl/AmpWalkController.cpp
        src/rl/MoREController.cpp
        src/rl/VMPController.cpp
        src/rl/armController.cpp
        src/rl/DepthWalkController.cpp
        src/rl/waistController.cpp
        # src/AMPController.cpp
        # src/MinicController.cpp
        src/rl/VMPController.cpp
        src/rl/DanceController.cpp
        src/SitControlManager.cpp
        src/SitUpController.cpp
        )
endif()
add_library(${PROJECT_NAME} ${${PROJECT_NAME}_SOURCES})

target_link_libraries(${PROJECT_NAME}
        ${catkin_LIBRARIES}
        ${pinocchio_LIBRARIES}
        humanoid_interface_shm
        arm_torque_controller
        yaml-cpp
        )
if(drake_FOUND)
        target_link_libraries(${PROJECT_NAME} drake::drake)
endif()
if(OpenVINO_FOUND)
        target_link_libraries(${PROJECT_NAME} openvino::runtime)
endif()
if (USE_DDS OR USE_LEJU_DDS)
        target_link_libraries(${PROJECT_NAME}
                common_dds_lib
        )
endif()
if (kuavo_estimation_FOUND AND NOT KUAVO_BUILD_FOR_AARCH64)
message(STATUS "add kuavo_estimation link")
target_link_libraries(${PROJECT_NAME}
        ${kuavo_estimation_LIBRARIES}
        )
endif()

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PUBLIC ${OCS2_CXX_FLAGS})

if(drake_FOUND)
# Target trajectories publish node
add_executable(humanoid_target_trajectories_publisher
        src/TargetTrajectoriesPublisher.cpp
        )
add_dependencies(humanoid_target_trajectories_publisher
        ${PROJECT_NAME}
        ${catkin_EXPORTED_TARGETS}
        )
target_link_libraries(humanoid_target_trajectories_publisher
        ${PROJECT_NAME}
        ${catkin_LIBRARIES}
        )
target_compile_options(humanoid_target_trajectories_publisher PRIVATE ${OCS2_CXX_FLAGS})

# Cheat Controller Node
add_executable(cheat_controller_node
        src/CheatControllerNode.cpp
        )
add_dependencies(cheat_controller_node
        ${PROJECT_NAME}
        ${catkin_EXPORTED_TARGETS}
        )
target_link_libraries(cheat_controller_node
        ${PROJECT_NAME}
        ${catkin_LIBRARIES}
        )
target_compile_options(cheat_controller_node PRIVATE ${OCS2_CXX_FLAGS})
endif()

# Controller Nodelet (optional when ROS nodelet stack not in Jammy source install)
find_path(_KUAVO_NODELET_INCLUDE nodelet/nodelet.h
  PATHS /opt/ros/noetic/include ${CMAKE_INSTALL_PREFIX}/include)
if(_KUAVO_NODELET_INCLUDE)
  add_library(nodelet_controller
    src/controllerNodelet.cpp
  )
  set_target_properties(nodelet_controller PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib)
  add_dependencies(nodelet_controller ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(nodelet_controller
    ${PROJECT_NAME}
    ${catkin_LIBRARIES}
  )
  target_compile_features(nodelet_controller PUBLIC cxx_std_17)
  install(TARGETS nodelet_controller
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )

  if(drake_FOUND)
    add_library(nodelet_player
      src/playBackNodelet.cpp
    )
    set_target_properties(nodelet_player PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CATKIN_DEVEL_PREFIX}/lib)
    add_dependencies(nodelet_player ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
    target_link_libraries(nodelet_player
      ${catkin_LIBRARIES}
      ${pinocchio_LIBRARIES}
      ${PROJECT_NAME}
      drake::drake
    )
    install(TARGETS nodelet_player
      LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    )
  endif()
else()
  message(STATUS "[humanoid_controllers] Skipping nodelet targets (nodelet headers not installed)")
endif()

if(drake_FOUND)
# Normal Controller Node
add_executable(normal_controller_node
        src/NormalControllerNode.cpp
        )
add_dependencies(normal_controller_node
        ${PROJECT_NAME}
        ${catkin_EXPORTED_TARGETS}
        )
target_link_libraries(normal_controller_node
        ${PROJECT_NAME}
        ${catkin_LIBRARIES}
        )
target_compile_options(normal_controller_node PRIVATE ${OCS2_CXX_FLAGS})
endif()

#########################
###   CLANG TOOLING   ###
#########################
find_package(cmake_clang_tools QUIET)
if (cmake_clang_tools_FOUND)
    message(STATUS "Run clang tooling for target " ${PROJECT_NAME})
    add_clang_tooling(
            TARGETS ${PROJECT_NAME} humanoid_target_trajectories_publisher
            SOURCE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/include
            CT_HEADER_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
            CF_WERROR
    )
endif (cmake_clang_tools_FOUND)

#############
## Install ##
#############

# Mark executables and/or libraries for installation
if(drake_FOUND)
install(TARGETS humanoid_target_trajectories_publisher cheat_controller_node normal_controller_node
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
        )
endif()

# Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.h"
        PATTERN "*.hpp"
        PATTERN "*.cpp"
        )

# Install plugins
install(FILES humanoid_controllers_plugins.xml
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

# Install scripts
install(PROGRAMS 
        scripts/restart_urobot_service.sh
        scripts/modbus_io_bridge_node.py
        scripts/start_modbus_io_bridge.sh
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)