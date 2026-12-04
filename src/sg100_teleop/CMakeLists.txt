cmake_minimum_required(VERSION 3.10)
project(sg100_teleop)
set(CMAKE_CXX_STANDARD 17)
find_package(catkin REQUIRED COMPONENTS roscpp std_msgs geometry_msgs)
catkin_package(CATKIN_DEPENDS roscpp std_msgs geometry_msgs)
include_directories(${catkin_INCLUDE_DIRS})
add_executable(sg100_mapper_bridge src/mapper_bridge.cpp)
target_link_libraries(sg100_mapper_bridge ${catkin_LIBRARIES})
add_dependencies(sg100_mapper_bridge ${catkin_EXPORTED_TARGETS})
# hardware_node owns the dev SG100 driver and its SDK on every architecture.
install(TARGETS sg100_mapper_bridge
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
