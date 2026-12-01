cmake_minimum_required(VERSION 3.0.2)
project(robot_competition)
find_package(catkin REQUIRED COMPONENTS rospy std_msgs std_srvs sensor_msgs geometry_msgs kuavo_msgs tf2_msgs)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/competition_entry.py scripts/task1_action.py scripts/task2_action.py scripts/task3_action.py scripts/native_viewer.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES README.md TASK3.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(DIRECTORY launch config assets DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
