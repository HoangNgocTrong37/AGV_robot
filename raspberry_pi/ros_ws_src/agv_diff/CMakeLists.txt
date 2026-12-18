cmake_minimum_required(VERSION 3.0.2)
project(agv_diff)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/agv_base_driver.py
  scripts/calibrate_ticks_lidar.py
  scripts/slam_web_ui.py
  scripts/nav_web_ui.py
  scripts/agv_web_control.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
