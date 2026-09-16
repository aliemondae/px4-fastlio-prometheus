cmake_minimum_required(VERSION 3.0.2)
project(fastlio_px4_bridge)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/fastlio_to_mavros.py
  scripts/gazebo_ros1_receiver.py
  scripts/gazebo_fastlio_motion_probe.py
  scripts/gazebo_px4_offboard_step.py
  scripts/gazebo_px4_offboard_motion_validation.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
