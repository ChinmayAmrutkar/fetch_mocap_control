cmake_minimum_required(VERSION 2.8.3)
project(fetch_mocap_control)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  tf
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/joystick_translator.py
  scripts/cmd_delay.py
  scripts/admittance_controller.py
  scripts/safety_controller_twist.py
  scripts/experiment_logger.py
  scripts/experiment_supervisor.py
  scripts/run_trial.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
