cmake_minimum_required(VERSION 3.8)
project(ros2_arm_impedance_sim)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS arm_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME arm_controller
)

install(
  DIRECTORY launch urdf rviz config worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
