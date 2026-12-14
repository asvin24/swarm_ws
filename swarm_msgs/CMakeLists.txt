cmake_minimum_required(VERSION 3.12)
project(swarm_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# One find_package + one DEPENDENCIES entry per message package your .msg files use
# (and a matching <depend> in package.xml).
find_package(std_msgs REQUIRED)

# Every .msg file in msg/ is built automatically: add or delete a file, then colcon build.
# CONFIGURE_DEPENDS makes CMake re-check the folder on every build.
file(GLOB MSG_FILES CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" "msg/*.msg")

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()