cmake_minimum_required(VERSION 3.8)
project(robotic_arm_tasks)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(robotic_arm_interfaces REQUIRED)
find_package(robotic_arm_motion REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(arm_motion_task_server src/arm_motion_task_server.cpp)
ament_target_dependencies(arm_motion_task_server
  rclcpp
  rclcpp_action
  robotic_arm_interfaces
  robotic_arm_motion
  std_srvs
)

install(
  TARGETS arm_motion_task_server
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config data launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
