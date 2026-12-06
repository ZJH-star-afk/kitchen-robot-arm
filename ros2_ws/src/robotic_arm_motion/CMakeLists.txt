cmake_minimum_required(VERSION 3.8)
project(robotic_arm_motion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(pinocchio REQUIRED)
find_package(rclcpp REQUIRED)

add_library(moveit_motion_executor SHARED
  src/moveit_motion_executor.cpp
)
target_include_directories(moveit_motion_executor PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(moveit_motion_executor
  geometry_msgs
  moveit_ros_planning_interface
  rclcpp
)

add_library(pinocchio_motion_model SHARED
  src/pinocchio_motion_model.cpp
)
target_include_directories(pinocchio_motion_model PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(pinocchio_motion_model
  pinocchio::pinocchio
)

install(
  TARGETS moveit_motion_executor pinocchio_motion_model
  EXPORT export_moveit_motion_executor
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_moveit_motion_executor HAS_LIBRARY_TARGET)
ament_export_dependencies(
  geometry_msgs
  moveit_ros_planning_interface
  pinocchio
  rclcpp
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
