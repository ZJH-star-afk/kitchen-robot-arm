cmake_minimum_required(VERSION 3.8)
project(motor_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)

set(motor_driver_sources
  src/damiao_protocol.cpp
  src/motor_driver.cpp
  src/u2canfd_device.cpp
  src/u2canfd_motor_bus.cpp
  third_party/usb_canfd_driver/src/damiao.cpp
)

set(motor_driver_private_includes
  ${LIBUSB_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/usb_canfd_driver/include
)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(U2CANFD_LIB_DIR lib_arm)
else()
  set(U2CANFD_LIB_DIR lib)
endif()

set(motor_driver_link_libraries
  Threads::Threads
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/usb_canfd_driver/${U2CANFD_LIB_DIR}/libu2canfd.a
  ${LIBUSB_LIBRARIES}
)

add_library(
  motor_driver
  ${motor_driver_sources}
)
set_target_properties(motor_driver PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(
  motor_driver
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE
  ${motor_driver_private_includes}
)
target_link_libraries(motor_driver PUBLIC ${motor_driver_link_libraries})
target_compile_definitions(motor_driver PUBLIC MOTOR_DRIVER_HAS_U2CANFD=1)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS motor_driver
  EXPORT export_motor_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

add_executable(
  u2canfd_probe
  src/u2canfd_probe_main.cpp
)
target_include_directories(
  u2canfd_probe
  PRIVATE
  ${motor_driver_private_includes}
)
target_link_libraries(u2canfd_probe motor_driver)

install(
  TARGETS u2canfd_probe
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_FILE_EXCLUDE
    third_party/usb_canfd_driver/include/usb_canfd_driver/crc.h
    third_party/usb_canfd_driver/include/usb_canfd_driver/damiao.h
    third_party/usb_canfd_driver/include/usb_canfd_driver/usb_class.h
    third_party/usb_canfd_driver/src/damiao.cpp
    third_party/usb_canfd_driver/test/control_demo.cpp
  )
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # 保持第三方 usb_canfd_driver 代码原样，不对整个包执行 uncrustify。
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_mock_motor_bus test/test_mock_motor_bus.cpp)
  target_link_libraries(test_mock_motor_bus motor_driver)

  ament_add_gtest(test_damiao_protocol test/test_damiao_protocol.cpp)
  target_link_libraries(test_damiao_protocol motor_driver)
endif()

ament_export_targets(export_motor_driver HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(motor_driver)
ament_package()
