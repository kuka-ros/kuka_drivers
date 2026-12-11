cmake_minimum_required(VERSION 3.5)
project(kuka_rsi_driver)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(kuka_driver_interfaces REQUIRED)
find_package(kuka-external-control-sdk-iiqka2 CONFIG REQUIRED)
find_package(kuka_drivers_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(include)

# Create the library
add_library(
  ${PROJECT_NAME} SHARED
  src/hardware_interface_rsi_base.cpp
  src/rsi_xml_configuration_parser.cpp
  src/hardware_interface_rsi_only.cpp
  src/hardware_interface_mxa_rsi.cpp
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(${PROJECT_NAME} PRIVATE "KUKA_RSI_DRIVER_BUILDING_LIBRARY")
# prevent pluginlib from using boost
target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} PUBLIC hardware_interface kuka_drivers_core rclcpp rclcpp_lifecycle)
target_link_libraries(${PROJECT_NAME}
  PUBLIC Kuka::kuka-external-control-sdk-iiqka2
  PRIVATE pluginlib::pluginlib yaml-cpp)

# Shared library for robot_manager_base
add_library(robot_manager_base STATIC src/robot_manager_base.cpp)
ament_target_dependencies(
  robot_manager_base
  std_msgs
  kuka_driver_interfaces
  kuka_drivers_core
  controller_manager_msgs)
target_link_libraries(robot_manager_base kuka_drivers_core::communication_helpers)

add_executable(robot_manager_node_extended src/robot_manager_node_extended.cpp)
target_link_libraries(robot_manager_node_extended PRIVATE robot_manager_base)

add_executable(robot_manager_node_rsi_only src/robot_manager_node_rsi_only.cpp)
target_link_libraries(robot_manager_node_rsi_only PRIVATE robot_manager_base)

pluginlib_export_plugin_description_file(hardware_interface rsi_hardware_interface.xml)
pluginlib_export_plugin_description_file(hardware_interface mxa_rsi_hardware_interface.xml)


install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

install(
  TARGETS robot_manager_base robot_manager_node_extended robot_manager_node_rsi_only
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_link_lifecycle
    test/test_link_lifecycle.cpp
    src/hardware_interface_rsi_base.cpp
    src/hardware_interface_mxa_rsi.cpp
    src/hardware_interface_rsi_only.cpp
    src/rsi_xml_configuration_parser.cpp)
  ament_target_dependencies(
    test_link_lifecycle hardware_interface kuka_drivers_core rclcpp rclcpp_lifecycle)
  target_link_libraries(test_link_lifecycle
    Kuka::kuka-external-control-sdk-iiqka2 pluginlib::pluginlib yaml-cpp)

  find_package(launch_testing_ament_cmake)
  add_launch_test(test/test_driver_startup_rsi_only.py)
  add_launch_test(test/test_driver_startup_mxa_rsi.py)
  add_launch_test(test/test_driver_startup_with_external_axis.py)
  add_launch_test(test/test_driver_activation.py)
  add_launch_test(test/test_driver_activation_mxa_rsi.py TIMEOUT 120)
  add_launch_test(test/test_driver_activation_dual_arm.py)
  add_launch_test(test/test_mxa_disconnect_manager.py TIMEOUT 60)
endif()

## EXPORTS
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  kuka_drivers_core
  kuka-external-control-sdk-iiqka2
  rclcpp
  rclcpp_lifecycle
)

install(FILES
  include/kuka_rsi_driver/hardware_interface_rsi_base.hpp
  include/kuka_rsi_driver/robot_status_manager.hpp
  include/kuka_rsi_driver/rsi_event_observers.hpp
  include/kuka_rsi_driver/visibility_control.h
  DESTINATION include/${PROJECT_NAME})

install(DIRECTORY config launch test
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(PROGRAMS
  scripts/generate_krc_rsi_config.py
  scripts/rsi_monitor_node.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
