cmake_minimum_required(VERSION 3.5)
project(kuka_brake_test_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(kuka_driver_interfaces REQUIRED)
find_package(kuka_drivers_core REQUIRED)
find_package(kuka-external-control-sdk-iiqka2 CONFIG REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

generate_parameter_library(
  kuka_brake_test_controller_parameters
  src/kuka_brake_test_controller_parameters.yaml
)

add_library(${PROJECT_NAME} SHARED
  src/kuka_brake_test_controller.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(
  ${PROJECT_NAME}
  controller_interface
  kuka_driver_interfaces
  kuka_drivers_core
  kuka-external-control-sdk-iiqka2
  lifecycle_msgs
  rclcpp
)
target_link_libraries(
  ${PROJECT_NAME}
  kuka_brake_test_controller_parameters
  Kuka::kuka-external-control-sdk-iiqka2
)

target_compile_definitions(${PROJECT_NAME} PRIVATE "KUKA_BRAKE_TEST_CONTROLLER_BUILDING_LIBRARY")
target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)

pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

install(TARGETS ${PROJECT_NAME} kuka_brake_test_controller_parameters
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES controller_plugins.xml DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_package()
