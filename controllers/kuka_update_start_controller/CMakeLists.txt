cmake_minimum_required(VERSION 3.16)
project(kuka_update_start_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(kuka_drivers_core REQUIRED)
find_package(pluginlib REQUIRED)

generate_parameter_library(
  kuka_update_start_controller_parameters
  src/kuka_update_start_controller_parameters.yaml
)

add_library(${PROJECT_NAME} SHARED src/kuka_update_start_controller.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} controller_interface kuka_drivers_core pluginlib)
target_link_libraries(${PROJECT_NAME} kuka_update_start_controller_parameters)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(
  ${PROJECT_NAME} PRIVATE "KUKA_UPDATE_START_CONTROLLER_BUILDING_LIBRARY")

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)

endif()

ament_export_include_directories(
  "include/${PROJECT_NAME}"
)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(controller_interface generate_parameter_library)
pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)
ament_package()
