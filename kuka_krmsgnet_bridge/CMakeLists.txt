cmake_minimum_required(VERSION 3.8)
project(kuka_krmsgnet_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(kuka_driver_interfaces REQUIRED)
find_package(kuka_external_control_sdk_common REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/krmsgnet_parser.cpp
  src/udp_receiver.cpp
  src/kuka_krmsgnet_bridge_node.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} Kuka::kuka-external-control-sdk-common)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(${PROJECT_NAME}
  kuka_driver_interfaces
  rcl_interfaces
  rclcpp
  rclcpp_components
)
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "kuka_krmsgnet_bridge::KRMsgNetBridgeNode"
  EXECUTABLE kuka_krmsgnet_bridge_node
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(krmsgnet_parser_test
    test/krmsgnet_parser_test.cpp
    src/krmsgnet_parser.cpp
  )
  ament_target_dependencies(krmsgnet_parser_test kuka_driver_interfaces)
  target_include_directories(krmsgnet_parser_test PRIVATE include)
  target_compile_features(krmsgnet_parser_test PRIVATE cxx_std_17)

  ament_add_gtest(udp_receiver_test
    test/udp_receiver_test.cpp
    src/udp_receiver.cpp
  )
  target_include_directories(udp_receiver_test PRIVATE include)
  target_compile_features(udp_receiver_test PRIVATE cxx_std_17)
  target_link_libraries(udp_receiver_test Kuka::kuka-external-control-sdk-common)
endif()

ament_export_dependencies(
  rcl_interfaces rclcpp rclcpp_components kuka_driver_interfaces
  kuka_external_control_sdk_common)
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_package()
