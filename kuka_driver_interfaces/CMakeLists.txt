cmake_minimum_required(VERSION 3.5)
project(kuka_driver_interfaces)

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

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FriConfiguration.msg"
  "msg/FRIState.msg"
<<<<<<< HEAD
  "msg/KssStatus.msg"
=======
  "msg/FRIStateArray.msg"
  "msg/HardwareEvent.msg"
  "msg/KRMsgNetEvent.msg"
  "msg/KssStatus.msg"
  "msg/KssStatusArray.msg"
  "srv/BrakeTest.srv"
  DEPENDENCIES
    builtin_interfaces
>>>>>>> 5328d25 (BrakeTest, KRMsgNet, other improvements (#16))
)

if(BUILD_TESTING)

endif()

ament_package()
