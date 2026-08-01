cmake_minimum_required(VERSION 3.8)
project(msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BodyJoints.msg"
  "msg/ArmJoints.msg"
  "msg/HandJoints.msg"
  "msg/JointState.msg"
  "msg/SceneObjects.msg"
  "msg/ContactForces.msg"
  "msg/TiansuoTeleop.msg"
  "msg/GesturesMsg.msg"
  "srv/Replay.srv"
  DEPENDENCIES
)

ament_package()
