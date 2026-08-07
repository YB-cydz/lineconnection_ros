cmake_minimum_required(VERSION 3.22)
project(moveit
)

find_package(ament_cmake REQUIRED)

ament_package()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/plan_node.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/ik_node.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/scene_objects_node.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/trac_node.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/arm_init_node.py DESTINATION lib/${PROJECT_NAME})
