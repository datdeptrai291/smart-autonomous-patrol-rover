cmake_minimum_required(VERSION 3.8)
project(patrol_rover_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Core ROS 2 build system
find_package(ament_cmake REQUIRED)

# Install simulation directories (URDF/Xacro, Gazebo Worlds, Launch scripts)
install(
  DIRECTORY
    launch
    urdf
    worlds
  DESTINATION share/${PROJECT_NAME}
)

# Install optional custom Gazebo models directory if present
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/models")
  install(
    DIRECTORY
      models
    DESTINATION share/${PROJECT_NAME}
  )
endif()

# Install executable Python nodes (FSM + Waypoint Navigator, AI Camera Scanner, Speed GUI)
install(
  PROGRAMS
    scripts/obstacle_avoidance.py
    scripts/speed_controller.py
    scripts/camera_scanner.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
