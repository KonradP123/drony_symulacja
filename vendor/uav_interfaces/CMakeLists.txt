cmake_minimum_required(VERSION 3.8)
project(uav_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)

set(msg_files
  "msg/AccelerationSetpoint.msg"
  "msg/FlatOutputs.msg"
  "msg/MotorThrusts.msg"
  "msg/TakeoffStatus.msg"
  "msg/ThrustAndRates.msg"
  "msg/ThrustAndTorque.msg"
  "msg/Trajectory.msg"
)

set(action_files
  "action/FollowTrajectory.action"
)

set(srv_files
  "srv/GetTrajectory.srv"
  "srv/GoTo.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${action_files}
  ${srv_files}
  DEPENDENCIES
    geometry_msgs
    builtin_interfaces
    action_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Linters are listed explicitly in package.xml (no ament_lint_common, whose uncrustify
  # conflicts with clang-format). Copyright and cpplint checks are not used.
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../../.clang-format-humble")
  set(ament_cmake_flake8_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../../.flake8")
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
