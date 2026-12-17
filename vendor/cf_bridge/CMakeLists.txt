cmake_minimum_required(VERSION 3.8)
project(cf_bridge)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(crazyflie_interfaces REQUIRED)
find_package(uav_interfaces REQUIRED)
find_package(uav_utils REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(cf_motor_commands SHARED
  src/motor_commands.cpp src/acceleration_commands.cpp src/motor_log.cpp
  src/rate_commands.cpp)
target_link_libraries(cf_motor_commands Eigen3::Eigen uav_utils::vehicle_params)
target_include_directories(cf_motor_commands PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(cf_bridge_lib SHARED src/cf_bridge.cpp)
target_link_libraries(cf_bridge_lib cf_motor_commands uav_utils::vehicle_params)
ament_target_dependencies(cf_bridge_lib
  rclcpp rclcpp_components geometry_msgs nav_msgs std_msgs std_srvs crazyflie_interfaces uav_interfaces)
rclcpp_components_register_node(
    cf_bridge_lib
    PLUGIN "epas::CrazyflieBridge"
    EXECUTABLE cf_bridge
)

install(
  TARGETS cf_motor_commands cf_bridge_lib
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include
)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Linters are listed explicitly in package.xml (no ament_lint_common, whose uncrustify
  # conflicts with clang-format). Copyright and cpplint checks are not used.
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../../.clang-format-humble")
  set(ament_cmake_flake8_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../../.flake8")
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_commands test/test_motor_commands.cpp)
  target_link_libraries(test_motor_commands cf_motor_commands)
  ament_add_gtest(test_acceleration_commands test/test_acceleration_commands.cpp)
  target_link_libraries(test_acceleration_commands cf_motor_commands)
  ament_add_gtest(test_rate_commands test/test_rate_commands.cpp)
  target_link_libraries(test_rate_commands cf_motor_commands)
  ament_add_gtest(test_motor_log test/test_motor_log.cpp)
  target_link_libraries(test_motor_log cf_motor_commands)
  ament_add_gtest(test_geofence test/test_geofence.cpp)
  target_include_directories(test_geofence PRIVATE include)
  target_link_libraries(test_geofence Eigen3::Eigen)

  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_cf_bridge_node test/test_cf_bridge_node.cpp TIMEOUT 120)
  target_link_libraries(test_cf_bridge_node cf_bridge_lib)
endif()

ament_package()
