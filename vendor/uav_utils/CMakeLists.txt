cmake_minimum_required(VERSION 3.8)
project(uav_utils)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(uav_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(vehicle_params SHARED src/vehicle_params.cpp src/rotor_allocation.cpp)
ament_target_dependencies(vehicle_params rclcpp)
target_link_libraries(vehicle_params Eigen3::Eigen)
target_include_directories(vehicle_params PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(trajectory_watcher_lib SHARED src/trajectory_watcher.cpp)
ament_target_dependencies(trajectory_watcher_lib rclcpp rclcpp_components uav_interfaces)
target_link_libraries(trajectory_watcher_lib vehicle_params)
target_include_directories(trajectory_watcher_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
rclcpp_components_register_node(
    trajectory_watcher_lib
    PLUGIN "epas::TrajectoryWatcher"
    EXECUTABLE trajectory_watcher
)

install(
  TARGETS vehicle_params trajectory_watcher_lib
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
ament_export_dependencies(rclcpp Eigen3)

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
  ament_add_gtest(test_vehicle_params test/test_vehicle_params.cpp)
  target_link_libraries(test_vehicle_params vehicle_params)
  ament_add_gtest(test_rotor_allocation test/test_rotor_allocation.cpp)
  target_link_libraries(test_rotor_allocation vehicle_params)
  ament_add_gtest(test_trajectory_utils test/test_trajectory_utils.cpp)
  target_include_directories(test_trajectory_utils PRIVATE include)
  target_link_libraries(test_trajectory_utils Eigen3::Eigen)
  ament_target_dependencies(test_trajectory_utils uav_interfaces)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_metrics test/test_metrics.py)
  ament_add_pytest_test(test_dtw_statistics test/test_dtw_statistics.py)
endif()

ament_package()
