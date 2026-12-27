cmake_minimum_required(VERSION 3.5)
project(lqy_nav2_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(lqy_back_up_free_space_behavior SHARED
  src/behaviors/lqy_back_up_free_space.cpp
)

ament_auto_add_library(lqy_nav2_layers SHARED
  src/layers/lqy_intensity_voxel_layer.cpp
)

ament_auto_add_library(planners SHARED
  src/planners/lqy_inflation_escape_planner.cpp
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_intensity_voxel_layer test/test_lqy_intensity_voxel_layer.cpp)
  target_link_libraries(test_intensity_voxel_layer lqy_nav2_layers)
  ament_target_dependencies(test_intensity_voxel_layer
    nav2_costmap_2d nav2_util rclcpp sensor_msgs tf2_ros
  )
  ament_add_gtest(test_inflation_escape_planner test/test_lqy_inflation_escape_planner.cpp)
  target_link_libraries(test_inflation_escape_planner planners)
  ament_target_dependencies(test_inflation_escape_planner
    nav2_costmap_2d nav2_util rclcpp tf2_ros
  )

  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

pluginlib_export_plugin_description_file(nav2_core lqy_behavior_plugins.xml)
pluginlib_export_plugin_description_file(nav2_core lqy_planner_plugins.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d lqy_costmap_plugins.xml)

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
)
