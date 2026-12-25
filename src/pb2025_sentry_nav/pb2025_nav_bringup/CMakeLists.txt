cmake_minimum_required(VERSION 3.12)
project(pb2025_nav_bringup)

find_package(ament_cmake_auto REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Regenerate even when a parameter file was added or removed since configuration.
set(nav_params "${CMAKE_CURRENT_BINARY_DIR}/nav2_params.yaml")
add_custom_target(compose_nav_params ALL
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/compose_nav_params.py"
          "${CMAKE_CURRENT_SOURCE_DIR}/config/reality/params" "${nav_params}"
  BYPRODUCTS "${nav_params}"
  VERBATIM
)
install(FILES "${nav_params}" DESTINATION share/${PROJECT_NAME}/config/reality)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_flake8
  )
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  map
  pcd
  config
  behavior_trees
  rviz
)
