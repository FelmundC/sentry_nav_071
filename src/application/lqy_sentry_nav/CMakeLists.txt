cmake_minimum_required(VERSION 3.8)
project(lqy_sentry_nav)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

install(PROGRAMS
  scripts/io/lqy_serial_bridge.py
  scripts/mapping/lqy_exploration_start.py
  scripts/mapping/lqy_map_filter.py
  scripts/mapping/lqy_map_recorder.py
  scripts/mapping/lqy_scan_filter.py
  scripts/navigation/lqy_command_router.py
  scripts/navigation/lqy_initial_pose.py
  scripts/simulation/lqy_simulation_start.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
