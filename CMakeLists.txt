cmake_minimum_required(VERSION 3.5)
project(gcamp_gazebo)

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
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY config description launch worlds models behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  launch/dynamic_tf_broadcaster.py
  launch/diff_drive_adapter.py
  launch/detect.py
  launch/lane_detect.py
  launch/hybrid_pure_pursuit.py
  launch/goal_pose_nav2_bridge.py
  launch/small_city_route_planner.py
  launch/sq_dataset_playback.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  launch/small_city_lane_planner_core.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
