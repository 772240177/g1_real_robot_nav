cmake_minimum_required(VERSION 3.8)
project(me_nav2_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

install(DIRECTORY
  launch
  config
  pcd
  map
  rviz
  DESTINATION share/${PROJECT_NAME}
)

# odom TF 动态广播器
install(PROGRAMS
  me_nav2_bringup/odom_tf_broadcaster.py
  me_nav2_bringup/app_motion_services.py
  me_nav2_bringup/app_nav_gateway.py
  me_nav2_bringup/guard_navi_receiver.py
  me_nav2_bringup/pad_cmd_selector.py
  me_nav2_bringup/web_map_republisher.py
  DESTINATION lib/${PROJECT_NAME}
)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
