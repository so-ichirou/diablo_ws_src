cmake_minimum_required(VERSION 3.8)
project(diablo_autonomy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# include directories
include_directories(include)

# add executable
add_executable(navigation_controller
  src/navigation_controller.cpp
)

# specify libraries to link against
ament_target_dependencies(navigation_controller
  rclcpp
  geometry_msgs
  nav_msgs
)

# install targets
install(TARGETS
  navigation_controller
  DESTINATION lib/${PROJECT_NAME}
)

# install directories
install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()