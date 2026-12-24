cmake_minimum_required(VERSION 3.16)
project(nav2_collision_wait)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_library(nav2_collision_wait_bt SHARED src/collision_monitor_timeout.cpp)
target_compile_features(nav2_collision_wait_bt PRIVATE cxx_std_17)
target_compile_definitions(nav2_collision_wait_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(nav2_collision_wait_bt behaviortree_cpp geometry_msgs nav2_msgs nav_msgs rclcpp)
install(TARGETS nav2_collision_wait_bt LIBRARY DESTINATION lib)

ament_package()
