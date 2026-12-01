cmake_minimum_required(VERSION 3.8)
project(low_level)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Stm32Telemetry.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

install(PROGRAMS low_level/stm32_uart_bridge.py DESTINATION lib/${PROJECT_NAME} RENAME stm32_uart_bridge)
install(PROGRAMS low_level/odom.py DESTINATION lib/${PROJECT_NAME} RENAME odom)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
