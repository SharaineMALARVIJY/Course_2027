cmake_minimum_required(VERSION 3.8)
project(low_level)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Stm32Debug.msg"
  "msg/Stm32Telemetry.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

install(PROGRAMS
  low_level/bridge_stm32.py
  low_level/odom.py
  low_level/calibration_direction.py
  low_level/calibration_direction_max.py
  low_level/calibration_propulsion1.py
  low_level/calibration_propulsion2.py
  low_level/calibration_propulsion3.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY low_level/modules
  DESTINATION lib/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py"
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_offsets test/test_offsets.py)
  ament_add_pytest_test(test_braquage test/test_braquage.py)
endif()

ament_package()
