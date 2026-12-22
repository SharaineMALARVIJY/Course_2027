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
  low_level/twist_to_ackermann.py
  low_level/stm32_sensors.py
  low_level/calibration_direction2.py
  low_level/calibration_direction1.py
  low_level/calibration_propulsion1.py
  low_level/calibration_propulsion2.py
  low_level/validation_propulsion.py
  low_level/mesure_mur_lidar.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_python_install_module(low_level/low_level_configuration.py)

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
  ament_add_pytest_test(test_configuration_robot test/test_configuration_robot.py)
  ament_add_pytest_test(test_navigation_ros test/test_navigation_ros.py)
  ament_add_pytest_test(test_mesure_mur_lidar test/test_mesure_mur_lidar.py)
endif()

ament_package()
