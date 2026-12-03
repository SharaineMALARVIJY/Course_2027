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
  low_level/calibration_direction2.py
  low_level/calibration_propulsion.py
  low_level/calibration_anticipation.py
  low_level/validation_propulsion.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(FILES
  low_level/course_2027_mouvement.py
  low_level/calibration_direction.py
  low_level/calibration_propulsion.py
  DESTINATION "${PYTHON_INSTALL_DIR}"
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
