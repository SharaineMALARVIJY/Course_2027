cmake_minimum_required(VERSION 3.8)
project(low_level)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Stm32Telemetry.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

install(PROGRAMS low_level/bridge_stm32.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS low_level/odom.py DESTINATION lib/${PROJECT_NAME} RENAME odom)
install(PROGRAMS low_level/calibration_direction.py DESTINATION lib/${PROJECT_NAME} RENAME calibration_direction)
install(PROGRAMS low_level/calibration_direction2.py DESTINATION lib/${PROJECT_NAME} RENAME calibration_direction2)
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(FILES low_level/course_2027_mouvement.py low_level/calibration_direction.py DESTINATION "${PYTHON_INSTALL_DIR}")
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
