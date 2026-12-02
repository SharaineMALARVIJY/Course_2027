cmake_minimum_required(VERSION 3.8)
project(tests)

find_package(ament_cmake REQUIRED)

install(PROGRAMS propulsion.py DESTINATION lib/${PROJECT_NAME} RENAME propulsion)

ament_package()
