cmake_minimum_required(VERSION 3.8)
project(go1_bringup)

find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS attempt_bag.py DESTINATION lib/${PROJECT_NAME} RENAME attempt_bag)
ament_package()
