cmake_minimum_required(VERSION 3.8)
project(go1_aruco)

find_package(ament_cmake REQUIRED)
install(PROGRAMS aruco_compressed.py DESTINATION lib/${PROJECT_NAME} RENAME go1_aruco)
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../../T5/marker_detector.py" DESTINATION lib/${PROJECT_NAME})
ament_package()
