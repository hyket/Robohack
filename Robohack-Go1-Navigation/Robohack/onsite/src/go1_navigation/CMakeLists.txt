cmake_minimum_required(VERSION 3.8)
project(go1_navigation)
find_package(ament_cmake REQUIRED)

set(repo "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
add_library(go1_scan_normals SHARED src/scan_normals.cpp)
target_compile_features(go1_scan_normals PRIVATE cxx_std_17)
install(TARGETS go1_scan_normals LIBRARY DESTINATION share/${PROJECT_NAME}/runtime)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES "${repo}/T4/node.py" "${repo}/T4/core.py" "${repo}/T5/cmd_vel_guard.py"
  "${repo}/T5/aruco_node.py"
  DESTINATION share/${PROJECT_NAME}/runtime)
install(FILES "${repo}/T5/nav2_params.yaml" "${repo}/T5/slam_params.yaml"
  "${repo}/T5/navigate_to_pose.xml" DESTINATION share/${PROJECT_NAME}/config)
ament_package()
