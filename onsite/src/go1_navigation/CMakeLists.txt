cmake_minimum_required(VERSION 3.8)
project(go1_navigation)

find_package(ament_cmake REQUIRED)

set(repo_root "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES "${repo_root}/T4/node.py" "${repo_root}/T4/core.py"
  DESTINATION share/${PROJECT_NAME}/odometry)
install(FILES "${repo_root}/T5/slam_params.yaml" DESTINATION share/${PROJECT_NAME}/config)
install(FILES "${repo_root}/T5/cmd_vel_guard.py" DESTINATION share/${PROJECT_NAME}/navigation)
install(PROGRAMS survey.py DESTINATION lib/${PROJECT_NAME} RENAME wall_survey)

ament_package()
