cmake_minimum_required(VERSION 3.8)
project(go1_navigation)

find_package(ament_cmake REQUIRED)

set(repo_root "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/go1_odometry scripts/cmd_vel_guard DESTINATION lib/${PROJECT_NAME})
install(FILES "${repo_root}/T4/node.py" DESTINATION lib/${PROJECT_NAME} RENAME odometry_node.py)
install(FILES "${repo_root}/T4/core.py" DESTINATION lib/${PROJECT_NAME})
install(FILES "${repo_root}/T5/slam_params.yaml" DESTINATION share/${PROJECT_NAME}/config)
install(FILES "${repo_root}/T5/cmd_vel_guard.py" DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS survey.py DESTINATION lib/${PROJECT_NAME} RENAME wall_survey)

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(survey_routing test/test_survey_routing.py TIMEOUT 60)
endif()
ament_package()
