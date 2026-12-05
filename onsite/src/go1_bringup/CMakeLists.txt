cmake_minimum_required(VERSION 3.8)
project(go1_bringup)

find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS attempt_bag.py DESTINATION lib/${PROJECT_NAME} RENAME attempt_bag)
install(FILES attempt_result.py DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(attempt_check test
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
endif()
ament_package()
