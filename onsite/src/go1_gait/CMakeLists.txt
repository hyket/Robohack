cmake_minimum_required(VERSION 3.8)
project(go1_gait NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
ament_get_python_install_dir(python_install_dir)

set(t3_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../../T3")
install(FILES "${t3_dir}/policy.py" DESTINATION "${python_install_dir}/T3")
install(FILES "${t3_dir}/checkpoints/B.R.U.T.npz" "${t3_dir}/checkpoints/LICENSE-walk-these-ways.txt"
  DESTINATION "${python_install_dir}/T3/checkpoints")
install(PROGRAMS go1_gait/node.py DESTINATION lib/${PROJECT_NAME} RENAME go1_gait)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(NAME go1_gait_replay COMMAND ${CMAKE_COMMAND} -E env
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../../.."
    "PYTHONDONTWRITEBYTECODE=1"
    "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_replay.py")
  add_test(NAME go1_gait_ros COMMAND ${CMAKE_COMMAND} -E env
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../../..:$ENV{PYTHONPATH}"
    "PYTHONDONTWRITEBYTECODE=1" "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=186"
    "OPENBLAS_NUM_THREADS=1" "OMP_NUM_THREADS=1" "GO1_GAIT_REQUIRE_ROS=1"
    "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_node.py")
  set_tests_properties(go1_gait_ros PROPERTIES TIMEOUT 40)
endif()

ament_package()
