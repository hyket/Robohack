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

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(NAME go1_gait_replay COMMAND ${CMAKE_COMMAND} -E env
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../../.."
    "PYTHONDONTWRITEBYTECODE=1"
    "${Python3_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}/test")
endif()

ament_package()
