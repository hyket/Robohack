cmake_minimum_required(VERSION 3.10)
project(go1_cameras)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

set(OpenCV_DIR /opt/opencv-4.1.1/lib/cmake/opencv4 CACHE PATH "OpenCV for Unitree Camera SDK")
find_package(OpenCV 4.1.1 EXACT REQUIRED CONFIG PATHS "${OpenCV_DIR}" NO_DEFAULT_PATH)
set(UNITREE_CAMERA_SDK /opt/UnitreecameraSDK CACHE PATH "Unitree Camera SDK directory")
foreach(library unitree_camera tstc_V4L2_xu_camera systemlog)
  find_library(${library}_PATH NAMES ${library}
    PATHS "${UNITREE_CAMERA_SDK}/lib/arm64" NO_DEFAULT_PATH)
  if(NOT ${library}_PATH)
    message(FATAL_ERROR "Unitree Camera SDK library ${library} missing in ${UNITREE_CAMERA_SDK}/lib/arm64")
  endif()
endforeach()
find_library(UDEV_LIBRARY NAMES udev)
if(NOT UDEV_LIBRARY)
  message(FATAL_ERROR "libudev missing. Install libudev-dev.")
endif()

add_executable(side_camera src/side_camera.cpp)
target_compile_features(side_camera PRIVATE cxx_std_17)
target_compile_definitions(side_camera PRIVATE OPENCV_VERSION_4)
target_include_directories(side_camera PRIVATE "${UNITREE_CAMERA_SDK}/include" ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(side_camera rclcpp sensor_msgs)
target_link_libraries(side_camera
  ${unitree_camera_PATH} ${tstc_V4L2_xu_camera_PATH} ${UDEV_LIBRARY}
  ${systemlog_PATH} ${OpenCV_LIBS} Threads::Threads)
install(TARGETS side_camera DESTINATION lib/${PROJECT_NAME})

ament_package()
