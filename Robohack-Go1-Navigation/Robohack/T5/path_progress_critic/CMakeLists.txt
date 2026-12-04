cmake_minimum_required(VERSION 3.8)
project(robohack_t5_path_progress)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_behaviors REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED path_progress_critic.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
ament_target_dependencies(${PROJECT_NAME} dwb_core dwb_msgs geometry_msgs nav_2d_msgs nav2_costmap_2d pluginlib)
pluginlib_export_plugin_description_file(dwb_core plugins.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)

add_library(robohack_t5_replanning_bt SHARED replanning_bt.cpp)
target_compile_features(robohack_t5_replanning_bt PRIVATE cxx_std_17)
target_compile_definitions(robohack_t5_replanning_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(robohack_t5_replanning_bt
  behaviortree_cpp_v3 nav2_behavior_tree nav2_msgs nav2_util nav_msgs rclcpp tf2_geometry_msgs)
install(TARGETS robohack_t5_replanning_bt LIBRARY DESTINATION lib)

add_library(robohack_t5_path_alignment SHARED path_alignment.cpp)
target_compile_features(robohack_t5_path_alignment PRIVATE cxx_std_17)
ament_target_dependencies(robohack_t5_path_alignment
  nav2_behaviors nav2_core nav2_costmap_2d nav2_msgs nav2_util pluginlib tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core behaviors.xml)
install(TARGETS robohack_t5_path_alignment LIBRARY DESTINATION lib)

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
