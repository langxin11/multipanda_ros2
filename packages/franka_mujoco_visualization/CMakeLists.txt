cmake_minimum_required(VERSION 3.16)
project(franka_mujoco_visualization)

find_package(ament_cmake REQUIRED)
find_package(mujoco_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(${PROJECT_NAME} SHARED src/visualization.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
ament_target_dependencies(${PROJECT_NAME} mujoco_ros pluginlib rclcpp)
pluginlib_export_plugin_description_file(mujoco_ros plugin.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_package()
