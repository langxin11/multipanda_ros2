cmake_minimum_required(VERSION 3.5)
project(franka_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
# rviz_common locates its matching Qt Widgets (Qt 5 on Noble, Qt 6 on RoboStack).
find_package(rviz_common REQUIRED)

add_executable(panda_rviz src/panda_rviz.cpp)
target_compile_features(panda_rviz PRIVATE cxx_std_17)
target_link_libraries(panda_rviz PRIVATE Qt::Widgets rclcpp::rclcpp rviz_common::rviz_common)
install(TARGETS panda_rviz DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config launch srdf rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/publish_workspace_scene.py scripts/sync_sim_objects.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(${PROJECT_NAME}_srdf_tests test/srdf_tests.py)
  ament_add_pytest_test(${PROJECT_NAME}_workspace_scene_tests test/test_workspace_scene.py)
  ament_add_pytest_test(${PROJECT_NAME}_sim_scene_tests test/test_sim_scene.py)
endif()

ament_package()
