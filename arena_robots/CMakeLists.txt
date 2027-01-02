cmake_minimum_required(VERSION 3.5)
project(arena_robots)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

install(
  DIRECTORY robots/
  DESTINATION share/${PROJECT_NAME}/robots
)

install(
  DIRECTORY components/
  DESTINATION share/${PROJECT_NAME}/components
  PATTERN ".git*" EXCLUDE
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)

ament_python_install_package(${PROJECT_NAME})

add_executable(nav2_container src/nav2_container.cpp)
target_compile_features(nav2_container PRIVATE cxx_std_17)
set_target_properties(nav2_container PROPERTIES ENABLE_EXPORTS ON)
target_link_libraries(nav2_container rclcpp::rclcpp rclcpp_components::component_manager)
install(TARGETS nav2_container DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/task_server DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/goal_to_plan_bridge DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/clearance_speed_relay DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/power_publisher DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/drone_direct DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/acoustics_publisher DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/robot_helper DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/meshnav_obstacles DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/lever_door_opener DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(${PROJECT_NAME}_pytest tests
    TIMEOUT 600
  )
  find_package(ament_cmake_gtest REQUIRED)
  find_package(behaviortree_cpp REQUIRED)
  find_package(nav2_behavior_tree REQUIRED)
  ament_add_gtest(test_behavior_trees tests/test_behavior_trees.cpp)
  target_compile_features(test_behavior_trees PRIVATE cxx_std_17)
  target_compile_definitions(test_behavior_trees PRIVATE INTER_PLANNERS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config/nav2/interplanners")
  target_link_libraries(test_behavior_trees behaviortree_cpp::behaviortree_cpp)
  if(TARGET nav2_behavior_tree::nav2_behavior_tree)
    target_link_libraries(test_behavior_trees nav2_behavior_tree::nav2_behavior_tree)
  else()
    target_include_directories(test_behavior_trees PRIVATE ${nav2_behavior_tree_INCLUDE_DIRS})
  endif()
endif()

ament_package()