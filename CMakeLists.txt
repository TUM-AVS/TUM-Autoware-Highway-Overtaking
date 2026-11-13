cmake_minimum_required(VERSION 3.14)
project(tum_highway_overtaking)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/parameters.cpp
  src/utils.cpp
  src/decider.cpp
  src/highway_lane_change_node.cpp
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "tum::highway_overtaking::HighwayLaneChangeNode"
  EXECUTABLE ${PROJECT_NAME}_node
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_maneuver_recovery test/test_maneuver_recovery.cpp)
  target_link_libraries(test_maneuver_recovery ${PROJECT_NAME})
  target_compile_definitions(test_maneuver_recovery PRIVATE
    TEST_PARAM_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/highway_lane_change.param.yaml")
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
