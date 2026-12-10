cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_path_sampling_planner_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_path_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/sampling_planner_module.cpp
  src/manager.cpp
)

if(BUILD_TESTING)
  ament_auto_add_gtest(test_footprint_model test/test_footprint_model.cpp)
  target_link_libraries(test_footprint_model ${PROJECT_NAME})
endif()

ament_auto_package(INSTALL_TO_SHARE config)
