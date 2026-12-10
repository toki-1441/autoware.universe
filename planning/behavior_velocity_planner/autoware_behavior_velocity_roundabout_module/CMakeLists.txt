cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_velocity_roundabout_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_velocity_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/manager.cpp
  src/scene_roundabout.cpp
  src/roundabout_lanelets.cpp
  src/object_manager.cpp
  src/decision_result.cpp
  src/scene_roundabout_prepare_data.cpp
  src/debug.cpp
  src/scene_roundabout_collision.cpp
  src/experimental/manager.cpp
  src/experimental/scene_roundabout.cpp
  src/experimental/scene_roundabout_prepare_data.cpp
  src/experimental/scene_roundabout_collision.cpp
)
if(BUILD_TESTING)
  ament_auto_add_gtest(test_footprint_model model_test/test_footprint_model.cpp)
  target_link_libraries(test_footprint_model ${PROJECT_NAME})
endif()

ament_auto_package(INSTALL_TO_SHARE config)


install(PROGRAMS
  scripts/ttc.py
  DESTINATION lib/${PROJECT_NAME}
)
