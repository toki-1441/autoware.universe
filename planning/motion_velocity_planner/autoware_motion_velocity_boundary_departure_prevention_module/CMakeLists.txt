cmake_minimum_required(VERSION 3.14)
project(autoware_motion_velocity_boundary_departure_prevention_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_motion_velocity_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vehicle_model test/test_vehicle_model.cpp)
  target_link_libraries(test_vehicle_model ${PROJECT_NAME})
  target_compile_definitions(test_vehicle_model PRIVATE
    MODEL_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/boundary_departure_prevention.param.yaml"
  )
endif()

ament_auto_package(INSTALL_TO_SHARE config)
