// Copyright 2026 Autoware contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "../src/boundary_departure_prevention_module.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::motion_velocity_planner::experimental
{
struct BoundaryDepartureModelTestAccess
{
  static void compare(const BoundaryDeparturePreventionModule & module)
  {
    ASSERT_NE(module.vehicle_model_, nullptr);
    const vehicle_kinematics::AckermannParams params{2.74};
    for (const double curvature : {-0.2, -0.0, 0.0, 0.2}) {
      const auto legacy = vehicle_kinematics::steer_angle_from_curvature(params, curvature);
      const auto actual = module.vehicle_model_->steer_angle_from_curvature(curvature);
      EXPECT_EQ(std::memcmp(&legacy, &actual, sizeof(double)), 0);
    }
  }
};

TEST(VehicleModel, InitializationRetainsSelectedModelWithLegacyBits)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", MODEL_TEST_CONFIG});
    for (const auto * name :
         {"wheel_radius", "wheel_width", "wheel_tread", "front_overhang", "rear_overhang",
          "left_overhang", "right_overhang", "vehicle_height", "max_steer_angle"}) {
      options.append_parameter_override(name, 0.5);
    }
    options.append_parameter_override("wheel_base", 2.74);
    rclcpp::Node node("test_vehicle_model", options);
    BoundaryDeparturePreventionModule module;
    module.init(node, "boundary_departure_prevention");
    EXPECT_TRUE(node.has_parameter("vehicle_model_plugin"));
    BoundaryDepartureModelTestAccess::compare(module);
  }
  rclcpp::shutdown();
}
}  // namespace autoware::motion_velocity_planner::experimental
