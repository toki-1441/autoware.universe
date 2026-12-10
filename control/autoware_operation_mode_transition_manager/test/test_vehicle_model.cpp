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

#include "../src/state.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::operation_mode_transition_manager
{
struct AutonomousModeTestAccess
{
  static void compare(AutonomousMode & mode)
  {
    const vehicle_kinematics::AckermannModel model{vehicle_kinematics::AckermannParams{2.74}};
    for (const double speed : {-10.0, 0.0, 10.0}) {
      Odometry odometry;
      odometry.twist.twist.linear.x = speed;
      odometry.twist.twist.angular.z = 0.2;
      Control command;
      command.lateral.steering_tire_angle = 0.3f;
      const auto legacy = mode.hasDangerLateralAcceleration(odometry, command);
      const auto before = mode.getDebugInfo();
      const auto actual = mode.hasDangerLateralAcceleration(model, odometry, command);
      const auto after = mode.getDebugInfo();
      EXPECT_EQ(legacy, actual);
      EXPECT_EQ(
        std::memcmp(
          &before.lateral_acceleration_deviation, &after.lateral_acceleration_deviation,
          sizeof(before.lateral_acceleration_deviation)),
        0);
    }
  }
};
TEST(VehicleModel, LateralAccelerationMatchesLegacyBits)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    for (const auto * name :
         {"wheel_radius", "wheel_width", "wheel_tread", "front_overhang", "rear_overhang",
          "left_overhang", "right_overhang", "vehicle_height", "max_steer_angle"}) {
      options.append_parameter_override(name, 0.5);
    }
    options.append_parameter_override("wheel_base", 2.74);
    options.append_parameter_override("check_engage_condition", true);
    options.append_parameter_override("enable_engage_on_driving", true);
    options.append_parameter_override(
      "engage_acceptable_limits.allow_autonomous_in_stopped", false);
    for (const auto * name :
         {"nearest_dist_deviation_threshold", "nearest_yaw_deviation_threshold",
          "engage_acceptable_limits.dist_threshold",
          "engage_acceptable_limits.speed_upper_threshold",
          "engage_acceptable_limits.speed_lower_threshold",
          "engage_acceptable_limits.yaw_threshold", "engage_acceptable_limits.acc_threshold",
          "engage_acceptable_limits.lateral_acc_threshold",
          "engage_acceptable_limits.lateral_acc_diff_threshold", "stable_check.dist_threshold",
          "stable_check.speed_upper_threshold", "stable_check.speed_lower_threshold",
          "stable_check.yaw_threshold"}) {
      options.append_parameter_override(name, 1.0);
    }
    rclcpp::Node node("test_vehicle_model", options);
    node.declare_parameter("stable_check.duration", 0.1);
    AutonomousMode mode(&node);
    AutonomousModeTestAccess::compare(mode);
  }
  rclcpp::shutdown();
}
}  // namespace autoware::operation_mode_transition_manager
