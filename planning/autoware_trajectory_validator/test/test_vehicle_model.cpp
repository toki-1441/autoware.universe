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

#include "autoware/trajectory_validator/filters/safety/vehicle_constraint_filter.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::trajectory_validator::plugin::safety
{
TEST(VehicleModel, SteeringConstraintsMatchLegacyBits)
{
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.3, 0.2, 2.74, 1.6, 1.0, 1.0, 0.1, 0.1, 1.5, 0.6);
  const autoware::vehicle_kinematics::AckermannModel model{
    autoware::vehicle_kinematics::AckermannParams{info.wheel_base_m}};
  plugin::TrajectoryPoints points;
  for (int i = 0; i < 15; ++i) {
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.pose.position.x = i;
    point.pose.position.y = 0.03 * i * i;
    point.time_from_start.sec = i;
    points.push_back(point);
  }
  const auto a = is_steering_angle_ok(points, info, 0.01);
  const auto b = is_steering_angle_ok(points, model, 0.01);
  EXPECT_EQ(std::memcmp(&a.first, &b.first, sizeof(double)), 0);
  EXPECT_EQ(a.second, b.second);
  const auto c = is_steering_rate_ok(points, info, 0.001);
  const auto d = is_steering_rate_ok(points, model, 0.001);
  EXPECT_EQ(std::memcmp(&c.first, &d.first, sizeof(double)), 0);
  EXPECT_EQ(c.second, d.second);
}
}  // namespace autoware::trajectory_validator::plugin::safety
