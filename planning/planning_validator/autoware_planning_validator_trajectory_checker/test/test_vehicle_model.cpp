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

#include "autoware/planning_validator_trajectory_checker/utils.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::planning_validator::trajectory_checker_utils
{
TEST(VehicleModel, SteeringChecksMatchLegacyBits)
{
  const autoware::vehicle_kinematics::AckermannModel model{
    autoware::vehicle_kinematics::AckermannParams{2.74}};
  Trajectory trajectory;
  for (int i = 0; i < 12; ++i) {
    TrajectoryPoint point;
    point.pose.position.x = i;
    point.pose.position.y = 0.03 * i * i;
    point.longitudinal_velocity_mps = 5.0f;
    trajectory.points.push_back(point);
  }
  const auto a = calcMaxSteeringAngles(trajectory, 2.74);
  const auto b = calcMaxSteeringAngles(trajectory, model);
  EXPECT_EQ(std::memcmp(&a.first, &b.first, sizeof(double)), 0);
  EXPECT_EQ(a.second, b.second);
  const auto c = calcMaxSteeringRates(trajectory, 2.74);
  const auto d = calcMaxSteeringRates(trajectory, model);
  EXPECT_EQ(std::memcmp(&c.first, &d.first, sizeof(double)), 0);
  EXPECT_EQ(c.second, d.second);
}
}  // namespace autoware::planning_validator::trajectory_checker_utils
