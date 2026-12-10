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

#include "autoware/mpc_lateral_controller/mpc_utils.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::motion::control::mpc_lateral_controller
{
TEST(VehicleModel, TrajectorySteeringMatchesLegacyBits)
{
  MPCTrajectory input;
  for (int i = 0; i < 8; ++i) {
    input.push_back(i, 0.1 * i, 0.0, 0.1, 5.0, 0.01 * i, -0.01 * i, i);
  }
  const autoware::vehicle_kinematics::AckermannModel model{
    autoware::vehicle_kinematics::AckermannParams{2.74}};
  const auto a = MPCUtils::convertToAutowareTrajectory(input, 2.74);
  const auto b = MPCUtils::convertToAutowareTrajectory(input, model);
  ASSERT_EQ(a.points.size(), b.points.size());
  for (size_t i = 0; i < a.points.size(); ++i) {
    EXPECT_EQ(
      std::memcmp(
        &a.points[i].front_wheel_angle_rad, &b.points[i].front_wheel_angle_rad, sizeof(float)),
      0);
  }
  const auto no_steering = MPCUtils::convertToAutowareTrajectory(input);
  for (const auto & point : no_steering.points) {
    EXPECT_EQ(point.front_wheel_angle_rad, 0.0f);
  }
}
}  // namespace autoware::motion::control::mpc_lateral_controller
