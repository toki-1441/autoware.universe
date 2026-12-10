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

#include "autoware/trajectory_ranker/metrics/metrics_utils.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <memory>

namespace autoware::trajectory_ranker::metrics::utils
{
TEST(VehicleModel, SteeringCommandMatchesLegacyBits)
{
  constexpr float wheel_base = 2.74f;
  const autoware::vehicle_kinematics::AckermannModel model{
    autoware::vehicle_kinematics::AckermannParams{wheel_base}};
  auto points = std::make_shared<TrajectoryPoints>();
  for (int i = 0; i < 15; ++i) {
    TrajectoryPoint point;
    point.pose.position.x = i;
    point.pose.position.y = 0.03 * i * i;
    point.pose.orientation.w = 1.0;
    points->push_back(point);
  }
  Pose pose;
  pose.orientation.w = 1.0;
  const auto a = steer_command(points, pose, wheel_base);
  const auto b = steer_command(points, pose, model);
  EXPECT_EQ(std::memcmp(&a, &b, sizeof(float)), 0);
}
}  // namespace autoware::trajectory_ranker::metrics::utils
