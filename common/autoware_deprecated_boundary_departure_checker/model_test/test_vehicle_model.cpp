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

#include "autoware/deprecated/boundary_departure_checker/footprint_generator/steering.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::boundary_departure_checker
{
TEST(VehicleModel, SteeringPredictionMatchesLegacyBits)
{
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.3, 0.2, 2.74, 1.6, 1.0, 1.0, 0.1, 0.1, 1.5, 0.6);
  const autoware::vehicle_kinematics::AckermannModel model{
    autoware::vehicle_kinematics::AckermannParams{info.wheel_base_m}};
  Param params;
  SteeringConfig config;
  config.factor = 1.2;
  config.steering_rate_velocities_mps = {0.0, 20.0};
  config.steering_rate_limits_rps = {0.5, 0.5};
  params.abnormality_configs[FootprintType::STEERING_ACCELERATED] = config;
  TrajectoryPoints points;
  for (int i = 0; i < 8; ++i) {
    TrajectoryPoint point;
    point.pose.position.x = i;
    point.pose.orientation.w = 1.0;
    point.front_wheel_angle_rad = 0.03f * i;
    point.longitudinal_velocity_mps = 5.0f;
    point.time_from_start.sec = i;
    points.push_back(point);
  }
  SteeringFootprintGenerator generator(FootprintType::STEERING_ACCELERATED);
  const auto a = generator.generate(points, info, params, {});
  const auto b = generator.generate(points, info, params, {}, model);
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); ++i) {
    ASSERT_EQ(a[i].size(), b[i].size());
    for (size_t j = 0; j < a[i].size(); ++j) {
      const double ax = a[i][j].x(), bx = b[i][j].x(), ay = a[i][j].y(), by = b[i][j].y();
      EXPECT_EQ(std::memcmp(&ax, &bx, sizeof(double)), 0);
      EXPECT_EQ(std::memcmp(&ay, &by, sizeof(double)), 0);
    }
  }
}
}  // namespace autoware::boundary_departure_checker
