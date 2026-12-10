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

#include "autoware/control_performance_analysis/control_performance_analysis_core.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <memory>

namespace autoware::control_performance_analysis
{
TEST(VehicleModel, DrivingVariablesMatchLegacyBits)
{
  Params params{};
  params.wheelbase_ = 2.74;
  params.odom_interval_ = 10;
  ControlPerformanceAnalysisCore legacy(params);
  ControlPerformanceAnalysisCore selected(
    params, std::make_shared<autoware::vehicle_kinematics::AckermannModel>(
              autoware::vehicle_kinematics::AckermannParams{params.wheelbase_}));
  for (const double speed : {-10.0, 0.0, 10.0}) {
    SteeringReport steering;
    steering.steering_tire_angle = 0.3f;
    Odometry odometry;
    odometry.header.stamp.sec = static_cast<int>(speed + 11.0);
    odometry.twist.twist.linear.x = speed;
    for (auto * core : {&legacy, &selected}) {
      core->setSteeringStatus(steering);
      core->setOdomHistory(odometry);
    }
    EXPECT_EQ(legacy.calculateDrivingVars(), selected.calculateDrivingVars());
    const auto a = legacy.driving_status_vars.lateral_acceleration.data;
    const auto b = selected.driving_status_vars.lateral_acceleration.data;
    EXPECT_EQ(std::memcmp(&a, &b, sizeof(a)), 0);
  }
}
}  // namespace autoware::control_performance_analysis
