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

#include "../src/common/control_command_filter.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <memory>

namespace autoware::control_command_gate
{
TEST(VehicleModel, LateralLimitsMatchLegacyBits)
{
  VehicleCmdFilterParam p{};
  p.wheel_base = 2.74;
  p.reference_speed_points = {0.0};
  p.lon_acc_lim_for_lon_vel = {2.0};
  p.lon_jerk_lim_for_lon_acc = {2.0};
  p.lat_acc_lim_for_steer_cmd = {0.5};
  p.lat_jerk_lim_for_steer_cmd = {0.5};
  p.steer_cmd_lim = {1.0};
  p.steer_rate_lim_for_steer_cmd = {1.0};
  p.steer_cmd_diff_lim_from_current_steer = {1.0};
  p.lat_jerk_lim_for_steer_rate = 0.5;
  VehicleCmdFilter legacy;
  VehicleCmdFilter selected;
  legacy.setParam(p);
  selected.setParam(p);
  selected.setVehicleModel(
    std::make_shared<autoware::vehicle_kinematics::AckermannModel>(
      autoware::vehicle_kinematics::AckermannParams{p.wheel_base}));
  for (const double speed : {-10.0, -0.01, 0.0, 0.01, 10.0}) {
    legacy.setCurrentSpeed(speed);
    selected.setCurrentSpeed(speed);
    for (const float steer : {-0.5f, -0.0f, 0.0f, 0.5f}) {
      Control a;
      a.longitudinal.velocity = speed;
      a.lateral.steering_tire_angle = steer;
      auto b = a;
      legacy.limitLateralWithLatAcc(0.1, a);
      selected.limitLateralWithLatAcc(0.1, b);
      EXPECT_EQ(
        std::memcmp(&a.lateral.steering_tire_angle, &b.lateral.steering_tire_angle, sizeof(float)),
        0);
      legacy.limitLateralWithLatJerk(0.1, a);
      selected.limitLateralWithLatJerk(0.1, b);
      EXPECT_EQ(
        std::memcmp(&a.lateral.steering_tire_angle, &b.lateral.steering_tire_angle, sizeof(float)),
        0);
    }
  }
}
}  // namespace autoware::control_command_gate
