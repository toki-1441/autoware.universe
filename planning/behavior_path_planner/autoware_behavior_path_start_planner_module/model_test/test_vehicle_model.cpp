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

#include "autoware/behavior_path_start_planner_module/clothoid_pull_out.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::behavior_path_planner
{
TEST(VehicleModel, ClothoidDistanceMatchesLegacyBits)
{
  const autoware::vehicle_kinematics::AckermannModel model{
    autoware::vehicle_kinematics::AckermannParams{2.74}};
  PathWithLaneId path;
  for (int i = 0; i < 100; ++i) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose.position.x = i;
    point.point.pose.orientation.w = 1.0;
    path.points.push_back(point);
  }
  Pose start;
  start.position.y = -2.0;
  start.orientation.w = 1.0;
  const auto a = calc_necessary_longitudinal_distance(10.0, 1.0, 2.74, 0.2, path, start);
  const auto b = calc_necessary_longitudinal_distance(10.0, 1.0, model, 0.2, path, start);
  EXPECT_EQ(std::memcmp(&a, &b, sizeof(double)), 0);
}
}  // namespace autoware::behavior_path_planner
