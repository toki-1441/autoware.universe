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

#include "../src/mrm_road_border_stop_planner.hpp"

#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <autoware_utils_geometry/geometry.hpp>

#include <gtest/gtest.h>

#include <cstring>

TEST(RoadBorderFootprintModel, AckermannMatchesLegacyPointBits)
{
  using autoware::in_lane_mrm_planner::MrmRoadBorderStopPlanner;
  using autoware::in_lane_mrm_planner::Params;
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.39, 0.42, 2.74, 1.63, 1.0, 1.03, 0.1, 0.1, 2.5, 0.7);
  Params params;
  params.road_border_stop.lateral_margin = 0.23;
  params.road_border_stop.longitudinal_margin = 0.41;
  MrmRoadBorderStopPlanner legacy, selected;
  legacy.initialize(nullptr, info, params);
  selected.initialize(
    nullptr, info, params, autoware::vehicle_kinematics::create_vehicle_model(info));
  geometry_msgs::msg::Pose pose;
  pose.position.x = 12.3;
  pose.position.y = -4.5;
  pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(0.7);
  const auto actual = selected.create_footprints(pose);
  const auto compatibility = legacy.create_footprints(pose);
  const auto expected = info.createFootprint(0.23, 0.41, pose);
  ASSERT_EQ(actual.size(), 1U);
  ASSERT_EQ(compatibility.size(), 1U);
  ASSERT_EQ(actual.front().outer().size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    for (size_t d = 0; d < 2; ++d) {
      const double a = actual.front().outer()[i][d];
      const double b = compatibility.front().outer()[i][d];
      const double e = expected[i][d];
      EXPECT_EQ(std::memcmp(&a, &e, sizeof(double)), 0);
      EXPECT_EQ(std::memcmp(&a, &b, sizeof(double)), 0);
    }
  }
}
