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

#include "../src/roundabout_lanelets.hpp"

#include <autoware/behavior_velocity_intersection_module/util.hpp>
#include <autoware/vehicle_info_utils/vehicle_model.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/primitives/CompoundPolygon.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <cstring>
#include <vector>

TEST(RoundaboutFootprintModel, AckermannMatchesLegacyAndSecondBodyIsUsed)
{
  using autoware::behavior_velocity_planner::InterpolatedPathInfo;
  using autoware::behavior_velocity_planner::RoundaboutLanelets;
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.39, 0.42, 2.74, 1.63, 1.0, 1.03, 0.1, 0.1, 2.5, 0.7);
  const auto model = autoware::vehicle_kinematics::create_vehicle_model(info);
  auto footprints = model->footprints(autoware::vehicle_kinematics::State{});
  const auto legacy = info.createFootprint();
  ASSERT_EQ(footprints.size(), 1U);
  ASSERT_EQ(footprints.front().outer().size(), legacy.size());
  for (size_t i = 0; i < legacy.size(); ++i) {
    for (size_t d = 0; d < 2; ++d) {
      const double a = footprints.front().outer()[i][d], e = legacy[i][d];
      EXPECT_EQ(std::memcmp(&a, &e, sizeof(double)), 0);
    }
  }
  InterpolatedPathInfo path;
  path.ds = 1.0;
  path.lane_id_interval = {0, 2};
  path.path.points.resize(3);
  for (size_t i = 0; i < 3; ++i) {
    path.path.points[i].point.pose.position.x = 10.0 * i;
    path.path.points[i].point.pose.orientation.w = 1.0;
  }
  lanelet::LineString3d left(
    lanelet::InvalId,
    {lanelet::Point3d{lanelet::InvalId, 9, 1}, lanelet::Point3d{lanelet::InvalId, 11, 1}});
  lanelet::LineString3d right(
    lanelet::InvalId,
    {lanelet::Point3d{lanelet::InvalId, 9, -1}, lanelet::Point3d{lanelet::InvalId, 11, -1}});
  const lanelet::Lanelet lane(lanelet::InvalId, left, right);
  const std::vector<lanelet::CompoundPolygon3d> areas{lane.polygon3d()};
  RoundaboutLanelets legacy_lanes;
  legacy_lanes.attention_non_preceding_ = {lane};
  legacy_lanes.attention_non_preceding_area_ = areas;
  auto model_lanes = legacy_lanes;
  legacy_lanes.update(path, legacy, 4.77, nullptr);
  model_lanes.update(path, footprints, 4.77, nullptr);
  ASSERT_TRUE(legacy_lanes.first_attention_lane());
  EXPECT_EQ(model_lanes.first_attention_lane(), legacy_lanes.first_attention_lane());
  const auto expected =
    autoware::behavior_velocity_planner::util::getFirstPointInsidePolygonsByFootprint(
      areas, path, legacy, 4.77);
  const auto actual =
    autoware::behavior_velocity_planner::util::getFirstPointInsidePolygonsByFootprint(
      areas, path, *model, 4.77);
  ASSERT_TRUE(expected);
  EXPECT_EQ(actual, expected);
  EXPECT_EQ(actual->first, 1U);
  auto second = footprints.front();
  for (auto & point : second.outer()) point.x() += 10.0;
  footprints.push_back(second);
  const auto multiple =
    autoware::behavior_velocity_planner::util::getFirstPointInsidePolygonsByFootprint(
      areas, path, footprints, 4.77);
  ASSERT_TRUE(multiple);
  EXPECT_EQ(multiple->first, 0U);
}
