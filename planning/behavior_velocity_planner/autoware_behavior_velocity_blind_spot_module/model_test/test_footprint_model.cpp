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

#include "../src/experimental/time_to_collision.hpp"

#include <autoware/behavior_velocity_blind_spot_module/time_to_collision.hpp>
#include <autoware/vehicle_info_utils/vehicle_model.hpp>

#include <gtest/gtest.h>

#include <cstring>
#include <vector>

TEST(BlindSpotFootprintModel, AckermannMatchesLegacyAndSecondBodyIsUsed)
{
  using autoware::behavior_velocity_planner::FuturePosition;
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
  std::vector<FuturePosition> positions;
  std::vector<autoware::behavior_velocity_planner::experimental::FuturePose> poses;
  for (int i = 0; i <= 15; ++i) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose.position.x = i;
    point.point.pose.orientation.w = 1.0;
    positions.push_back({point, static_cast<double>(i)});
    poses.push_back({point.point.pose, static_cast<double>(i)});
  }
  const lanelet::LineString3d entry(
    lanelet::InvalId,
    {lanelet::Point3d{lanelet::InvalId, 3, -5}, lanelet::Point3d{lanelet::InvalId, 3, 5}});
  const lanelet::LineString3d exit(
    lanelet::InvalId,
    {lanelet::Point3d{lanelet::InvalId, 9, -5}, lanelet::Point3d{lanelet::InvalId, 9, 5}});
  const auto expected = compute_time_interval_for_passing_line(positions, legacy, entry, exit);
  const auto actual = compute_time_interval_for_passing_line(positions, footprints, entry, exit);
  ASSERT_TRUE(expected);
  EXPECT_EQ(actual, expected);
  const auto experimental_expected =
    autoware::behavior_velocity_planner::experimental::compute_passage_time_interval(
      poses, legacy, entry, exit);
  const auto experimental_actual =
    autoware::behavior_velocity_planner::experimental::compute_passage_time_interval(
      poses, footprints, entry, exit);
  ASSERT_TRUE(experimental_expected);
  ASSERT_TRUE(experimental_actual);
  EXPECT_EQ(experimental_actual->start, experimental_expected->start);
  EXPECT_EQ(experimental_actual->end, experimental_expected->end);
  auto second = footprints.front();
  for (auto & point : second.outer()) point.x() -= 5.0;
  footprints.push_back(second);
  const auto multiple = compute_time_interval_for_passing_line(positions, footprints, entry, exit);
  ASSERT_TRUE(multiple);
  EXPECT_GT(multiple->second, expected->second);
  const auto experimental_multiple =
    autoware::behavior_velocity_planner::experimental::compute_passage_time_interval(
      poses, footprints, entry, exit);
  ASSERT_TRUE(experimental_multiple);
  EXPECT_EQ(experimental_multiple->end, multiple->second);
}
