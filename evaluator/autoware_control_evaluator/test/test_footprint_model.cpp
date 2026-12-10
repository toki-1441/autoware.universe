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

#include <autoware/control_evaluator/metrics/metrics_utils.hpp>
#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <gtest/gtest.h>

#include <cstring>
#include <vector>

TEST(ControlFootprintModel, AckermannPreservesPointsAndDistances)
{
  using control_diagnostics::metrics::utils::calc_distance_to_line;
  using control_diagnostics::metrics::utils::calc_distance_to_polygon;
  using control_diagnostics::metrics::utils::create_footprints;
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.39, 0.42, 2.74, 1.63, 1.0, 1.03, 0.1, 0.1, 2.5, 0.7);
  const auto model = autoware::vehicle_kinematics::create_vehicle_model(info);
  geometry_msgs::msg::Pose pose;
  pose.position.x = 12.3;
  pose.position.y = -4.5;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(0.7);
  const auto actual = create_footprints(*model, pose);
  const auto legacy = create_footprints(info, pose);
  const auto expected = info.createFootprint(0.0, pose);
  ASSERT_EQ(actual.size(), 1U);
  ASSERT_EQ(legacy.size(), 1U);
  ASSERT_EQ(actual.front().outer().size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    for (size_t d = 0; d < 2; ++d) {
      const double a = actual.front().outer()[i][d];
      const double b = legacy.front().outer()[i][d];
      const double e = expected[i][d];
      EXPECT_EQ(std::memcmp(&a, &e, sizeof(double)), 0);
      EXPECT_EQ(std::memcmp(&a, &b, sizeof(double)), 0);
    }
  }
  const autoware_utils::LineString2d line{{-10, 20}, {30, 20}};
  const double a = calc_distance_to_line(actual, line);
  const double e = calc_distance_to_line(expected, line);
  EXPECT_EQ(std::memcmp(&a, &e, sizeof(double)), 0);
}

TEST(ControlFootprintModel, DistanceUsesEveryBody)
{
  using control_diagnostics::metrics::utils::calc_distance_to_line;
  using control_diagnostics::metrics::utils::calc_distance_to_polygon;
  using control_diagnostics::metrics::utils::create_footprints;
  autoware_utils::Polygon2d far, near;
  far.outer() = {{0, 0}, {0, 1}, {1, 1}, {1, 0}, {0, 0}};
  near.outer() = {{0, 8}, {0, 9}, {1, 9}, {1, 8}, {0, 8}};
  const autoware_utils::LineString2d line{{-1, 10}, {2, 10}};
  EXPECT_DOUBLE_EQ(
    calc_distance_to_line(std::vector<autoware_utils::Polygon2d>{far, near}, line), 1.0);
  EXPECT_DOUBLE_EQ(
    calc_distance_to_line(std::vector<autoware_utils::Polygon2d>{near, far}, line), 1.0);
  EXPECT_DOUBLE_EQ(calc_distance_to_polygon({far, near}, near), 0.0);
}
