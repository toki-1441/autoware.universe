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

#include "../src/obstacle_stop_utils.hpp"

#include <autoware_utils/geometry/geometry.hpp>

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::in_lane_mrm_planner::obstacle_stop
{
TEST(VehicleModel, ExtensionMatchesLegacyBits)
{
  const autoware::vehicle_kinematics::AckermannModel model{
    autoware::vehicle_kinematics::AckermannParams{2.74}};
  TrajectoryPoints points;
  for (int i = 0; i < 12; ++i) {
    TrajectoryPoint point;
    point.pose.position.x = i;
    point.pose.position.y = 0.03 * i * i;
    point.pose.orientation = autoware_utils::create_quaternion_from_yaw(0.06 * i);
    points.push_back(point);
  }
  const auto a = extend_trajectory(points, 5.0, 2.74);
  const auto b = extend_trajectory(points, 5.0, model);
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); ++i) {
    const double ax = a[i].pose.position.x, bx = b[i].pose.position.x;
    const double ay = a[i].pose.position.y, by = b[i].pose.position.y;
    EXPECT_EQ(std::memcmp(&ax, &bx, sizeof(double)), 0);
    EXPECT_EQ(std::memcmp(&ay, &by, sizeof(double)), 0);
    EXPECT_EQ(a[i].pose.orientation, b[i].pose.orientation);
  }
}
}  // namespace autoware::in_lane_mrm_planner::obstacle_stop
