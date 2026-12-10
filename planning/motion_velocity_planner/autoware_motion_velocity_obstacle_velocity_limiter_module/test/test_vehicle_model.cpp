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

#include "../src/forward_projection.hpp"
#include "../src/trajectory_preprocessing.hpp"

#include <autoware_utils/geometry/geometry.hpp>

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::motion_velocity_planner::obstacle_velocity_limiter
{
TEST(VehicleModel, ProjectionAndSteeringMatchLegacyBits)
{
  ProjectionParameters params;
  params.wheel_base = 2.74;
  params.duration = 3.0;
  params.points_per_projection = 8;
  params.velocity = 5.0;
  params.heading = 0.2;
  params.extra_length = 1.0;
  const autoware::vehicle_kinematics::AckermannModel model{
    autoware::vehicle_kinematics::AckermannParams{params.wheel_base}};
  geometry_msgs::msg::Point origin;
  const auto a = bicycleProjectionLine(origin, params, 0.3);
  const auto b = bicycleProjectionLine(origin, params, 0.3, model);
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); ++i) {
    const double ax = a[i].x(), bx = b[i].x(), ay = a[i].y(), by = b[i].y();
    EXPECT_EQ(std::memcmp(&ax, &bx, sizeof(double)), 0);
    EXPECT_EQ(std::memcmp(&ay, &by, sizeof(double)), 0);
  }
  TrajectoryPoints points;
  for (int i = 0; i < 8; ++i) {
    TrajectoryPoint point;
    point.pose.position.x = i;
    point.pose.orientation = autoware_utils::create_quaternion_from_yaw(0.02 * i);
    points.push_back(point);
  }
  auto selected = points;
  calculateSteeringAngles(points, params.wheel_base);
  calculateSteeringAngles(selected, model);
  for (size_t i = 0; i < points.size(); ++i) {
    EXPECT_EQ(
      std::memcmp(
        &points[i].front_wheel_angle_rad, &selected[i].front_wheel_angle_rad, sizeof(float)),
      0);
  }
}
}  // namespace autoware::motion_velocity_planner::obstacle_velocity_limiter
