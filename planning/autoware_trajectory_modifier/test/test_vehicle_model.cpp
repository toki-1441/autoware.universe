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

#include "autoware/trajectory_modifier/trajectory_optimizer_plugins/trajectory_kinematic_feasibility_enforcer.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware::trajectory_modifier::plugin
{
struct KinematicFeasibilityTestAccess
{
  static void compare()
  {
    TrajectoryKinematicFeasibilityEnforcer enforcer;
    enforcer.vehicle_info_ =
      vehicle_info_utils::createVehicleInfo(0.3, 0.2, 2.74, 1.6, 1.0, 1.0, 0.1, 0.1, 1.5, 0.6);
    enforcer.feasibility_params_.max_yaw_rate_rad_s = 0.5;
    enforcer.feasibility_params_.time_step_s = 0.1;
    const vehicle_kinematics::AckermannModel model{vehicle_kinematics::AckermannParams{2.74}};
    TrajectoryPoints points;
    for (int i = 0; i < 12; ++i) {
      TrajectoryPoint point;
      point.pose.position.x = i + 1;
      point.pose.position.y = 0.03 * i * i;
      point.pose.orientation.w = 1.0;
      points.push_back(point);
    }
    auto selected = points;
    Odometry odometry;
    odometry.pose.pose.orientation.w = 1.0;
    odometry.twist.twist.linear.x = 5.0;
    enforcer.enforce_ackermann_yaw_rate_constraints(points, odometry);
    enforcer.enforce_ackermann_yaw_rate_constraints(selected, odometry, model);
    for (size_t i = 0; i < points.size(); ++i) {
      const double ax = points[i].pose.position.x, bx = selected[i].pose.position.x;
      const double ay = points[i].pose.position.y, by = selected[i].pose.position.y;
      EXPECT_EQ(std::memcmp(&ax, &bx, sizeof(double)), 0);
      EXPECT_EQ(std::memcmp(&ay, &by, sizeof(double)), 0);
      EXPECT_EQ(points[i].pose.orientation, selected[i].pose.orientation);
    }
  }
};
TEST(VehicleModel, FeasibilityMatchesLegacyBits)
{
  KinematicFeasibilityTestAccess::compare();
}
}  // namespace autoware::trajectory_modifier::plugin
