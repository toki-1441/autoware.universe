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

#include <autoware/behavior_path_goal_planner_module/util.hpp>
#include <autoware/behavior_path_planner_common/utils/utils.hpp>
#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <gtest/gtest.h>

#include <cstring>
#include <vector>

TEST(GoalPlannerFootprintModel, AckermannPreservesPointsAndDistances)
{
  using autoware::behavior_path_planner::utils::checkCollisionBetweenFootprintAndObjects;
  using autoware::behavior_path_planner::utils::create_vehicle_footprints;
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.39, 0.42, 2.74, 1.63, 1.0, 1.03, 0.1, 0.1, 2.5, 0.7);
  const auto model = autoware::vehicle_kinematics::create_vehicle_model(info);
  geometry_msgs::msg::Pose pose;
  pose.position.x = 12.3;
  pose.position.y = -4.5;
  pose.orientation = autoware_utils::create_quaternion_from_yaw(0.7);
  const auto actual = create_vehicle_footprints(*model, pose);
  const auto legacy = create_vehicle_footprints(info, pose);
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
  autoware_perception_msgs::msg::PredictedObjects objects;
  autoware_perception_msgs::msg::PredictedObject object;
  object.kinematics.initial_pose_with_covariance.pose = pose;
  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 1.0;
  object.shape.dimensions.y = 1.0;
  objects.objects.push_back(object);
  const auto local = model->footprints(autoware::vehicle_kinematics::State{});
  EXPECT_TRUE(checkCollisionBetweenFootprintAndObjects(local, pose, objects, 0.1));
  EXPECT_EQ(
    checkCollisionBetweenFootprintAndObjects(local, pose, objects, 0.1),
    checkCollisionBetweenFootprintAndObjects(info.createFootprint(), pose, objects, 0.1));
}

TEST(GoalPlannerFootprintModel, AreasContainEveryBodyAndIntersectAnyBody)
{
  using autoware::behavior_path_planner::goal_planner_utils::isIntersectingAreas;
  using autoware::behavior_path_planner::goal_planner_utils::isWithinAreas;
  autoware_utils::Polygon2d inside, outside;
  inside.outer() = {{0, 0}, {0, 1}, {1, 1}, {1, 0}, {0, 0}};
  outside.outer() = {{10, 0}, {10, 1}, {11, 1}, {11, 0}, {10, 0}};
  const std::vector<lanelet::BasicPolygon2d> areas{{{-1, -1}, {-1, 2}, {2, 2}, {2, -1}, {-1, -1}}};
  EXPECT_TRUE(isWithinAreas(std::vector<autoware_utils::Polygon2d>{inside, inside}, areas));
  EXPECT_FALSE(isWithinAreas(std::vector<autoware_utils::Polygon2d>{inside, outside}, areas));
  EXPECT_TRUE(isIntersectingAreas(std::vector<autoware_utils::Polygon2d>{outside, inside}, areas));
  EXPECT_EQ(
    isWithinAreas(inside.outer(), areas),
    isWithinAreas(std::vector<autoware_utils::Polygon2d>{inside}, areas));
}
