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

#include <autoware/planning_evaluator/obstacle_metrics_calculator.hpp>

#include <gtest/gtest.h>

#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>

TEST(PlanningEvaluatorFootprintModel, AckermannMatchesLegacyBits)
{
  using planning_diagnostics::EgoTrajectoryPoint;
  using planning_diagnostics::Metric;
  using planning_diagnostics::ObstacleMetricsCalculator;
  using planning_diagnostics::Pose;
  using planning_diagnostics::PredictedObject;
  using planning_diagnostics::PredictedObjects;
  using planning_diagnostics::Shape;
  using planning_diagnostics::Trajectory;
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.39, 0.42, 2.74, 1.63, 1.0, 1.03, 0.1, 0.1, 2.5, 0.7);
  const auto model = autoware::vehicle_kinematics::create_vehicle_model(info);
  for (const double yaw : {0.0, 0.7, -1.2}) {
    Pose pose;
    pose.position.x = 12.5;
    pose.position.y = -3.25;
    pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
    EgoTrajectoryPoint legacy(pose, 1.0, 0.0, 0.0);
    EgoTrajectoryPoint actual(pose, 1.0, 0.0, 0.0);
    legacy.setPolygon(info);
    actual.setPolygons(*model);
    autoware_utils::Polygon2d expected;
    expected.outer() = info.createFootprint(0.0, pose);
    boost::geometry::correct(expected);
    ASSERT_TRUE(actual.polygons);
    ASSERT_EQ(actual.polygons->size(), 1U);
    ASSERT_TRUE(legacy.polygon);
    for (const auto * polygon : {&*legacy.polygon, &actual.polygons->front()}) {
      ASSERT_EQ(polygon->outer().size(), expected.outer().size());
      for (size_t i = 0; i < expected.outer().size(); ++i) {
        for (size_t d = 0; d < 2; ++d) {
          const double a = polygon->outer()[i][d], e = expected.outer()[i][d];
          EXPECT_EQ(std::memcmp(&a, &e, sizeof(double)), 0);
        }
      }
    }
  }
}

namespace
{
class FixedFootprintModel : public autoware::vehicle_kinematics::VehicleModel
{
public:
  using State = autoware::vehicle_kinematics::State;
  using FootprintMargin = autoware::vehicle_kinematics::FootprintMargin;
  std::vector<autoware_utils::Polygon2d> bodies;
  double max_curvature() const override { throw std::logic_error("Unused in footprint tests"); }
  double min_turning_radius() const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  double curvature_from_steer_angle(double) const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  double steer_angle_from_curvature(double) const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  double turning_radius_from_steer_angle(double) const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  double steer_angle_from_turning_radius(double) const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  double yaw_rate_from_steer_angle(double, double) const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  double lateral_acceleration_from_steer_angle(double, double) const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  double steer_angle_from_lateral_acceleration(double, double) const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  State step(const State &, double, double, double) const override
  {
    throw std::logic_error("Unused in footprint tests");
  }
  std::vector<autoware_utils::Polygon2d> footprints(
    const State &, const FootprintMargin &) const override
  {
    return bodies;
  }
};
}  // namespace

TEST(PlanningEvaluatorFootprintModel, DetachedBodiesDoNotFillTheGap)
{
  using planning_diagnostics::EgoTrajectoryPoint;
  using planning_diagnostics::Metric;
  using planning_diagnostics::ObstacleMetricsCalculator;
  using planning_diagnostics::Pose;
  using planning_diagnostics::PredictedObject;
  using planning_diagnostics::PredictedObjects;
  using planning_diagnostics::Shape;
  using planning_diagnostics::Trajectory;
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.39, 0.42, 2.74, 1.63, 1.0, 1.03, 0.1, 0.1, 2.5, 0.7);
  auto model = std::make_shared<FixedFootprintModel>();
  autoware_utils::Polygon2d left, right;
  left.outer() = {{-1, 9}, {-1, 11}, {1, 11}, {1, 9}, {-1, 9}};
  right.outer() = {{-1, -11}, {-1, -9}, {1, -9}, {1, -11}, {-1, -11}};
  model->bodies = {left, right};
  const auto evaluate = [&](double obstacle_y) {
    ObstacleMetricsCalculator calculator;
    calculator.setVehicleInfo(info);
    calculator.setVehicleModel(model);
    calculator.setMetricNeed(Metric::obstacle_ttc, true);
    nav_msgs::msg::Odometry odometry;
    odometry.pose.pose.orientation.w = 1.0;
    odometry.twist.twist.linear.x = 1.0;
    calculator.setEgoPose(odometry);
    Trajectory trajectory;
    for (int i = 0; i <= 10; ++i) {
      autoware_planning_msgs::msg::TrajectoryPoint point;
      point.pose.position.x = i;
      point.pose.orientation.w = 1.0;
      point.longitudinal_velocity_mps = 1.0;
      trajectory.points.push_back(point);
    }
    calculator.setTrajectory(trajectory);
    PredictedObjects objects;
    PredictedObject object;
    object.kinematics.initial_pose_with_covariance.pose.position.x = 2.0;
    object.kinematics.initial_pose_with_covariance.pose.position.y = obstacle_y;
    object.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;
    object.shape.type = Shape::BOUNDING_BOX;
    object.shape.dimensions.x = 1.0;
    object.shape.dimensions.y = 1.0;
    object.shape.dimensions.z = 1.0;
    objects.objects.push_back(object);
    calculator.setPredictedObjects(objects);
    calculator.calculateMetrics();
    return calculator.getMetric(Metric::obstacle_ttc);
  };
  EXPECT_TRUE(evaluate(0.0).empty());
  EXPECT_FALSE(evaluate(10.0).empty());
  EXPECT_FALSE(evaluate(-10.0).empty());
}
