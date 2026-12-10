// Copyright 2025 TIER IV, Inc.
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

#include "autoware/control_evaluator/metrics/metrics_utils.hpp"

#include "autoware/motion_utils/trajectory/trajectory.hpp"

#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <boost/geometry.hpp>

#include <lanelet2_core/Forward.h>

#include <algorithm>
#include <cstddef>
#include <limits>
#include <vector>
namespace control_diagnostics
{
namespace metrics
{
namespace utils
{
using autoware::route_handler::RouteHandler;
using geometry_msgs::msg::Point;
using geometry_msgs::msg::Pose;

lanelet::ConstLanelets get_current_lanes(const RouteHandler & route_handler, const Pose & ego_pose)
{
  lanelet::ConstLanelet closest_route_lanelet;
  route_handler.getClosestLaneletWithinRoute(ego_pose, &closest_route_lanelet);
  const auto shoulder_lanelets = route_handler.getShoulderLaneletsAtPose(ego_pose);
  lanelet::ConstLanelets closest_lanelets{closest_route_lanelet};
  closest_lanelets.insert(
    closest_lanelets.end(), shoulder_lanelets.begin(), shoulder_lanelets.end());
  return closest_lanelets;
}

double calc_distance_to_line(
  const autoware_utils::LinearRing2d & vehicle_footprint, const autoware_utils::LineString2d & line)
{
  autoware_utils::Polygon2d polygon;
  polygon.outer() = vehicle_footprint;
  return calc_distance_to_line(std::vector<autoware_utils::Polygon2d>{polygon}, line);
}

std::vector<autoware_utils::Polygon2d> create_footprints(
  const autoware::vehicle_kinematics::VehicleModel & model, const Pose & pose)
{
  auto polygons = model.footprints(autoware::vehicle_kinematics::State{});
  const auto transform = autoware_utils::pose2transform(pose);
  for (auto & polygon : polygons) {
    polygon.outer() = autoware_utils::transform_vector(polygon.outer(), transform);
    for (auto & inner : polygon.inners()) {
      inner = autoware_utils::transform_vector(inner, transform);
    }
    boost::geometry::correct(polygon);
  }
  return polygons;
}

std::vector<autoware_utils::Polygon2d> create_footprints(
  const autoware::vehicle_info_utils::VehicleInfo & info, const Pose & pose)
{
  return create_footprints(*autoware::vehicle_kinematics::create_vehicle_model(info), pose);
}

double calc_distance_to_line(
  const std::vector<autoware_utils::Polygon2d> & footprints,
  const autoware_utils::LineString2d & line)
{
  double distance = std::numeric_limits<double>::max();
  for (const auto & footprint : footprints) {
    distance = std::min(distance, boost::geometry::distance(footprint, line));
  }
  return distance;
}

double calc_distance_to_polygon(
  const std::vector<autoware_utils::Polygon2d> & footprints,
  const autoware_utils::Polygon2d & polygon)
{
  double distance = std::numeric_limits<double>::max();
  for (const auto & footprint : footprints) {
    distance = std::min(distance, boost::geometry::distance(footprint, polygon));
  }
  return distance;
}

bool is_point_left_of_line(const Point & point, const std::vector<Point> & line)
{
  const size_t closest_idx = autoware::motion_utils::findNearestSegmentIndex(line, point);
  const auto & p1 = line[closest_idx];
  const auto & p2 = line[closest_idx + 1];
  return ((p2.x - p1.x) * (point.y - p1.y) - (p2.y - p1.y) * (point.x - p1.x)) > 0;
}

}  // namespace utils
}  // namespace metrics
}  // namespace control_diagnostics
