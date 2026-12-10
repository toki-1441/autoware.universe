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

#ifndef AUTOWARE__BEHAVIOR_VELOCITY_BLIND_SPOT_MODULE__FOOTPRINTS_HPP_
#define AUTOWARE__BEHAVIOR_VELOCITY_BLIND_SPOT_MODULE__FOOTPRINTS_HPP_

#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <boost/geometry/algorithms/intersects.hpp>

#include <lanelet2_core/primitives/LineString.h>

#include <algorithm>
#include <vector>

namespace autoware::behavior_velocity_planner
{
inline bool footprints_intersect_line(
  const std::vector<autoware_utils::Polygon2d> & footprints, const geometry_msgs::msg::Pose & pose,
  const lanelet::BasicLineString2d & line)
{
  const auto transform = autoware_utils::pose2transform(pose);
  return std::any_of(footprints.begin(), footprints.end(), [&](const auto & local) {
    auto polygon = local;
    polygon.outer() = autoware_utils::transform_vector(local.outer(), transform);
    for (auto & inner : polygon.inners()) {
      inner = autoware_utils::transform_vector(inner, transform);
    }
    return boost::geometry::intersects(polygon, line);
  });
}
}  // namespace autoware::behavior_velocity_planner
#endif  // AUTOWARE__BEHAVIOR_VELOCITY_BLIND_SPOT_MODULE__FOOTPRINTS_HPP_
