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

#ifndef AUTOWARE__BEHAVIOR_PATH_PLANNER_COMMON__UTILS__VEHICLE_FOOTPRINTS_HPP_
#define AUTOWARE__BEHAVIOR_PATH_PLANNER_COMMON__UTILS__VEHICLE_FOOTPRINTS_HPP_

#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <vector>

namespace autoware::behavior_path_planner::utils
{
inline std::vector<autoware_utils::Polygon2d> transform_footprints(
  std::vector<autoware_utils::Polygon2d> footprints, const geometry_msgs::msg::Pose & pose)
{
  const auto transform = autoware_utils::pose2transform(pose);
  for (auto & polygon : footprints) {
    polygon.outer() = autoware_utils::transform_vector(polygon.outer(), transform);
    for (auto & inner : polygon.inners()) {
      inner = autoware_utils::transform_vector(inner, transform);
    }
  }
  return footprints;
}

inline std::vector<autoware_utils::Polygon2d> create_vehicle_footprints(
  const vehicle_kinematics::VehicleModel & model, const geometry_msgs::msg::Pose & pose,
  const vehicle_kinematics::FootprintMargin & margin = {})
{
  return transform_footprints(model.footprints(vehicle_kinematics::State{}, margin), pose);
}

inline std::vector<autoware_utils::Polygon2d> create_vehicle_footprints(
  const vehicle_info_utils::VehicleInfo & info, const geometry_msgs::msg::Pose & pose,
  const vehicle_kinematics::FootprintMargin & margin = {})
{
  return create_vehicle_footprints(*vehicle_kinematics::create_vehicle_model(info), pose, margin);
}
}  // namespace autoware::behavior_path_planner::utils

#endif  // AUTOWARE__BEHAVIOR_PATH_PLANNER_COMMON__UTILS__VEHICLE_FOOTPRINTS_HPP_
