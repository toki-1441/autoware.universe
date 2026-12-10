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

#include <autoware/vehicle_info_utils/vehicle_model.hpp>
#include <autoware_sampler_common/constraints/footprint.hpp>

#include <gtest/gtest.h>

#include <cstring>
#include <vector>

TEST(SamplerFootprintModel, AckermannPreservesPointBits)
{
  using autoware::sampler_common::Constraints;
  using autoware::sampler_common::Path;
  const auto info = autoware::vehicle_info_utils::createVehicleInfo(
    0.39, 0.42, 2.74, 1.63, 1.0, 1.03, 0.1, 0.1, 2.5, 0.7);
  const auto model = autoware::vehicle_kinematics::create_vehicle_model(info);
  Path path;
  path.points = {{0, 0}, {12.3, -4.5}, {-1.0, 2.0}};
  path.yaws = {0.0, 0.7, -1.2};
  for (const double margin : {0.0, 0.25}) {
    Constraints legacy, selected;
    legacy.ego_footprint = info.createFootprint(margin);
    selected.ego_footprints =
      model->footprints(autoware::vehicle_kinematics::State{}, {margin, margin});
    const auto expected = autoware::sampler_common::constraints::buildFootprintPoints(path, legacy);
    const auto actual = autoware::sampler_common::constraints::buildFootprintPoints(path, selected);
    const auto direct =
      autoware::sampler_common::constraints::buildFootprintPoints(path, *model, {margin, margin});
    ASSERT_EQ(actual.size(), expected.size());
    ASSERT_EQ(direct.size(), expected.size());
    for (size_t i = 0; i < expected.size(); ++i) {
      for (size_t d = 0; d < 2; ++d) {
        const double a = actual[i][d], b = direct[i][d], e = expected[i][d];
        EXPECT_EQ(std::memcmp(&a, &e, sizeof(double)), 0);
        EXPECT_EQ(std::memcmp(&b, &e, sizeof(double)), 0);
      }
    }
    const auto & local = selected.ego_footprints->front().outer();
    ASSERT_EQ(local.size(), legacy.ego_footprint.size());
    for (size_t i = 0; i < local.size(); ++i) {
      for (size_t d = 0; d < 2; ++d) {
        const double a = local[i][d], e = legacy.ego_footprint[i][d];
        EXPECT_EQ(std::memcmp(&a, &e, sizeof(double)), 0);
      }
    }
  }
}

TEST(SamplerFootprintModel, EveryBodyContributesPoints)
{
  using autoware::sampler_common::Constraints;
  using autoware::sampler_common::Path;
  Path path;
  path.points = {{0, 0}};
  path.yaws = {0.0};
  using autoware::sampler_common::Polygon2d;
  Polygon2d first, second;
  first.outer() = {{0, 0}, {0, 1}, {1, 0}, {0, 0}};
  second.outer() = {{10, 0}, {10, 1}, {11, 0}, {10, 0}};
  const auto result = autoware::sampler_common::constraints::buildFootprintPoints(
    path, std::vector<Polygon2d>{first, second});
  ASSERT_EQ(result.size(), 8U);
  EXPECT_DOUBLE_EQ(result[4].x(), 10.0);
}
