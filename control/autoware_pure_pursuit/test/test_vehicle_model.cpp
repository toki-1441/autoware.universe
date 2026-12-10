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

#include "autoware/pure_pursuit/util/planning_utils.hpp"

#include <gtest/gtest.h>

#include <cstring>

namespace autoware
{
TEST(VehicleModel, SteeringMatchesLegacyBits)
{
  const vehicle_kinematics::AckermannModel model{vehicle_kinematics::AckermannParams{2.74}};
  for (const double curvature : {-1.0, -0.1, -0.0, 0.0, 0.1, 1.0}) {
    const auto legacy =
      pure_pursuit::planning_utils::convertCurvatureToSteeringAngle(2.74, curvature);
    const auto actual =
      pure_pursuit::planning_utils::convertCurvatureToSteeringAngle(model, curvature);
    EXPECT_EQ(std::memcmp(&legacy, &actual, sizeof(double)), 0);
  }
}
}  // namespace autoware
