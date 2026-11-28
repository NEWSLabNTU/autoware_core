// Copyright 2026 Autoware Foundation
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

#include "autoware/ndt_scan_matcher/particle.hpp"

#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

using autoware::ndt_scan_matcher::Particle;
using autoware::ndt_scan_matcher::select_particle;

namespace
{
// A particle whose result lies at (x, y), with that NVTL
Particle at(const double x, const double y, const double score)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.w = 1.0;
  return Particle(pose, pose, score, 1);
}
}  // namespace

// At tolerance 0 the pick is the best NVTL, as upstream's max_element, even with
// another particle nearer the guess
TEST(SelectParticle, tolerance_zero_is_the_best_score)  // NOLINT
{
  const std::vector<Particle> particles{at(0.0, 0.0, 3.370), at(0.4, 0.0, 3.375)};
  EXPECT_EQ(select_particle(particles, 0.0, 0.0, 0.0), 1u);
}

// Within the tolerance of the best NVTL, the result nearest the guess
TEST(SelectParticle, within_tolerance_the_nearest_the_guess)  // NOLINT
{
  const std::vector<Particle> particles{
    at(0.4, 0.0, 3.375), at(0.05, 0.02, 3.368), at(0.2, -0.1, 3.372)};
  EXPECT_EQ(select_particle(particles, 0.0, 0.0, 0.01), 1u);
}

// A particle nearer the guess but further below the best than the tolerance is
// not picked
TEST(SelectParticle, outside_tolerance_not_picked)  // NOLINT
{
  const std::vector<Particle> particles{
    at(0.4, 0.0, 3.375), at(0.0, 0.0, 3.355), at(0.3, 0.0, 3.370)};
  EXPECT_EQ(select_particle(particles, 0.0, 0.0, 0.01), 2u);
}

// Equal distances go to the lower index, so the pick is deterministic
TEST(SelectParticle, equal_distance_lower_index)  // NOLINT
{
  const std::vector<Particle> particles{
    at(0.5, 0.0, 3.375), at(0.0, 0.1, 3.370), at(0.1, 0.0, 3.371)};
  EXPECT_EQ(select_particle(particles, 0.0, 0.0, 0.01), 1u);
}

// One particle is picked at any tolerance; none is an error
TEST(SelectParticle, one_particle_and_none)  // NOLINT
{
  const std::vector<Particle> one{at(1.0, 1.0, 0.5)};
  EXPECT_EQ(select_particle(one, 0.0, 0.0, 0.0), 0u);
  EXPECT_EQ(select_particle(one, 0.0, 0.0, 1.0), 0u);
  EXPECT_THROW(select_particle({}, 0.0, 0.0, 0.01), std::invalid_argument);
}
