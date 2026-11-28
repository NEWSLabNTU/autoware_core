// Copyright 2015-2019 Autoware Foundation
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

#ifndef AUTOWARE__NDT_SCAN_MATCHER__PARTICLE_HPP_
#define AUTOWARE__NDT_SCAN_MATCHER__PARTICLE_HPP_

#include <geometry_msgs/msg/pose.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cstddef>
#include <string>
#include <vector>

namespace autoware::ndt_scan_matcher
{

struct Particle
{
  Particle(
    const geometry_msgs::msg::Pose & a_initial_pose, const geometry_msgs::msg::Pose & a_result_pose,
    const double a_score, const int a_iteration)
  : initial_pose(a_initial_pose), result_pose(a_result_pose), score(a_score), iteration(a_iteration)
  {
  }
  geometry_msgs::msg::Pose initial_pose;
  geometry_msgs::msg::Pose result_pose;
  double score;
  int iteration;
};

void push_debug_markers(
  visualization_msgs::msg::MarkerArray & marker_array, const builtin_interfaces::msg::Time & stamp,
  const std::string & map_frame_, const Particle & particle, const size_t i);

// The index of the align's winner. At tolerance 0, the best score (upstream's max_element: the
// first of equal bests). Above 0, among the particles whose score is at least the best minus
// the tolerance, the one whose result xy is nearest (guess_x, guess_y), the align's initial
// guess; equal distances go to the lower index. Throws std::invalid_argument when empty.
size_t select_particle(
  const std::vector<Particle> & particles, const double guess_x, const double guess_y,
  const double tolerance);

}  // namespace autoware::ndt_scan_matcher

#endif  // AUTOWARE__NDT_SCAN_MATCHER__PARTICLE_HPP_
