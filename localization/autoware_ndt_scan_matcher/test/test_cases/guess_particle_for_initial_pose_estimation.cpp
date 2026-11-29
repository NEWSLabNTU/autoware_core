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

#ifndef TEST_CASES__GUESS_PARTICLE_FOR_INITIAL_POSE_ESTIMATION_HPP_
#define TEST_CASES__GUESS_PARTICLE_FOR_INITIAL_POSE_ESTIMATION_HPP_

#include "../test_fixture.hpp"

#include <rclcpp/rclcpp.hpp>

#include <visualization_msgs/msg/marker_array.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

// With initial_pose_estimation.nvtl_tie_break_tolerance above 0, the align also scores one
// particle started exactly at the initial pose (scensim issue 195: on a flat NVTL top the
// sampled particles need not include a result near the guess); at 0 it does not, as upstream.
class TestNDTGuessParticle : public TestNDTScanMatcher
{
public:
  explicit TestNDTGuessParticle(const double tolerance = 0.02) : tolerance_(tolerance) {}

protected:
  void add_parameter_overrides(rclcpp::NodeOptions & node_options) override
  {
    node_options.parameter_overrides().emplace_back(
      "initial_pose_estimation.nvtl_tie_break_tolerance", tolerance_);
  }
  double tolerance_;
};

class TestNDTNoGuessParticle : public TestNDTGuessParticle
{
public:
  TestNDTNoGuessParticle() : TestNDTGuessParticle(0.0) {}
};

namespace
{
// The initial poses of one align's particles, from its Monte Carlo markers
std::vector<std::pair<double, double>> align_initial_xy(
  const std::shared_ptr<rclcpp::Node> & node, const std::shared_ptr<rclcpp::Node> & pcd_loader,
  const std::function<void()> & align)
{
  std::mutex mutex;
  std::vector<std::pair<double, double>> xy;
  auto listener = std::make_shared<rclcpp::Node>("initial_pose_marker_listener");
  auto sub = listener->create_subscription<visualization_msgs::msg::MarkerArray>(
    "/monte_carlo_initial_pose_marker", rclcpp::QoS(100),
    [&](const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
      const std::lock_guard<std::mutex> lock(mutex);
      for (const auto & marker : msg->markers) {
        if (marker.ns == "initial_pose_transform_probability_color_marker") {
          xy.emplace_back(marker.pose.position.x, marker.pose.position.y);
        }
      }
    });
  // One executor for all three nodes, cancelled at the end, so a second test in this binary
  // still has its rclcpp context
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(listener);
  exec.add_node(pcd_loader);
  std::thread t1([&]() { exec.spin(); });
  align();
  std::this_thread::sleep_for(std::chrono::seconds(1));  // the last markers' delivery
  exec.cancel();
  t1.join();
  const std::lock_guard<std::mutex> lock(mutex);
  return xy;
}

bool has_particle_at(const std::vector<std::pair<double, double>> & xy, double x, double y)
{
  for (const auto & [px, py] : xy) {
    if (std::abs(px - x) < 1e-6 && std::abs(py - y) < 1e-6) {
      return true;
    }
  }
  return false;
}
}  // namespace

TEST_F(TestNDTGuessParticle, the_initial_pose_is_one_of_the_particles)  // NOLINT
{
  geometry_msgs::msg::Pose result;
  const auto xy = align_initial_xy(node_, pcd_loader_, [&]() {
    EXPECT_TRUE(trigger_node_client_->send_trigger_node(true));
    sensor_pcd_publisher_->publish_pcd(make_default_sensor_pcd());
    result = initialpose_client_->send_initialpose(make_pose(100.0, 100.0)).pose.pose;
  });
  ASSERT_GE(xy.size(), 90U);
  EXPECT_TRUE(has_particle_at(xy, 100.0, 100.0));
  EXPECT_NEAR(result.position.x, 100.0, 2.0);
  EXPECT_NEAR(result.position.y, 100.0, 2.0);
}

TEST_F(TestNDTNoGuessParticle, at_tolerance_zero_no_particle_starts_at_the_initial_pose)  // NOLINT
{
  const auto xy = align_initial_xy(node_, pcd_loader_, [&]() {
    EXPECT_TRUE(trigger_node_client_->send_trigger_node(true));
    sensor_pcd_publisher_->publish_pcd(make_default_sensor_pcd());
    initialpose_client_->send_initialpose(make_pose(100.0, 100.0));
  });
  ASSERT_GE(xy.size(), 90U);
  EXPECT_FALSE(has_particle_at(xy, 100.0, 100.0));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

#endif  // TEST_CASES__GUESS_PARTICLE_FOR_INITIAL_POSE_ESTIMATION_HPP_
