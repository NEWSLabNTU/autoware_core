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

#ifndef TEST_CASES__YAW_PRIOR_FOR_INITIAL_POSE_ESTIMATION_HPP_
#define TEST_CASES__YAW_PRIOR_FOR_INITIAL_POSE_ESTIMATION_HPP_

#include "../test_fixture.hpp"

#include <rclcpp/rclcpp.hpp>

#include <visualization_msgs/msg/marker_array.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// With initial_pose_estimation.yaw_prior_variance_threshold set, a guess whose yaw variance is
// below it has its particles' yaw drawn around the guess's yaw; a guess above it keeps the
// uniform draw over the circle.
class TestNDTYawPrior : public TestNDTScanMatcher
{
protected:
  void add_parameter_overrides(rclcpp::NodeOptions & node_options) override
  {
    node_options.parameter_overrides().emplace_back(
      "initial_pose_estimation.yaw_prior_variance_threshold", 0.01);
  }
};

namespace
{
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

TEST_F(TestNDTYawPrior, yaw_prior_for_initial_pose_estimation)  // NOLINT
{
  //---------//
  // Arrange //
  //---------//
  std::mutex mutex;
  std::vector<double> initial_yaws;
  auto listener = std::make_shared<rclcpp::Node>("initial_pose_marker_listener");
  auto sub = listener->create_subscription<visualization_msgs::msg::MarkerArray>(
    "/monte_carlo_initial_pose_marker", rclcpp::QoS(100),
    [&](const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
      const std::lock_guard<std::mutex> lock(mutex);
      for (const auto & marker : msg->markers) {
        if (marker.ns == "initial_pose_transform_probability_color_marker") {
          initial_yaws.push_back(yaw_of(marker.pose.orientation));
        }
      }
    });
  std::thread t1([&]() {
    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node_);
    exec.add_node(listener);
    exec.spin();
  });
  std::thread t2([&]() { rclcpp::spin(pcd_loader_); });

  EXPECT_TRUE(trigger_node_client_->send_trigger_node(true));
  const sensor_msgs::msg::PointCloud2 input_cloud = make_default_sensor_pcd();
  sensor_pcd_publisher_->publish_pcd(input_cloud);

  const auto align = [&](const double yaw_variance) {
    {
      const std::lock_guard<std::mutex> lock(mutex);
      initial_yaws.clear();
    }
    geometry_msgs::msg::PoseWithCovarianceStamped guess = make_pose(100.0, 100.0);
    guess.pose.covariance[35] = yaw_variance;
    const geometry_msgs::msg::Pose result =
      initialpose_client_->send_initialpose(guess).pose.pose;
    std::this_thread::sleep_for(std::chrono::seconds(1));  // the last markers' delivery
    const std::lock_guard<std::mutex> lock(mutex);
    return std::make_pair(result, initial_yaws);
  };

  //------------------//
  // Act and assert   //
  //------------------//
  // Above the threshold: the uniform draw over the circle, as upstream
  {
    const auto [result, yaws] = align(10.0);
    ASSERT_GE(yaws.size(), 90U);
    const auto [lo, hi] = std::minmax_element(yaws.begin(), yaws.end());
    EXPECT_GT(*hi - *lo, M_PI);
    EXPECT_NEAR(result.position.x, 100.0, 2.0);
    EXPECT_NEAR(result.position.y, 100.0, 2.0);
  }
  // Below it: every particle's yaw within 6 sigma of the guess's
  {
    constexpr double yaw_variance = 1e-4;
    const auto [result, yaws] = align(yaw_variance);
    ASSERT_GE(yaws.size(), 90U);
    for (const double yaw : yaws) {
      EXPECT_LE(std::abs(yaw), 6.0 * std::sqrt(yaw_variance));
    }
    EXPECT_NEAR(result.position.x, 100.0, 2.0);
    EXPECT_NEAR(result.position.y, 100.0, 2.0);
  }

  rclcpp::shutdown();
  t1.join();
  t2.join();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

#endif  // TEST_CASES__YAW_PRIOR_FOR_INITIAL_POSE_ESTIMATION_HPP_
