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

#include "autoware/ndt_scan_matcher/ndt_scan_matcher_core.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>
#include <rcl_yaml_param_parser/parser.h>

#include <memory>
#include <string>

// A param file written before the yaw prior (autoware_launch's stock
// ndt_scan_matcher.param.yaml) has no
// initial_pose_estimation.yaw_prior_variance_threshold. The node must start
// from it, with the prior off (0.0: a variance is never below it, so the yaw is
// drawn over the circle, as upstream).
TEST(TestNDTStockParamFile, starts_without_the_yaw_prior_threshold) // NOLINT
{
  const std::string key =
      "initial_pose_estimation.yaw_prior_variance_threshold";
  const std::string yaml_path = ament_index_cpp::get_package_share_directory(
                                    "autoware_ndt_scan_matcher") +
                                "/config/ndt_scan_matcher.param.yaml";
  rcl_params_t *params_st =
      rcl_yaml_node_struct_init(rcl_get_default_allocator());
  ASSERT_TRUE(rcl_parse_yaml_file(yaml_path.c_str(), params_st));
  const rclcpp::ParameterMap param_map =
      rclcpp::parameter_map_from(params_st, "");
  rcl_yaml_node_struct_fini(params_st);

  rclcpp::NodeOptions node_options;
  bool had_key = false;
  for (const auto &param_pair : param_map) {
    for (const auto &param : param_pair.second) {
      if (param.get_name() == key) {
        had_key = true;
        continue; // the stock file's view: the key is not there
      }
      node_options.parameter_overrides().push_back(param);
    }
  }
  ASSERT_TRUE(had_key) << "the package's yaml no longer names " << key;

  std::shared_ptr<autoware::ndt_scan_matcher::NDTScanMatcher> node;
  ASSERT_NO_THROW(
      node = std::make_shared<autoware::ndt_scan_matcher::NDTScanMatcher>(
          node_options));
  EXPECT_DOUBLE_EQ(node->get_parameter(key).as_double(), 0.0);
}

// The same for initial_pose_estimation.nvtl_tie_break_tolerance (scensim issue
// 195): a stock file without it starts with the tie-break off (0.0: the best
// NVTL wins, as upstream).
TEST(TestNDTStockParamFile, starts_without_the_nvtl_tie_break_tolerance) // NOLINT
{
  const std::string key = "initial_pose_estimation.nvtl_tie_break_tolerance";
  const std::string yaml_path = ament_index_cpp::get_package_share_directory(
                                    "autoware_ndt_scan_matcher") +
                                "/config/ndt_scan_matcher.param.yaml";
  rcl_params_t *params_st =
      rcl_yaml_node_struct_init(rcl_get_default_allocator());
  ASSERT_TRUE(rcl_parse_yaml_file(yaml_path.c_str(), params_st));
  const rclcpp::ParameterMap param_map =
      rclcpp::parameter_map_from(params_st, "");
  rcl_yaml_node_struct_fini(params_st);

  rclcpp::NodeOptions node_options;
  bool had_key = false;
  for (const auto &param_pair : param_map) {
    for (const auto &param : param_pair.second) {
      if (param.get_name() == key) {
        had_key = true;
        continue;
      }
      node_options.parameter_overrides().push_back(param);
    }
  }
  ASSERT_TRUE(had_key) << "the package's yaml no longer names " << key;

  std::shared_ptr<autoware::ndt_scan_matcher::NDTScanMatcher> node;
  ASSERT_NO_THROW(
      node = std::make_shared<autoware::ndt_scan_matcher::NDTScanMatcher>(
          node_options));
  EXPECT_DOUBLE_EQ(node->get_parameter(key).as_double(), 0.0);
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
