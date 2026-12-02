// Copyright (c) 2025 ros2_control Development Team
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

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>

#include "admittance_controller/kinematics_adapter.hpp"
#include "rclcpp/rclcpp.hpp"

namespace admittance_controller
{
namespace test
{

TEST(KinematicsAdapterTest, failed_initialization_is_not_ready)
{
  auto node = std::make_shared<rclcpp::Node>("kinematics_adapter_test");
  KinematicsAdapter adapter;

  EXPECT_FALSE(adapter.ready());
  EXPECT_FALSE(adapter.initialize(
    node->get_node_parameters_interface(), "package_that_does_not_exist",
    "kinematics_interface/PluginDoesNotExist", "tool0", "ft_frame"));
  EXPECT_FALSE(adapter.ready());
  EXPECT_FALSE(adapter.error_message().empty());

  // 初始化失败后，所有计算入口都必须拒绝调用。
  Eigen::VectorXd joint_positions = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd joint_deltas = Eigen::VectorXd::Zero(6);
  Vector6d cartesian_deltas = Vector6d::Zero();
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  EXPECT_FALSE(adapter.cartesian_to_joint(joint_positions, cartesian_deltas, joint_deltas));
  EXPECT_FALSE(adapter.joint_to_cartesian(joint_positions, joint_deltas, cartesian_deltas));
  EXPECT_FALSE(adapter.calculate_link_transform("ft_frame", joint_positions, transform));

  // 再次失败不会留下“对象存在即可用”的假象。
  EXPECT_FALSE(adapter.initialize(
    node->get_node_parameters_interface(), "package_that_does_not_exist",
    "kinematics_interface/PluginDoesNotExist", "tool0", "ft_frame"));
  EXPECT_FALSE(adapter.ready());
}

}  // namespace test
}  // namespace admittance_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
