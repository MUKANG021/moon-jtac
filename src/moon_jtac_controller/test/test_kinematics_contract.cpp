// Copyright (c) 2026, swh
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

// 纯运动学契约与现有 KDL 适配器的数值对照：6/7 轴、非单位旋转、近奇异姿态。
// 同时比较两个雅可比方向的映射输出。

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <sstream>
#include <string>

#include "admittance_controller/kinematics_adapter.hpp"
#include "admittance_controller/kinematics_contract.hpp"
#include "admittance_controller/ros_kdl_kinematics_model.hpp"
#include "rclcpp/rclcpp.hpp"
#include "test_asset_6d_robot_description.hpp"

namespace
{
using admittance_controller::KinematicsFrameId;
using admittance_controller::KinematicsFrameSet;
using admittance_controller::KinematicsModelIdentity;
using admittance_controller::KinematicsTransforms;
using admittance_controller::RosKdlKinematicsModel;

constexpr const char * kPluginPackage = "kinematics_interface";
constexpr const char * kPluginName =
  "kinematics_interface_kdl/KinematicsInterfaceKDL";

std::string make_7d_urdf()
{
  std::ostringstream urdf;
  urdf << "<robot name=\"arm7\">\n";
  urdf << "  <link name=\"base_link\"/>\n";
  for (int index = 1; index <= 7; ++index)
  {
    urdf << "  <link name=\"link_" << index << "\"/>\n";
  }
  urdf << "  <link name=\"tool0\"/>\n";
  for (int index = 1; index <= 7; ++index)
  {
    const std::string parent = index == 1 ? "base_link" : "link_" + std::to_string(index - 1);
    urdf << "  <joint name=\"joint_" << index << "\" type=\"revolute\">\n";
    urdf << "    <parent link=\"" << parent << "\"/>\n";
    urdf << "    <child link=\"link_" << index << "\"/>\n";
    urdf << "    <origin xyz=\"0 0 0.15\" rpy=\"0 0 0\"/>\n";
    urdf << "    <axis xyz=\"0 0 1\"/>\n";
    urdf << "    <limit lower=\"-3.0\" upper=\"3.0\" effort=\"100\" velocity=\"1.0\"/>\n";
    urdf << "  </joint>\n";
  }
  urdf << "  <joint name=\"link_7-tool0\" type=\"fixed\">\n";
  urdf << "    <parent link=\"link_7\"/>\n";
  urdf << "    <child link=\"tool0\"/>\n";
  urdf << "    <origin xyz=\"0 0 0.1\" rpy=\"0 0 0\"/>\n";
  urdf << "  </joint>\n";
  urdf << "</robot>\n";
  return urdf.str();
}

std::shared_ptr<rclcpp::Node> make_node(
  const std::string & name, const std::string & urdf)
{
  auto node = std::make_shared<rclcpp::Node>(name);
  node->declare_parameter<std::string>("robot_description", urdf);
  node->declare_parameter<double>("alpha", 0.01);
  return node;
}

void compare_model(
  rclcpp::Node & node, const KinematicsFrameSet & frames,
  const std::vector<Eigen::VectorXd> & positions)
{
  KinematicsModelIdentity identity;
  identity.plugin_package = kPluginPackage;
  identity.plugin_name = kPluginName;
  identity.inverse_strategy = "kdl";

  admittance_controller::KinematicsAdapter reference;
  ASSERT_TRUE(reference.initialize(
    node.get_node_parameters_interface(), kPluginPackage, kPluginName,
    frames.tip, frames.ft)) << reference.error_message();

  RosKdlKinematicsModel model;
  ASSERT_TRUE(model.initialize(
    node.get_node_parameters_interface(), frames, identity)) << model.error_message();

  const std::pair<KinematicsFrameId, std::string> frame_pairs[] = {
    {KinematicsFrameId::Ft, frames.ft},
    {KinematicsFrameId::Tip, frames.tip},
    {KinematicsFrameId::Control, frames.control},
    {KinematicsFrameId::Cog, frames.cog},
    {KinematicsFrameId::WorldBase, frames.world_base},
  };

  for (const auto & q : positions)
  {
    for (const auto & pair : frame_pairs)
    {
      Eigen::Isometry3d expected;
      Eigen::Isometry3d actual;
      ASSERT_TRUE(reference.calculate_link_transform(pair.second, q, expected));
      ASSERT_TRUE(model.calculate_frame(pair.first, q, actual));
      EXPECT_TRUE(expected.matrix().isApprox(actual.matrix(), 1e-12))
        << pair.second << " q=" << q.transpose();
    }

    const Eigen::VectorXd reference_q = q;
    KinematicsTransforms transforms;
    admittance_controller::KinematicsContractError error;
    ASSERT_TRUE(admittance_controller::compute_kinematics_transforms(
      model, q, reference_q, false, Eigen::Isometry3d::Identity(), transforms, error))
      << admittance_controller::kinematics_contract_error_text(error.stage);
    EXPECT_TRUE(transforms.base_ft.matrix().isApprox(
      transforms.ref_base_ft.matrix(), 1e-12));

    admittance_controller::Vector6d cartesian = admittance_controller::Vector6d::Zero();
    cartesian << 0.01, -0.02, 0.03, 0.001, -0.002, 0.004;
    Eigen::VectorXd expected_joint = Eigen::VectorXd::Zero(q.size());
    Eigen::VectorXd actual_joint = Eigen::VectorXd::Zero(q.size());
    ASSERT_TRUE(reference.cartesian_to_joint(q, cartesian, expected_joint));
    ASSERT_TRUE(model.cartesian_to_joint(q, cartesian, actual_joint));
    EXPECT_TRUE(expected_joint.isApprox(actual_joint, 1e-12));

    const Eigen::VectorXd joint_delta =
      0.001 * Eigen::VectorXd::LinSpaced(q.size(), -1.0, 1.0);
    admittance_controller::Vector6d expected_cartesian =
      admittance_controller::Vector6d::Zero();
    admittance_controller::Vector6d actual_cartesian =
      admittance_controller::Vector6d::Zero();
    ASSERT_TRUE(reference.joint_to_cartesian(q, joint_delta, expected_cartesian));
    ASSERT_TRUE(model.joint_to_cartesian(q, joint_delta, actual_cartesian));
    EXPECT_TRUE(expected_cartesian.isApprox(actual_cartesian, 1e-12));
  }
}

TEST(KinematicsContractTest, six_axis_matches_reference_adapter)
{
  auto node = make_node("kinematics_contract_6d", ros2_control_test_assets::valid_6d_robot_urdf);
  KinematicsFrameSet frames;
  frames.ft = "link_6";
  frames.tip = "tool0";
  frames.control = "base_link";
  frames.cog = "link_3";
  frames.world_base = "base_link";

  std::vector<Eigen::VectorXd> positions;
  positions.push_back(Eigen::VectorXd::Zero(6));
  positions.push_back((Eigen::VectorXd(6) << 0.3, -0.4, 0.5, -0.6, 0.7, -0.8).finished());
  positions.push_back((Eigen::VectorXd(6) << 1.2, -1.1, 1.0, -0.9, 0.8, -0.7).finished());
  // 近奇异：前三个关节接近伸直，后三个接近零。
  positions.push_back((Eigen::VectorXd(6) << 0.001, -0.001, 0.002, 0.0, 0.0, 0.0).finished());
  compare_model(*node, frames, positions);
}

TEST(KinematicsContractTest, seven_axis_matches_reference_adapter)
{
  auto node = make_node("kinematics_contract_7d", make_7d_urdf());
  KinematicsFrameSet frames;
  frames.ft = "link_7";
  frames.tip = "tool0";
  frames.control = "base_link";
  frames.cog = "link_4";
  frames.world_base = "base_link";

  std::vector<Eigen::VectorXd> positions;
  positions.push_back(Eigen::VectorXd::Zero(7));
  positions.push_back(
    (Eigen::VectorXd(7) << 0.2, -0.3, 0.4, -0.5, 0.6, -0.7, 0.8).finished());
  positions.push_back(
    (Eigen::VectorXd(7) << 0.001, -0.002, 0.0015, 0.0, 0.0, 0.0, 0.001).finished());
  compare_model(*node, frames, positions);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
