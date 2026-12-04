// Copyright (c) 2026, MoonDynamics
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

// 真实 KDL 模型下的纯运行模块对照：独立组件管线 vs AdmittanceRuntime。
// 冻结公式基线由 test_admittance_equivalence 覆盖；本测试验证真实模型上的
// 变换接线、力处理、核心输出、候选命令与提交结果逐周期一致。

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <memory>

#include "admittance_controller/admittance_core.hpp"
#include "admittance_controller/admittance_runtime.hpp"
#include "admittance_controller/ros_kdl_kinematics_model.hpp"
#include "admittance_controller/wrench_processor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "test_asset_6d_robot_description.hpp"

namespace
{
using admittance_controller::AdmittanceCore;
using admittance_controller::AdmittanceInput;
using admittance_controller::AdmittanceMemory;
using admittance_controller::AdmittanceOutput;
using admittance_controller::AdmittanceParameters;
using admittance_controller::AdmittanceRuntime;
using admittance_controller::AdmittanceRuntimeInput;
using admittance_controller::AdmittanceRuntimeParameters;
using admittance_controller::AdmittanceWorkspace;
using admittance_controller::KinematicsFrameId;
using admittance_controller::KinematicsFrameSet;
using admittance_controller::KinematicsModelIdentity;
using admittance_controller::KinematicsTransforms;
using admittance_controller::RosKdlKinematicsModel;
using admittance_controller::Vector6d;
using admittance_controller::WrenchProcessor;
using admittance_controller::WrenchProcessorParameters;

constexpr double kTolerance = 1e-10;

void expect_vector(
  int cycle, const char * name, const Eigen::VectorXd & actual,
  const Eigen::VectorXd & expected)
{
  ASSERT_EQ(actual.size(), expected.size()) << "cycle=" << cycle << " " << name;
  for (Eigen::Index i = 0; i < actual.size(); ++i)
  {
    ASSERT_NEAR(actual[i], expected[i], kTolerance)
      << "cycle=" << cycle << " " << name << " component=" << i;
  }
}

void expect_wrench(
  int cycle, const char * name, const Vector6d & actual, const Vector6d & expected)
{
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    ASSERT_NEAR(actual[i], expected[i], kTolerance)
      << "cycle=" << cycle << " " << name << " component=" << i;
  }
}

TEST(AdmittanceRuntimeRosTest, real_kdl_model_matches_component_pipeline)
{
  auto node = std::make_shared<rclcpp::Node>("admittance_runtime_kdl");
  node->declare_parameter<std::string>(
    "robot_description", ros2_control_test_assets::valid_6d_robot_urdf);
  node->declare_parameter<double>("alpha", 0.01);

  KinematicsFrameSet frames;
  frames.ft = "link_6";
  frames.tip = "tool0";
  frames.control = "base_link";
  frames.cog = "link_3";
  frames.world_base = "base_link";

  KinematicsModelIdentity identity;
  identity.plugin_package = "kinematics_interface";
  identity.plugin_name = "kinematics_interface_kdl/KinematicsInterfaceKDL";
  identity.inverse_strategy = "kdl";

  RosKdlKinematicsModel model;
  ASSERT_TRUE(model.initialize(
    node->get_node_parameters_interface(), frames, identity)) << model.error_message();

  AdmittanceRuntimeParameters parameters;
  parameters.core.mass_inv << 0.2, 0.16, 0.14, 1.2, 1.1, 1.0;
  parameters.core.damping << 11.0, 13.2, 15.4, 1.6, 1.8, 2.0;
  parameters.core.stiffness << 214.1, 214.2, 214.3, 21.4, 21.5, 21.6;
  parameters.core.selected_axes << 1.0, 1.0, 1.0, 1.0, 1.0, 1.0;
  parameters.core.joint_damping = 5.0;
  parameters.wrench.end_effector_weight << 0.3, -0.2, -23.0;
  parameters.wrench.cog_pos << 0.1, 0.0, 0.05;
  parameters.wrench.filter_coefficient = 0.05;

  AdmittanceRuntime runtime;
  runtime.reset(6);
  ASSERT_TRUE(runtime.update_parameters(parameters, false).valid);

  WrenchProcessor wrench;
  wrench.reset();
  wrench.set_parameters(parameters.wrench);
  AdmittanceMemory previous(6);
  AdmittanceMemory next(6);
  AdmittanceOutput output(6);
  AdmittanceOutput output_candidate(6);
  AdmittanceWorkspace workspace(6);

  const double dt = 0.01;
  for (int cycle = 1; cycle <= 200; ++cycle)
  {
    if (cycle == 100)
    {
      parameters.core.damping << 12.0, 14.0, 16.0, 1.5, 1.7, 1.9;
      parameters.core.stiffness << 300.0, 280.0, 260.0, 30.0, 28.0, 26.0;
      parameters.core.joint_damping = 3.0;
      ASSERT_TRUE(runtime.update_parameters(parameters, true).valid);
      wrench.set_parameters(parameters.wrench);
    }

    AdmittanceRuntimeInput input;
    input.current_joint_positions = Eigen::VectorXd::Zero(6);
    input.reference_joint_positions = Eigen::VectorXd::Zero(6);
    input.reference_joint_velocities = Eigen::VectorXd::Zero(6);
    input.reference_joint_accelerations = Eigen::VectorXd::Zero(6);
    for (Eigen::Index i = 0; i < 6; ++i)
    {
      const double index = static_cast<double>(i);
      input.current_joint_positions[i] =
        0.01 * std::sin(0.03 * cycle + 0.2 * index);
      input.reference_joint_positions[i] =
        0.02 * std::sin(0.02 * cycle + 0.1 * index);
      input.reference_joint_velocities[i] =
        0.001 * std::cos(0.02 * cycle + 0.1 * index);
      input.reference_joint_accelerations[i] =
        -0.0001 * std::sin(0.02 * cycle + 0.1 * index);
    }
    input.measured_wrench <<
      3.0 * std::sin(0.05 * cycle), 1.0, -0.5, 0.1, 0.0, 0.2;

    KinematicsTransforms transforms;
    ASSERT_TRUE(model.calculate_frame(
      KinematicsFrameId::WorldBase, input.current_joint_positions,
      transforms.world_base));
    ASSERT_TRUE(model.calculate_frame(
      KinematicsFrameId::Ft, input.reference_joint_positions,
      transforms.ref_base_ft));
    ASSERT_TRUE(model.calculate_frame(
      KinematicsFrameId::Ft, input.current_joint_positions, transforms.base_ft));
    ASSERT_TRUE(model.calculate_frame(
      KinematicsFrameId::Tip, input.current_joint_positions, transforms.base_tip));
    ASSERT_TRUE(model.calculate_frame(
      KinematicsFrameId::Control, input.current_joint_positions,
      transforms.base_control));
    ASSERT_TRUE(model.calculate_frame(
      KinematicsFrameId::Cog, input.current_joint_positions, transforms.base_cog));

    const Eigen::Matrix3d rot_world_sensor =
      transforms.world_base.rotation() * transforms.base_ft.rotation();
    const Eigen::Matrix3d rot_world_cog =
      transforms.world_base.rotation() * transforms.base_cog.rotation();
    ASSERT_TRUE(wrench.process(
      input.measured_wrench, rot_world_sensor, rot_world_cog,
      transforms.world_base.rotation()));

    AdmittanceInput core_input;
    core_input.current_joint_positions = input.current_joint_positions;
    core_input.current_ft_transform = transforms.base_ft;
    core_input.reference_ft_transform = transforms.ref_base_ft;
    core_input.wrench_base = wrench.wrench_base();
    core_input.rot_base_control = transforms.base_control.rotation();

    ASSERT_EQ(
      AdmittanceCore::step(
        parameters.core, core_input, previous, model, dt, next, output_candidate,
        workspace),
      admittance_controller::CoreStatus::Ok)
      << "cycle=" << cycle;

    ASSERT_EQ(runtime.prepare(input, dt, model), admittance_controller::StopReason::None)
      << "cycle=" << cycle;
    ASSERT_TRUE(runtime.candidate_ready());

    EXPECT_TRUE(runtime.transforms().base_ft.matrix().isApprox(
      transforms.base_ft.matrix(), kTolerance));
    EXPECT_TRUE(runtime.transforms().ref_base_ft.matrix().isApprox(
      transforms.ref_base_ft.matrix(), kTolerance));
    EXPECT_TRUE(runtime.transforms().base_control.matrix().isApprox(
      transforms.base_control.matrix(), kTolerance));

    expect_wrench(
      cycle, "wrench_base", runtime.wrench_output().base_filtered,
      wrench.wrench_base());
    expect_vector(
      cycle, "position", runtime.candidate_memory().joint_position_offset,
      next.joint_position_offset);
    expect_vector(
      cycle, "velocity", runtime.candidate_memory().joint_velocity_offset,
      next.joint_velocity_offset);
    expect_vector(
      cycle, "acceleration", runtime.candidate_output().joint_acceleration_offset,
      output_candidate.joint_acceleration_offset);
    expect_vector(
      cycle, "command_position", runtime.candidate_command().positions,
      (input.reference_joint_positions + next.joint_position_offset));
    expect_vector(
      cycle, "command_velocity", runtime.candidate_command().velocities,
      (input.reference_joint_velocities + next.joint_velocity_offset));

    ASSERT_TRUE(runtime.commit_candidate()) << "cycle=" << cycle;
    previous = next;
    output = output_candidate;

    expect_vector(
      cycle, "committed_position", runtime.committed_memory().joint_position_offset,
      previous.joint_position_offset);
    expect_vector(
      cycle, "committed_acceleration",
      runtime.committed_output().joint_acceleration_offset,
      output.joint_acceleration_offset);
  }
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
