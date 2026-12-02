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

// ROS 配置适配层测试：生成参数对象 -> 纯输入 -> 纯配置。
// 不访问参数服务器；参数对象只作为普通结构使用。

#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "admittance_controller/admittance_controller_parameters.hpp"
#include "moon_jtac_controller/configuration_adapter_ros.hpp"
#include "moon_jtac_controller/moon_jtac_controller_parameters.hpp"

namespace
{
using moon_jtac_controller::ConfigurationError;
using moon_jtac_controller::ConfigurationStage;
using moon_jtac_controller::JtacConfiguration;
using moon_jtac_controller::ParameterVersions;
using moon_jtac_controller::configuration_input_from_params;
using moon_jtac_controller::load_jtac_configuration;

moon_jtac_controller::Params make_jtac_params()
{
  moon_jtac_controller::Params params{};
  params.joints = {"joint_a", "joint_b"};
  params.command_interfaces = {"position"};
  params.state_interfaces = {"position", "velocity"};
  params.action_name = "~/follow_joint_trajectory";
  params.enable_admittance = true;
  params.fixed_configuration = true;
  params.alpha = 0.0007;
  params.position_min = {-1.0, -2.0};
  params.position_max = {1.0, 2.0};
  params.max_velocity = {1.5, 2.5};
  params.max_acceleration = {3.5, 4.5};
  params.max_trajectory_points = 321;
  params.max_trajectory_duration = 12.0;
  params.start_position_tolerance = 0.11;
  params.start_velocity_tolerance = 0.12;
  params.goal_start_lateness_tolerance = 0.13;
  params.endpoint_velocity_tolerance = 0.0014;
  params.default_path_position_tolerance = 0.21;
  params.default_goal_position_tolerance = 0.22;
  params.default_goal_velocity_tolerance = 0.23;
  params.following_position_tolerance = 0.24;
  params.completion_position_tolerance = 0.25;
  params.completion_velocity_tolerance = 0.26;
  params.control_period.min = 0.005;
  params.control_period.max = 0.02;
  params.goal_completion_timeout = 1.25;
  params.feedback_rate_hz = 40.0;
  params.diagnostic_rate_hz = 30.0;
  params.stop.stop_deceleration = {3.0, 4.0};
  params.stop.stopped_velocity_tolerance = {0.001, 0.002};
  params.stop.stop_position_tolerance = {0.003, 0.004};
  params.stop.stop_following_error = {0.005, 0.006};
  params.stop.stop_position_margin = {0.007, 0.008};
  params.stop.stop_settle_duration = 0.15;
  params.stop.stop_timeout = 2.5;
  params.ft_freshness_max_age = 0.45;
  params.force_exit.enabled = true;
  params.force_exit.max_force = {10.0, 20.0, 30.0};
  params.force_exit.max_torque = {1.0, 2.0, 3.0};
  return params;
}

admittance_controller::Params make_admittance_params()
{
  admittance_controller::Params params{};
  params.joints = {"joint_a", "joint_b"};
  params.command_interfaces = {"position"};
  params.state_interfaces = {"position", "velocity"};
  params.kinematics.plugin_package = "kinematics_interface_kdl";
  params.kinematics.plugin_name =
    "kinematics_interface_kdl/KinematicsInterfaceKDL";
  params.kinematics.base = "base_link";
  params.kinematics.tip = "tool0";
  params.ft_sensor.name = "ft_sensor";
  params.ft_sensor.frame.id = "ft_frame";
  params.control.frame.id = "base_link";
  params.fixed_world_frame.frame.id = "world";
  params.gravity_compensation.frame.id = "ft_frame";
  params.gravity_compensation.CoG.pos = {0.0, 0.0, 0.1};
  params.gravity_compensation.CoG.force = 9.81;
  params.admittance.selected_axes = {true, true, true, false, false, true};
  params.admittance.mass = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  params.admittance.damping_ratio = {0.5, 0.6, 0.7, 0.8, 0.9, 1.0};
  params.admittance.stiffness = {10.0, 20.0, 30.0, 40.0, 50.0, 60.0};
  params.admittance.joint_damping = 5.5;
  params.admittance.max_joint_position_offset = 0.31;
  params.admittance.max_joint_position_offset_array = {0.32, 0.33};
  params.admittance.enable_joint_position_offset_limit = false;
  params.admittance.max_joint_velocity_offset = 0.41;
  params.admittance.max_joint_velocity_offset_array = {0.42, 0.43};
  params.admittance.enable_joint_velocity_step_limit = false;
  params.admittance.max_joint_acceleration_offset = 0.51;
  params.admittance.max_joint_acceleration_offset_array = {0.52, 0.53};
  params.admittance.joint_position_margin = {0.61, 0.62};
  params.admittance.max_joint_velocity = {0.71, 0.72};
  params.admittance.max_joint_acceleration = {0.81, 0.82};
  return params;
}

TEST(ConfigurationAdapterTest, maps_generated_params_to_pure_configuration)
{
  const auto jtac = make_jtac_params();
  const auto admittance = make_admittance_params();
  const ParameterVersions versions{7, 8, 9};
  JtacConfiguration configuration;
  ConfigurationError error;
  ASSERT_TRUE(load_jtac_configuration(
    jtac, &admittance, versions, configuration, error, "model-digest"))
    << error.field << ": " << error.reason;

  EXPECT_EQ(configuration.joints, jtac.joints);
  EXPECT_EQ(configuration.command_interfaces, jtac.command_interfaces);
  EXPECT_EQ(configuration.state_interfaces, jtac.state_interfaces);
  EXPECT_DOUBLE_EQ(configuration.alpha, jtac.alpha);
  EXPECT_EQ(configuration.joint_limits.max_points, 321u);
  EXPECT_DOUBLE_EQ(configuration.joint_limits.max_duration, 12.0);
  EXPECT_EQ(configuration.joint_limits.position_min, jtac.position_min);
  EXPECT_EQ(configuration.joint_limits.max_velocity, jtac.max_velocity);
  EXPECT_DOUBLE_EQ(
    configuration.tolerance_defaults.goal_position,
    jtac.default_goal_position_tolerance);
  EXPECT_DOUBLE_EQ(
    configuration.timing.goal_start_lateness_tolerance,
    jtac.goal_start_lateness_tolerance);
  EXPECT_DOUBLE_EQ(configuration.timing.feedback_rate_hz, 40.0);
  EXPECT_EQ(configuration.stop.deceleration, jtac.stop.stop_deceleration);
  EXPECT_EQ(
    configuration.stop.following_error, jtac.stop.stop_following_error);
  EXPECT_DOUBLE_EQ(configuration.ft.freshness_max_age, 0.45);
  EXPECT_TRUE(configuration.ft.force_exit_enabled);
  EXPECT_DOUBLE_EQ(configuration.ft.force_exit_max_force[2], 30.0);

  EXPECT_EQ(configuration.admittance.mass[5], 6.0);
  EXPECT_EQ(configuration.admittance.velocity_offset.per_joint, (std::vector<double>{0.42, 0.43}));
  EXPECT_FALSE(configuration.admittance.position_offset.enabled);
  EXPECT_FALSE(configuration.admittance.velocity_step.enabled);
  EXPECT_EQ(configuration.admittance.position_margin, admittance.admittance.joint_position_margin);
  EXPECT_EQ(configuration.kinematics.plugin_name, admittance.kinematics.plugin_name);
  EXPECT_EQ(configuration.kinematics.tip_frame, admittance.kinematics.tip);
  EXPECT_EQ(configuration.kinematics.ft_frame, admittance.ft_sensor.frame.id);
  EXPECT_EQ(configuration.kinematics.model_digest, "model-digest");
  EXPECT_EQ(configuration.versions.motion, 7u);
  EXPECT_EQ(configuration.versions.admittance, 8u);
  EXPECT_EQ(configuration.versions.stop, 9u);

  const auto input = configuration_input_from_params(
    jtac, &admittance, versions, "model-digest");
  EXPECT_EQ(input.kinematics_alpha, jtac.alpha);
}

TEST(ConfigurationAdapterTest, disabled_admittance_does_not_require_admittance_params)
{
  moon_jtac_controller::Params jtac = make_jtac_params();
  jtac.enable_admittance = false;
  jtac.force_exit.enabled = false;
  JtacConfiguration configuration;
  ConfigurationError error;
  ASSERT_TRUE(load_jtac_configuration(
    jtac, nullptr, ParameterVersions{}, configuration, error))
    << error.field << ": " << error.reason;
  EXPECT_FALSE(configuration.enable_admittance);
}

TEST(ConfigurationAdapterTest, enabled_admittance_without_params_fails_at_admittance_stage)
{
  moon_jtac_controller::Params jtac = make_jtac_params();
  JtacConfiguration configuration;
  ConfigurationError error;
  EXPECT_FALSE(load_jtac_configuration(
    jtac, nullptr, ParameterVersions{}, configuration, error));
  EXPECT_EQ(error.stage, ConfigurationStage::Admittance);
  EXPECT_FALSE(error.reason.empty());
}

TEST(ConfigurationAdapterTest, correction_limit_arrays_follow_shared_rule)
{
  const auto load = [](
                      const std::vector<double> & offsets, double scalar,
                      bool enabled) {
      moon_jtac_controller::Params jtac = make_jtac_params();
      admittance_controller::Params admittance = make_admittance_params();
      admittance.admittance.max_joint_position_offset_array = offsets;
      admittance.admittance.max_joint_position_offset = scalar;
      admittance.admittance.enable_joint_position_offset_limit = enabled;
      JtacConfiguration configuration;
      ConfigurationError error;
      const bool ok = load_jtac_configuration(
        jtac, &admittance, ParameterVersions{}, configuration, error);
      return std::make_pair(ok, error);
    };

  const auto accepted = load({0.1, 0.2}, 0.0, true);
  EXPECT_TRUE(accepted.first) << accepted.second.field << ": "
                              << accepted.second.reason;

  for (const std::vector<double> & offsets : {
      std::vector<double>{0.1, 0.0},
      std::vector<double>{0.1, -0.1},
      std::vector<double>{0.1, std::numeric_limits<double>::quiet_NaN()},
      std::vector<double>{0.1, std::numeric_limits<double>::infinity()},
      std::vector<double>{0.1}})
  {
    const auto result = load(offsets, 0.0, true);
    EXPECT_FALSE(result.first);
    EXPECT_EQ(result.second.stage, ConfigurationStage::Admittance);
    EXPECT_EQ(result.second.field, "admittance.max_joint_position_offset");
  }

  // 关闭启用标志不绕过配置合法性检查。
  const auto disabled = load({0.1, 0.0}, 0.0, false);
  EXPECT_FALSE(disabled.first);
  EXPECT_EQ(disabled.second.field, "admittance.max_joint_position_offset");

  // 空数组回退：正标量/零标量合法，负标量拒绝。
  EXPECT_TRUE(load({}, 0.5, true).first);
  EXPECT_TRUE(load({}, 0.0, true).first);
  const auto negative = load({}, -0.1, true);
  EXPECT_FALSE(negative.first);

  // 与纯配置/运行层一致：正数组原样保留逐关节值。
  moon_jtac_controller::Params jtac = make_jtac_params();
  admittance_controller::Params admittance = make_admittance_params();
  admittance.admittance.max_joint_position_offset_array = {0.1, 0.2};
  JtacConfiguration configuration;
  ConfigurationError error;
  ASSERT_TRUE(load_jtac_configuration(
    jtac, &admittance, ParameterVersions{}, configuration, error))
    << error.field << ": " << error.reason;
  EXPECT_EQ(
    configuration.admittance.position_offset.per_joint,
    (std::vector<double>{0.1, 0.2}));
}

}  // namespace
