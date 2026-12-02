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

// 纯配置/时钟测试：不包含 ROS 头、不初始化节点。

#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "moon_jtac_controller/types/cycle_clock.hpp"
#include "moon_jtac_controller/types/jtac_configuration.hpp"

namespace
{
using moon_jtac_controller::advance_cycle_clock;
using moon_jtac_controller::AdmittanceConfigurationSource;
using moon_jtac_controller::build_command_limits;
using moon_jtac_controller::build_continuous_joints;
using moon_jtac_controller::build_jtac_configuration;
using moon_jtac_controller::ConfigurationError;
using moon_jtac_controller::ConfigurationStage;
using moon_jtac_controller::CycleClock;
using moon_jtac_controller::CycleClockInput;
using moon_jtac_controller::CycleClockResult;
using moon_jtac_controller::CycleClockState;
using moon_jtac_controller::CycleClockStatus;
using moon_jtac_controller::derive_admittance_parameters;
using moon_jtac_controller::evaluate_ft_freshness;
using moon_jtac_controller::FtFreshnessSample;
using moon_jtac_controller::FtFreshnessStatus;
using moon_jtac_controller::JtacConfiguration;
using moon_jtac_controller::JtacConfigurationInput;
using moon_jtac_controller::kMaxJtacJoints;
using moon_jtac_controller::monotonic_age_seconds;
using moon_jtac_controller::validate_jtac_configuration;

std::vector<std::string> joint_names(std::size_t count)
{
  std::vector<std::string> names;
  for (std::size_t index = 0; index < count; ++index)
  {
    names.push_back("joint_" + std::to_string(index + 1));
  }
  return names;
}

JtacConfigurationInput base_input(std::size_t joint_count = 2)
{
  JtacConfigurationInput input;
  input.joints = joint_names(joint_count);
  input.command_interfaces = {"position"};
  input.state_interfaces = {"position", "velocity"};
  input.action_name = "~/follow_joint_trajectory";
  input.alpha = 0.0005;
  input.max_trajectory_points = 100;
  input.max_trajectory_duration = 10.0;
  input.endpoint_velocity_tolerance = 1e-3;
  input.default_path_position_tolerance = 0.1;
  input.default_goal_position_tolerance = 0.01;
  input.default_goal_velocity_tolerance = 0.01;
  input.following_position_tolerance = 0.1;
  input.completion_position_tolerance = 0.02;
  input.completion_velocity_tolerance = 0.01;
  input.stop_settle_duration = 0.1;
  input.stop_timeout = 1.0;
  input.ft_freshness_max_age = 0.5;
  input.versions.motion = 3;
  input.versions.admittance = 4;
  input.versions.stop = 5;
  return input;
}

void enable_admittance_fixture(JtacConfigurationInput & input)
{
  input.enable_admittance = true;
  input.admittance_selected_axes = {true, true, true, false, false, true};
  input.admittance_mass = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  input.admittance_damping_ratio = {0.5, 0.6, 0.7, 0.8, 0.9, 1.0};
  input.admittance_stiffness = {10.0, 20.0, 30.0, 40.0, 50.0, 60.0};
  input.admittance_joint_damping = 5.0;
  input.kinematics_plugin_package = "kinematics_interface_kdl";
  input.kinematics_plugin_name = "kinematics_interface_kdl/KinematicsInterfaceKDL";
  input.kinematics_base_frame = "base_link";
  input.kinematics_tip_frame = "tool0";
  input.ft_frame = "ft_frame";
  input.control_frame = "base_link";
  input.world_frame = "world";
  input.cog_frame = "ft_frame";
  input.cog_position = {0.0, 0.0, 0.05};
  input.cog_force = 9.81;
}

TEST(JtacConfigurationTest, valid_defaults_resolve_fallbacks_and_versions)
{
  JtacConfigurationInput input = base_input(2);
  JtacConfiguration configuration;
  ConfigurationError error;
  ASSERT_TRUE(build_jtac_configuration(input, configuration, error)) << error.reason;

  EXPECT_EQ(configuration.joints, input.joints);
  EXPECT_EQ(configuration.joint_limits.max_points, 100u);
  EXPECT_EQ(configuration.versions.motion, 3u);
  EXPECT_EQ(configuration.versions.admittance, 4u);
  EXPECT_EQ(configuration.versions.stop, 5u);

  // 空减速度表示没有软件停止能力；其它停止数组仍解析为安全默认值。
  EXPECT_FALSE(configuration.stop.configured);
  ASSERT_EQ(configuration.stop.deceleration.size(), 2u);
  EXPECT_DOUBLE_EQ(configuration.stop.deceleration[0], 0.0);
  EXPECT_DOUBLE_EQ(configuration.stop.stopped_velocity_tolerance[0], 1e-3);
  EXPECT_DOUBLE_EQ(configuration.stop.position_tolerance[0], 1e-3);
  EXPECT_DOUBLE_EQ(configuration.stop.following_error[0], 0.1);
  EXPECT_DOUBLE_EQ(configuration.stop.position_margin[0], 0.0);
  EXPECT_DOUBLE_EQ(configuration.stop.lower[0], -1e12);
  EXPECT_DOUBLE_EQ(configuration.stop.upper[0], 1e12);

  const auto limits = build_command_limits(configuration);
  ASSERT_EQ(limits.size(), 2u);
  EXPECT_EQ(limits[0].name, "joint_1");
  EXPECT_FALSE(limits[0].position_check_enabled);
  EXPECT_FALSE(limits[0].velocity_check_enabled);
  EXPECT_EQ(build_continuous_joints(configuration), (std::vector<bool>{true, true}));
}

TEST(JtacConfigurationTest, stop_arrays_resolve_fallback_and_position_bounds)
{
  JtacConfigurationInput input = base_input(2);
  input.position_min = {-1.0, -2.0};
  input.position_max = {1.0, 2.0};
  input.stop_deceleration = {4.0, 5.0};
  JtacConfiguration configuration;
  ConfigurationError error;
  ASSERT_TRUE(build_jtac_configuration(input, configuration, error)) << error.reason;

  EXPECT_TRUE(configuration.stop.configured);
  EXPECT_DOUBLE_EQ(configuration.stop.deceleration[1], 5.0);
  EXPECT_DOUBLE_EQ(configuration.stop.lower[1], -2.0);
  EXPECT_DOUBLE_EQ(configuration.stop.upper[1], 2.0);
  EXPECT_EQ(build_continuous_joints(configuration), (std::vector<bool>{false, false}));

  const auto limits = build_command_limits(configuration);
  EXPECT_TRUE(limits[1].position_check_enabled);
  EXPECT_DOUBLE_EQ(limits[1].runtime_lower, -2.0);
  EXPECT_DOUBLE_EQ(limits[1].runtime_upper, 2.0);
}

TEST(JtacConfigurationTest, admittance_parameters_use_required_formulas)
{
  JtacConfigurationInput input = base_input(6);
  enable_admittance_fixture(input);
  JtacConfiguration configuration;
  ConfigurationError error;
  ASSERT_TRUE(build_jtac_configuration(input, configuration, error)) << error.reason;

  admittance_controller::AdmittanceParameters parameters;
  ASSERT_TRUE(
    derive_admittance_parameters(configuration.admittance, parameters, error))
    << error.reason;
  for (std::size_t index = 0; index < 6; ++index)
  {
    EXPECT_DOUBLE_EQ(parameters.mass_inv[index], 1.0 / input.admittance_mass[index]);
    EXPECT_DOUBLE_EQ(
      parameters.damping[index],
      2.0 * input.admittance_damping_ratio[index] *
        std::sqrt(input.admittance_mass[index] * input.admittance_stiffness[index]));
    EXPECT_DOUBLE_EQ(parameters.stiffness[index], input.admittance_stiffness[index]);
    EXPECT_DOUBLE_EQ(
      parameters.selected_axes[index],
      input.admittance_selected_axes[index] ? 1.0 : 0.0);
  }
  EXPECT_DOUBLE_EQ(configuration.kinematics.cog_force, 9.81);
  EXPECT_EQ(configuration.kinematics.ft_frame, "ft_frame");
  EXPECT_EQ(configuration.kinematics.inverse_strategy, "kdl");
}

TEST(JtacConfigurationTest, invalid_configuration_reports_stage_and_field)
{
  const auto expect_reject = [](JtacConfigurationInput input,
                                ConfigurationStage stage,
                                const std::string & field) {
      JtacConfiguration configuration;
      ConfigurationError error;
      EXPECT_FALSE(build_jtac_configuration(input, configuration, error));
      EXPECT_EQ(error.stage, stage);
      EXPECT_EQ(error.field, field) << error.reason;
      EXPECT_FALSE(error.reason.empty());
    };

  {
    JtacConfigurationInput input = base_input(2);
    input.joints.clear();
    expect_reject(input, ConfigurationStage::Structure, "joints");
  }
  {
    JtacConfigurationInput input = base_input(2);
    input.max_velocity = {1.0};
    expect_reject(input, ConfigurationStage::Trajectory, "joint_limits");
  }
  {
    JtacConfigurationInput input = base_input(2);
    input.default_goal_position_tolerance_per_joint = {-1.0, 0.1};
    expect_reject(input, ConfigurationStage::Tolerances, "tolerances");
  }
  {
    JtacConfigurationInput input = base_input(2);
    input.control_period_min = 0.1;
    input.control_period_max = 0.05;
    expect_reject(input, ConfigurationStage::Timing, "control_period");
  }
  {
    JtacConfigurationInput input = base_input(2);
    input.stop_deceleration = {1.0};
    expect_reject(input, ConfigurationStage::Stop, "stop.stop_deceleration");
  }
  {
    JtacConfigurationInput input = base_input(2);
    input.ft_freshness_max_age = 0.0;
    expect_reject(input, ConfigurationStage::Ft, "ft_freshness_max_age");
  }
  {
    JtacConfigurationInput input = base_input(2);
    input.force_exit_enabled = true;
    input.force_exit_max_force = {10.0, 0.0, 0.0};
    expect_reject(input, ConfigurationStage::Ft, "force_exit.enabled");
  }
  {
    JtacConfigurationInput input = base_input(6);
    enable_admittance_fixture(input);
    input.admittance_mass[2] = 0.0;
    expect_reject(input, ConfigurationStage::Admittance, "admittance.mass");
  }
  {
    JtacConfigurationInput input = base_input(6);
    enable_admittance_fixture(input);
    input.cog_frame.clear();
    expect_reject(input, ConfigurationStage::Kinematics, "kinematics");
  }
  {
    JtacConfigurationInput input = base_input(6);
    enable_admittance_fixture(input);
    input.cog_position = {0.0, 0.0};
    expect_reject(
      input, ConfigurationStage::Kinematics,
      "gravity_compensation.CoG.pos");
  }
}

TEST(JtacConfigurationTest, six_and_seven_joint_fixtures_resolve_all_arrays)
{
  for (const std::size_t joint_count : {6u, 7u})
  {
    JtacConfigurationInput input = base_input(joint_count);
    input.position_min.assign(joint_count, -1.0);
    input.position_max.assign(joint_count, 1.0);
    input.max_velocity.assign(joint_count, 2.0);
    input.max_acceleration.assign(joint_count, 3.0);
    input.stop_deceleration.assign(joint_count, 4.0);
    input.max_joint_position_offset_array.assign(joint_count, 0.1);
    input.max_joint_velocity_offset_array.assign(joint_count, 0.2);
    input.max_joint_acceleration_offset_array.assign(joint_count, 0.3);
    input.admittance_position_margin.assign(joint_count, 0.01);
    input.admittance_max_velocity.assign(joint_count, 1.0);
    input.admittance_max_acceleration.assign(joint_count, 2.0);

    JtacConfiguration configuration;
    ConfigurationError error;
    ASSERT_TRUE(build_jtac_configuration(input, configuration, error))
      << "joints=" << joint_count << " " << error.field << " " << error.reason;
    EXPECT_EQ(configuration.joints.size(), joint_count);
    EXPECT_EQ(configuration.stop.deceleration.size(), joint_count);
    EXPECT_EQ(configuration.admittance.position_offset.per_joint.size(), joint_count);

    const auto limits = build_command_limits(configuration);
    ASSERT_EQ(limits.size(), joint_count);
    EXPECT_TRUE(limits.back().position_check_enabled);
    EXPECT_TRUE(limits.back().velocity_check_enabled);
    EXPECT_TRUE(limits.back().acceleration_check_enabled);
  }
}

TEST(JtacConfigurationTest, capacity_limit_accepts_sixteen_and_rejects_seventeen)
{
  JtacConfiguration configuration;
  ConfigurationError error;
  ASSERT_TRUE(build_jtac_configuration(
    base_input(kMaxJtacJoints), configuration, error))
    << error.field << ": " << error.reason;
  EXPECT_EQ(configuration.joints.size(), kMaxJtacJoints);
  EXPECT_TRUE(validate_jtac_configuration(configuration, error));

  EXPECT_FALSE(build_jtac_configuration(
    base_input(kMaxJtacJoints + 1), configuration, error));
  EXPECT_EQ(error.stage, ConfigurationStage::Structure);
  EXPECT_EQ(error.field, "joints");
}

TEST(JtacConfigurationTest, direct_validation_rejects_modified_configuration)
{
  JtacConfiguration valid;
  ConfigurationError error;
  ASSERT_TRUE(build_jtac_configuration(base_input(2), valid, error));
  EXPECT_TRUE(validate_jtac_configuration(valid, error));

  const auto expect_reject = [](
                                JtacConfiguration configuration,
                                ConfigurationStage stage,
                                const std::string & field) {
      ConfigurationError validation_error;
      EXPECT_FALSE(validate_jtac_configuration(configuration, validation_error));
      EXPECT_EQ(validation_error.stage, stage);
      EXPECT_EQ(validation_error.field, field) << validation_error.reason;
      EXPECT_FALSE(validation_error.reason.empty());
    };

  {
    JtacConfiguration configuration = valid;
    configuration.timing.start_velocity_tolerance =
      std::numeric_limits<double>::quiet_NaN();
    expect_reject(
      configuration, ConfigurationStage::Timing, "start_velocity_tolerance");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.timing.control_period_min = 0.2;
    configuration.timing.control_period_max = 0.1;
    expect_reject(configuration, ConfigurationStage::Timing, "control_period");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.ft.freshness_max_age =
      std::numeric_limits<double>::infinity();
    expect_reject(
      configuration, ConfigurationStage::Ft, "ft_freshness_max_age");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.joints[1] = configuration.joints[0];
    expect_reject(configuration, ConfigurationStage::Structure, "joints");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.joint_limits.max_velocity = {1.0};
    expect_reject(
      configuration, ConfigurationStage::Trajectory, "joint_limits");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.joint_limits.position_min = {0.5, 0.0};
    configuration.joint_limits.position_max = {0.1, 1.0};
    expect_reject(
      configuration, ConfigurationStage::Stop, "position_min/position_max");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.joint_limits.position_min = {-1.0, -1.0};
    expect_reject(
      configuration, ConfigurationStage::Stop, "position_min/position_max");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.stop.configured = true;
    configuration.stop.deceleration.clear();
    expect_reject(
      configuration, ConfigurationStage::Stop, "stop.stop_deceleration");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.stop.lower = {-1.0, -1.0};
    configuration.stop.upper.clear();
    expect_reject(
      configuration, ConfigurationStage::Stop, "stop.lower/stop.upper");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.stop.timeout = 0.0;
    expect_reject(configuration, ConfigurationStage::Stop, "stop.stop_timeout");
  }
  {
    JtacConfiguration configuration = valid;
    configuration.joints.resize(kMaxJtacJoints + 1);
    expect_reject(configuration, ConfigurationStage::Structure, "joints");
  }
}

TEST(JtacConfigurationTest, admittance_source_selects_validation_scope)
{
  JtacConfigurationInput inline_input = base_input(2);
  enable_admittance_fixture(inline_input);
  JtacConfiguration configuration;
  ConfigurationError error;
  ASSERT_TRUE(build_jtac_configuration(inline_input, configuration, error))
    << error.field << ": " << error.reason;
  EXPECT_EQ(
    configuration.admittance_source, AdmittanceConfigurationSource::Inline);
  EXPECT_TRUE(validate_jtac_configuration(configuration, error));

  configuration.admittance.mass[0] =
    std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_jtac_configuration(configuration, error));
  EXPECT_EQ(error.stage, ConfigurationStage::Admittance);
  EXPECT_EQ(error.field, "admittance.mass");

  // 注入模式不要求本结构携带导纳数值/运动学字段。
  JtacConfigurationInput injected_input = base_input(2);
  injected_input.enable_admittance = true;
  injected_input.admittance_parameters_external = true;
  ASSERT_TRUE(build_jtac_configuration(injected_input, configuration, error))
    << error.field << ": " << error.reason;
  EXPECT_EQ(
    configuration.admittance_source, AdmittanceConfigurationSource::Injected);
  EXPECT_TRUE(validate_jtac_configuration(configuration, error));
}

TEST(JtacConfigurationTest, correction_limit_arrays_use_strict_positive_rule)
{
  const auto build = [](const std::vector<double> & offsets,
                        double scalar, bool enabled) {
      JtacConfigurationInput input = base_input(2);
      enable_admittance_fixture(input);
      input.max_joint_position_offset_array = offsets;
      input.max_joint_position_offset = scalar;
      input.position_offset_limit_enabled = enabled;
      JtacConfiguration configuration;
      ConfigurationError error;
      const bool ok =
        build_jtac_configuration(input, configuration, error);
      return std::make_pair(ok, error);
    };

  // 非空数组：每项有限且严格大于零。
  {
    const auto [ok, error] = build({0.1, 0.2}, 0.0, true);
    EXPECT_TRUE(ok) << error.field << ": " << error.reason;
  }
  for (const std::vector<double> & offsets : {
      std::vector<double>{0.1, 0.0},
      std::vector<double>{0.1, -0.1},
      std::vector<double>{0.1, std::numeric_limits<double>::quiet_NaN()},
      std::vector<double>{0.1, std::numeric_limits<double>::infinity()},
      std::vector<double>{0.1}})
  {
    const auto [ok, error] = build(offsets, 0.0, true);
    EXPECT_FALSE(ok);
    EXPECT_EQ(error.stage, ConfigurationStage::Admittance);
    EXPECT_EQ(error.field, "admittance.max_joint_position_offset");
  }

  // 启用标志关闭只跳过运行时保护，不改变配置合法性。
  {
    const auto [ok, error] = build({0.1, 0.0}, 0.0, false);
    EXPECT_FALSE(ok);
    EXPECT_EQ(error.field, "admittance.max_joint_position_offset");
  }

  // 空数组：正标量或零标量回退；负标量统一拒绝。
  EXPECT_TRUE(build({}, 0.5, true).first);
  EXPECT_TRUE(build({}, 0.0, true).first);
  {
    const auto [ok, error] = build({}, -0.1, true);
    EXPECT_FALSE(ok);
    EXPECT_EQ(error.field, "admittance.max_joint_position_offset");
  }

  // 步长限制保持原有非负语义，本次不改动。
  {
    JtacConfigurationInput input = base_input(2);
    enable_admittance_fixture(input);
    input.max_joint_position_step_array = {0.1, 0.0};
    JtacConfiguration configuration;
    ConfigurationError error;
    EXPECT_TRUE(build_jtac_configuration(input, configuration, error))
      << error.field << ": " << error.reason;
    EXPECT_EQ(
      configuration.admittance.position_step.per_joint,
      (std::vector<double>{0.1, 0.0}));
  }
}

TEST(JtacConfigurationTest, negative_damping_ratio_is_rejected_everywhere)
{
  // 原始输入规则：有限且非负。
  {
    JtacConfigurationInput input = base_input(2);
    enable_admittance_fixture(input);
    input.admittance_damping_ratio[0] = -0.1;
    JtacConfiguration configuration;
    ConfigurationError error;
    EXPECT_FALSE(build_jtac_configuration(input, configuration, error));
    EXPECT_EQ(error.stage, ConfigurationStage::Admittance);
    EXPECT_EQ(error.field, "admittance.damping_ratio");
  }

  // 直接构造最终配置也走同一验证器。
  {
    JtacConfigurationInput input = base_input(2);
    enable_admittance_fixture(input);
    JtacConfiguration configuration;
    ConfigurationError error;
    ASSERT_TRUE(build_jtac_configuration(input, configuration, error))
      << error.field << ": " << error.reason;
    configuration.admittance.damping_ratio[0] = -0.1;
    EXPECT_FALSE(validate_jtac_configuration(configuration, error));
    EXPECT_EQ(error.stage, ConfigurationStage::Admittance);
    EXPECT_EQ(error.field, "admittance.damping_ratio");
  }

  // 参数派生入口同样拒绝负数，不能从旧配置构造出非法参数。
  {
    JtacConfigurationInput input = base_input(2);
    enable_admittance_fixture(input);
    JtacConfiguration configuration;
    ConfigurationError error;
    ASSERT_TRUE(build_jtac_configuration(input, configuration, error))
      << error.field << ": " << error.reason;
    configuration.admittance.damping_ratio[0] = -0.1;
    admittance_controller::AdmittanceParameters parameters;
    EXPECT_FALSE(derive_admittance_parameters(
      configuration.admittance, parameters, error));
    EXPECT_EQ(error.stage, ConfigurationStage::Admittance);
    EXPECT_EQ(error.field, "admittance.damping_ratio");
  }
}

TEST(CycleClockTest, validates_period_and_detects_rollback_and_duplicate)
{
  CycleClockState state;
  CycleClockResult result = advance_cycle_clock(
    CycleClockInput{0.01, 100, 1000, false, 50}, 0.0, 0.0, state);
  EXPECT_EQ(result.status, CycleClockStatus::Ok);
  EXPECT_EQ(result.clock.cycle_index, 1u);

  result = advance_cycle_clock(
    CycleClockInput{0.0, 200, 2000, false, 60}, 0.0, 0.0, state);
  EXPECT_EQ(result.status, CycleClockStatus::InvalidPeriod);
  EXPECT_EQ(state.cycle_index, 1u);

  result = advance_cycle_clock(
    CycleClockInput{0.01, 200, 2000, false, 60}, 0.02, 0.0, state);
  EXPECT_EQ(result.status, CycleClockStatus::PeriodBelowMinimum);
  result = advance_cycle_clock(
    CycleClockInput{0.03, 200, 2000, false, 60}, 0.0, 0.02, state);
  EXPECT_EQ(result.status, CycleClockStatus::PeriodAboveMaximum);

  result = advance_cycle_clock(
    CycleClockInput{0.01, 90, 3000, false, 60}, 0.0, 0.0, state);
  EXPECT_EQ(result.status, CycleClockStatus::ClockRolledBack);
  result = advance_cycle_clock(
    CycleClockInput{0.01, 100, 4000, false, 60}, 0.0, 0.0, state);
  EXPECT_EQ(result.status, CycleClockStatus::ClockNotAdvanced);

  result = advance_cycle_clock(
    CycleClockInput{0.01, 200, 5000, true, 70}, 0.0, 0.0, state);
  EXPECT_EQ(result.status, CycleClockStatus::Ok);
  EXPECT_TRUE(result.clock.scheduled_start_present);
  EXPECT_EQ(result.clock.scheduled_start_ns, 5000);
  EXPECT_EQ(result.clock.monotonic_receive_ns, 70);
}

TEST(CycleClockTest, freshness_boundaries_and_monotonic_age)
{
  FtFreshnessSample sample{1.0, 0.1, 7.0};
  EXPECT_EQ(evaluate_ft_freshness(sample, 0.5), FtFreshnessStatus::Fresh);
  sample.age_seconds = 0.5;
  EXPECT_EQ(evaluate_ft_freshness(sample, 0.5), FtFreshnessStatus::Fresh);
  sample.age_seconds = 0.500001;
  EXPECT_EQ(evaluate_ft_freshness(sample, 0.5), FtFreshnessStatus::Stale);
  sample.age_seconds = -1.0;
  EXPECT_EQ(evaluate_ft_freshness(sample, 0.5), FtFreshnessStatus::UnknownAge);
  sample.age_seconds = 0.1;
  sample.valid = 0.0;
  EXPECT_EQ(evaluate_ft_freshness(sample, 0.5), FtFreshnessStatus::InvalidFlag);
  sample.valid = 1.0;
  sample.sequence = -1.0;
  EXPECT_EQ(
    evaluate_ft_freshness(sample, 0.5), FtFreshnessStatus::InvalidSequence);
  sample.sequence = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(evaluate_ft_freshness(sample, 0.5), FtFreshnessStatus::NonFinite);

  double age = -1.0;
  EXPECT_TRUE(monotonic_age_seconds(1500000000, 1000000000, age));
  EXPECT_DOUBLE_EQ(age, 0.5);
  EXPECT_TRUE(monotonic_age_seconds(900000000, 1000000000, age));
  EXPECT_DOUBLE_EQ(age, 0.0);
  EXPECT_FALSE(monotonic_age_seconds(-1, 1000000000, age));
}

}  // namespace

TEST(JtacConfigurationTest, old_style_resolution_matches_pure_config_per_field)
{
  // 用原控制器的解析规则独立计算期望值，再与纯配置逐字段比较。
  for (const std::size_t joint_count : {6u, 7u})
  {
    JtacConfigurationInput input = base_input(joint_count);
    input.position_min.assign(joint_count, -0.5);
    input.position_max.assign(joint_count, 0.5);
    input.max_velocity.assign(joint_count, 1.5);
    input.max_acceleration.assign(joint_count, 2.5);
    input.stop_deceleration.assign(joint_count, 3.5);
    input.stopped_velocity_tolerance.assign(joint_count, 0.004);
    input.stop_position_tolerance.assign(joint_count, 0.005);
    input.stop_following_error.assign(joint_count, 0.006);
    input.stop_position_margin.assign(joint_count, 0.007);
    input.default_path_position_tolerance_per_joint.assign(joint_count, 0.02);
    input.default_goal_position_tolerance_per_joint.assign(joint_count, 0.03);
    input.default_goal_velocity_tolerance_per_joint.assign(joint_count, 0.04);
    input.following_position_tolerance_per_joint.assign(joint_count, 0.05);
    input.completion_position_tolerance_per_joint.assign(joint_count, 0.06);
    input.completion_velocity_tolerance_per_joint.assign(joint_count, 0.07);

    JtacConfiguration configuration;
    ConfigurationError error;
    ASSERT_TRUE(build_jtac_configuration(input, configuration, error))
      << "joints=" << joint_count << " " << error.field << " " << error.reason;

    EXPECT_EQ(configuration.joints, input.joints);
    EXPECT_EQ(configuration.joint_limits.position_min, input.position_min);
    EXPECT_EQ(configuration.joint_limits.position_max, input.position_max);
    EXPECT_EQ(configuration.joint_limits.max_velocity, input.max_velocity);
    EXPECT_EQ(configuration.joint_limits.max_acceleration, input.max_acceleration);
    EXPECT_EQ(
      configuration.joint_limits.max_points,
      static_cast<std::size_t>(input.max_trajectory_points));
    EXPECT_DOUBLE_EQ(
      configuration.joint_limits.endpoint_velocity_tolerance,
      input.endpoint_velocity_tolerance);
    EXPECT_DOUBLE_EQ(
      configuration.tolerance_defaults.path_position,
      input.default_path_position_tolerance);
    EXPECT_EQ(
      configuration.tolerance_defaults.path_position_per_joint,
      input.default_path_position_tolerance_per_joint);
    EXPECT_EQ(
      configuration.tolerance_defaults.goal_position_per_joint,
      input.default_goal_position_tolerance_per_joint);
    EXPECT_EQ(
      configuration.tolerance_defaults.goal_velocity_per_joint,
      input.default_goal_velocity_tolerance_per_joint);
    EXPECT_EQ(
      configuration.tolerance_defaults.following_position_per_joint,
      input.following_position_tolerance_per_joint);
    EXPECT_EQ(
      configuration.tolerance_defaults.completion_position_per_joint,
      input.completion_position_tolerance_per_joint);
    EXPECT_EQ(
      configuration.tolerance_defaults.completion_velocity_per_joint,
      input.completion_velocity_tolerance_per_joint);

    EXPECT_TRUE(configuration.stop.configured);
    EXPECT_EQ(configuration.stop.deceleration, input.stop_deceleration);
    EXPECT_EQ(
      configuration.stop.stopped_velocity_tolerance,
      input.stopped_velocity_tolerance);
    EXPECT_EQ(
      configuration.stop.position_tolerance, input.stop_position_tolerance);
    EXPECT_EQ(configuration.stop.following_error, input.stop_following_error);
    EXPECT_EQ(configuration.stop.position_margin, input.stop_position_margin);
    EXPECT_EQ(configuration.stop.lower, input.position_min);
    EXPECT_EQ(configuration.stop.upper, input.position_max);

    const auto limits = build_command_limits(configuration);
    ASSERT_EQ(limits.size(), joint_count);
    for (std::size_t joint = 0; joint < joint_count; ++joint)
    {
      EXPECT_EQ(limits[joint].name, input.joints[joint]);
      EXPECT_TRUE(limits[joint].position_check_enabled);
      EXPECT_DOUBLE_EQ(limits[joint].runtime_lower, input.position_min[joint]);
      EXPECT_DOUBLE_EQ(limits[joint].runtime_upper, input.position_max[joint]);
      EXPECT_TRUE(limits[joint].velocity_check_enabled);
      EXPECT_DOUBLE_EQ(limits[joint].max_velocity, input.max_velocity[joint]);
      EXPECT_TRUE(limits[joint].acceleration_check_enabled);
      EXPECT_DOUBLE_EQ(
        limits[joint].max_acceleration, input.max_acceleration[joint]);
    }
    EXPECT_EQ(
      build_continuous_joints(configuration),
      std::vector<bool>(joint_count, false));
  }
}

TEST(JtacConfigurationTest, failed_build_does_not_leave_partial_configuration)
{
  JtacConfiguration configuration;
  configuration.joints = {"stale"};
  configuration.joint_limits.max_points = 123;
  JtacConfigurationInput input = base_input(2);
  input.stop_deceleration = {1.0};  // 长度错误
  ConfigurationError error;
  EXPECT_FALSE(build_jtac_configuration(input, configuration, error));
  EXPECT_EQ(error.stage, ConfigurationStage::Stop);
  // 失败后必须显式清空，不能保留上一次的“已配置”内容。
  EXPECT_TRUE(configuration.joints.empty());
  EXPECT_EQ(configuration.joint_limits.max_points, 10000u);
}
