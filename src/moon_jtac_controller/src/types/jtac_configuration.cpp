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

#include "moon_jtac_controller/types/jtac_configuration.hpp"

#include "admittance_controller/admittance_limit_rule.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <utility>

namespace moon_jtac_controller
{
namespace
{
bool finite_nonnegative(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

bool fail(
  ConfigurationStage stage, const std::string & field, const std::string & reason,
  ConfigurationError & error)
{
  error.stage = stage;
  error.field = field;
  error.reason = reason;
  return false;
}

bool array_size_valid(const std::vector<double> & values, std::size_t joint_count)
{
  return values.empty() || values.size() == joint_count;
}

bool finite_array(const std::vector<double> & values, bool nonnegative)
{
  return std::all_of(
    values.begin(), values.end(), [nonnegative](double value) {
      return std::isfinite(value) && (!nonnegative || value >= 0.0);
    });
}

bool resolve_override(
  ConfigurationStage stage, const std::string & field, bool enabled,
  double legacy_scalar, const std::vector<double> & per_joint,
  std::size_t joint_count, bool strict_positive_array,
  JointScalarOverride & resolved, ConfigurationError & error)
{
  if (strict_positive_array)
  {
    // 三个逐关节修正限值与运行模块共用同一规则：数组项严格为正。
    admittance_controller::AdmittanceLimitRuleError rule_error;
    if (!admittance_controller::validate_admittance_limit(
          per_joint, legacy_scalar, joint_count, rule_error))
    {
      switch (rule_error.kind)
      {
        case admittance_controller::AdmittanceLimitRuleErrorKind::InvalidScalar:
          return fail(stage, field, "legacy 标量必须为有限非负数", error);
        case admittance_controller::AdmittanceLimitRuleErrorKind::ArrayLengthMismatch:
          return fail(stage, field, "逐关节数组长度必须为空或等于关节数", error);
        case admittance_controller::AdmittanceLimitRuleErrorKind::InvalidArrayValue:
          return fail(stage, field, "逐关节数组每项必须为有限正数", error);
        case admittance_controller::AdmittanceLimitRuleErrorKind::None:
          break;
      }
      return fail(stage, field, "修正限值无效", error);
    }
  }
  else
  {
    // 步长限制保留原有零值/非负语义，本次不改动。
    if (!finite_nonnegative(legacy_scalar))
    {
      return fail(stage, field, "legacy 标量必须为有限非负数", error);
    }
    if (!array_size_valid(per_joint, joint_count))
    {
      return fail(stage, field, "逐关节数组长度必须为空或等于关节数", error);
    }
    if (!finite_array(per_joint, true))
    {
      return fail(stage, field, "逐关节数组必须为有限非负数", error);
    }
  }
  resolved.enabled = enabled;
  resolved.legacy_scalar = legacy_scalar;
  resolved.per_joint = per_joint;
  return true;
}

bool resolve_stop_array(
  const std::vector<double> & source, std::vector<double> & target,
  std::size_t joint_count, double fallback, bool strictly_positive,
  const std::string & field, ConfigurationError & error)
{
  if (source.empty())
  {
    target.assign(joint_count, fallback);
    return true;
  }
  if (source.size() != joint_count)
  {
    return fail(
      ConfigurationStage::Stop, field, "数组长度必须等于关节数", error);
  }
  for (double value : source)
  {
    if (
      !std::isfinite(value) ||
      (strictly_positive ? value <= 0.0 : value < 0.0))
    {
      return fail(
        ConfigurationStage::Stop, field,
        strictly_positive ? "每项必须为有限正数" : "每项必须为有限非负数", error);
    }
  }
  target = source;
  return true;
}

bool read_force_thresholds(
  const std::vector<double> & values, std::array<double, 3> & thresholds,
  const std::string & field, ConfigurationError & error)
{
  thresholds.fill(0.0);
  if (values.empty())
  {
    return true;
  }
  if (values.size() != thresholds.size())
  {
    return fail(
      ConfigurationStage::Ft, field, "必须为空或恰好 3 项（x,y,z）", error);
  }
  for (std::size_t index = 0; index < values.size(); ++index)
  {
    if (!finite_nonnegative(values[index]))
    {
      return fail(
        ConfigurationStage::Ft, field, "每项必须为有限非负数", error);
    }
    thresholds[index] = values[index];
  }
  return true;
}

bool read_law_vector(
  const std::vector<double> & values, std::array<double, 6> & target,
  bool strictly_positive, const std::string & field, ConfigurationError & error)
{
  if (values.size() != target.size())
  {
    return fail(
      ConfigurationStage::Admittance, field, "必须恰好 6 项", error);
  }
  for (std::size_t index = 0; index < values.size(); ++index)
  {
    if (
      !std::isfinite(values[index]) ||
      (strictly_positive ? values[index] <= 0.0 : values[index] < 0.0))
    {
      return fail(
        ConfigurationStage::Admittance, field,
        strictly_positive ? "每项必须为有限正数" : "每项必须为有限非负数", error);
    }
    target[index] = values[index];
  }
  return true;
}
}  // namespace

bool build_jtac_configuration(
  const JtacConfigurationInput & input, JtacConfiguration & configuration,
  ConfigurationError & error)
{
  error = ConfigurationError{};
  configuration = JtacConfiguration{};

  // ---- 结构 ---------------------------------------------------------------
  if (input.joints.empty())
  {
    return fail(
      ConfigurationStage::Structure, "joints", "至少需要一个受控关节", error);
  }
  std::set<std::string> joint_set;
  for (const auto & joint : input.joints)
  {
    if (joint.empty())
    {
      return fail(
        ConfigurationStage::Structure, "joints", "关节名不能为空", error);
    }
    if (!joint_set.insert(joint).second)
    {
      return fail(
        ConfigurationStage::Structure, "joints", "关节名不能重复", error);
    }
  }
  const auto contains = [](const std::vector<std::string> & values, const char * value) {
      return std::find(values.begin(), values.end(), value) != values.end();
    };
  if (!contains(input.command_interfaces, "position"))
  {
    return fail(
      ConfigurationStage::Structure, "command_interfaces",
      "第一版只支持 position 命令接口", error);
  }
  if (!contains(input.state_interfaces, "position"))
  {
    return fail(
      ConfigurationStage::Structure, "state_interfaces",
      "第一版要求 position 状态接口", error);
  }
  if (!finite_nonnegative(input.alpha) || input.alpha <= 0.0)
  {
    return fail(
      ConfigurationStage::Structure, "alpha", "alpha 必须是有限正数", error);
  }
  const std::size_t joint_count = input.joints.size();

  // ---- 轨迹限值 -----------------------------------------------------------
  if (
    !array_size_valid(input.position_min, joint_count) ||
    !array_size_valid(input.position_max, joint_count) ||
    !array_size_valid(input.max_velocity, joint_count) ||
    !array_size_valid(input.max_acceleration, joint_count))
  {
    return fail(
      ConfigurationStage::Trajectory, "joint_limits",
      "关节限值数组长度必须为空或等于关节数", error);
  }
  if (
    !finite_array(input.position_min, false) ||
    !finite_array(input.position_max, false) ||
    !finite_array(input.max_velocity, true) ||
    !finite_array(input.max_acceleration, true))
  {
    return fail(
      ConfigurationStage::Trajectory, "joint_limits",
      "关节限值必须是有限数，速度和加速度上限必须非负", error);
  }
  if (input.max_trajectory_points <= 0)
  {
    return fail(
      ConfigurationStage::Trajectory, "max_trajectory_points",
      "轨迹点数上限必须为正", error);
  }
  if (
    !std::isfinite(input.max_trajectory_duration) ||
    input.max_trajectory_duration <= 0.0)
  {
    return fail(
      ConfigurationStage::Trajectory, "max_trajectory_duration",
      "轨迹时长上限必须为有限正数", error);
  }
  if (!finite_nonnegative(input.endpoint_velocity_tolerance))
  {
    return fail(
      ConfigurationStage::Trajectory, "endpoint_velocity_tolerance",
      "末端速度容差必须为有限非负数", error);
  }

  // ---- 容差 ---------------------------------------------------------------
  if (
    !finite_nonnegative(input.default_path_position_tolerance) ||
    !finite_nonnegative(input.default_goal_position_tolerance) ||
    !finite_nonnegative(input.default_goal_velocity_tolerance) ||
    !finite_nonnegative(input.following_position_tolerance) ||
    !finite_nonnegative(input.completion_position_tolerance) ||
    !finite_nonnegative(input.completion_velocity_tolerance))
  {
    return fail(
      ConfigurationStage::Tolerances, "tolerances",
      "默认容差必须为有限非负数", error);
  }
  const std::vector<double> * tolerance_arrays[] = {
    &input.default_path_position_tolerance_per_joint,
    &input.default_goal_position_tolerance_per_joint,
    &input.default_goal_velocity_tolerance_per_joint,
    &input.following_position_tolerance_per_joint,
    &input.completion_position_tolerance_per_joint,
    &input.completion_velocity_tolerance_per_joint,
  };
  for (const auto * values : tolerance_arrays)
  {
    if (!array_size_valid(*values, joint_count) || !finite_array(*values, true))
    {
      return fail(
        ConfigurationStage::Tolerances, "tolerances",
        "逐关节默认容差长度必须为空或等于关节数，且为有限非负数", error);
    }
  }

  // ---- 周期与时间 ---------------------------------------------------------
  const std::pair<const char *, double> timing_values[] = {
    {"start_position_tolerance", input.start_position_tolerance},
    {"start_velocity_tolerance", input.start_velocity_tolerance},
    {"goal_start_lateness_tolerance", input.goal_start_lateness_tolerance},
    {"control_period.min", input.control_period_min},
    {"control_period.max", input.control_period_max},
    {"goal_completion_timeout", input.goal_completion_timeout},
    {"feedback_rate_hz", input.feedback_rate_hz},
    {"diagnostic_rate_hz", input.diagnostic_rate_hz},
  };
  for (const auto & value : timing_values)
  {
    if (!finite_nonnegative(value.second))
    {
      return fail(
        ConfigurationStage::Timing, value.first,
        "必须为有限非负数", error);
    }
  }
  if (
    input.control_period_min > 0.0 && input.control_period_max > 0.0 &&
    input.control_period_min > input.control_period_max)
  {
    return fail(
      ConfigurationStage::Timing, "control_period",
      "最小周期不能大于最大周期", error);
  }

  // ---- 停止 ---------------------------------------------------------------
  JtacConfiguration::Stop stop;
  stop.configured = !input.stop_deceleration.empty();
  if (
    !resolve_stop_array(
      input.stop_deceleration, stop.deceleration, joint_count, 0.0, true,
      "stop.stop_deceleration", error) ||
    !resolve_stop_array(
      input.stopped_velocity_tolerance, stop.stopped_velocity_tolerance,
      joint_count, 1e-3, false, "stop.stopped_velocity_tolerance", error) ||
    !resolve_stop_array(
      input.stop_position_tolerance, stop.position_tolerance, joint_count, 1e-3,
      false, "stop.stop_position_tolerance", error) ||
    !resolve_stop_array(
      input.stop_following_error, stop.following_error, joint_count, 0.1, false,
      "stop.stop_following_error", error) ||
    !resolve_stop_array(
      input.stop_position_margin, stop.position_margin, joint_count, 0.0, false,
      "stop.stop_position_margin", error))
  {
    return false;
  }
  if (!finite_nonnegative(input.stop_settle_duration))
  {
    return fail(
      ConfigurationStage::Stop, "stop.stop_settle_duration",
      "必须为有限非负数", error);
  }
  if (!std::isfinite(input.stop_timeout) || input.stop_timeout <= 0.0)
  {
    return fail(
      ConfigurationStage::Stop, "stop.stop_timeout", "必须为有限正数", error);
  }
  stop.settle_duration = input.stop_settle_duration;
  stop.timeout = input.stop_timeout;
  stop.lower.assign(joint_count, -1e12);
  stop.upper.assign(joint_count, 1e12);
  if (!input.position_min.empty() && !input.position_max.empty())
  {
    for (std::size_t joint = 0; joint < joint_count; ++joint)
    {
      if (input.position_min[joint] > input.position_max[joint])
      {
        return fail(
          ConfigurationStage::Stop, "position_min/position_max",
          "位置下界不能大于上界", error);
      }
      stop.lower[joint] = input.position_min[joint];
      stop.upper[joint] = input.position_max[joint];
    }
  }

  // ---- FT / 力退出 --------------------------------------------------------
  JtacConfiguration::Ft ft;
  if (!std::isfinite(input.ft_freshness_max_age) ||
    input.ft_freshness_max_age <= 0.0)
  {
    return fail(
      ConfigurationStage::Ft, "ft_freshness_max_age",
      "必须为有限正数", error);
  }
  ft.freshness_max_age = input.ft_freshness_max_age;
  ft.force_exit_enabled = input.force_exit_enabled;
  if (
    !read_force_thresholds(
      input.force_exit_max_force, ft.force_exit_max_force,
      "force_exit.max_force", error) ||
    !read_force_thresholds(
      input.force_exit_max_torque, ft.force_exit_max_torque,
      "force_exit.max_torque", error))
  {
    return false;
  }
  if (input.force_exit_enabled)
  {
    if (!input.enable_admittance)
    {
      return fail(
        ConfigurationStage::Ft, "force_exit.enabled",
        "需要 enable_admittance=true 和有效 FT 输入", error);
    }
    const bool any = std::any_of(
      ft.force_exit_max_force.begin(), ft.force_exit_max_force.end(),
      [](double value) { return value > 0.0; }) ||
      std::any_of(
        ft.force_exit_max_torque.begin(), ft.force_exit_max_torque.end(),
        [](double value) { return value > 0.0; });
    if (!any)
    {
      return fail(
        ConfigurationStage::Ft, "force_exit",
        "启用力退出时至少需要一个非零阈值", error);
    }
  }

  // ---- 导纳 ---------------------------------------------------------------
  JtacConfiguration::Admittance admittance;
  JtacConfiguration::Kinematics kinematics;
  if (input.admittance_parameters_external)
  {
    // 导纳数值与运动学字段由注入的导纳运行对象自行校验/持有；
    // 纯核心只消费 JTAC 顶层结构，不在这里复制第二份参数解析。
  }
  else
  {
    if (
      input.admittance_selected_axes.size() != 6 ||
      input.admittance_mass.size() != 6 ||
      input.admittance_damping_ratio.size() != 6 ||
      input.admittance_stiffness.size() != 6)
    {
      if (input.enable_admittance)
      {
        return fail(
          ConfigurationStage::Admittance, "admittance",
          "selected_axes/mass/damping_ratio/stiffness 必须各 6 项", error);
      }
    } else
    {
      for (std::size_t index = 0; index < 6; ++index)
      {
        admittance.selected_axes[index] = input.admittance_selected_axes[index];
      }
      if (!read_law_vector(
          input.admittance_mass, admittance.mass, true, "admittance.mass", error) ||
        !read_law_vector(
          input.admittance_damping_ratio, admittance.damping_ratio, false,
          "admittance.damping_ratio", error) ||
        !read_law_vector(
          input.admittance_stiffness, admittance.stiffness, false,
          "admittance.stiffness", error))
      {
        return false;
      }
    }
    if (!finite_nonnegative(input.admittance_joint_damping))
    {
      return fail(
        ConfigurationStage::Admittance, "admittance.joint_damping",
        "必须为有限非负数", error);
    }
    admittance.joint_damping = input.admittance_joint_damping;
    if (
      !resolve_override(
        ConfigurationStage::Admittance, "admittance.max_joint_position_offset",
        input.position_offset_limit_enabled, input.max_joint_position_offset,
        input.max_joint_position_offset_array, joint_count, true,
        admittance.position_offset, error) ||
      !resolve_override(
        ConfigurationStage::Admittance, "admittance.max_joint_velocity_offset",
        input.velocity_offset_limit_enabled, input.max_joint_velocity_offset,
        input.max_joint_velocity_offset_array, joint_count, true,
        admittance.velocity_offset, error) ||
      !resolve_override(
        ConfigurationStage::Admittance, "admittance.max_joint_acceleration_offset",
        input.acceleration_offset_limit_enabled, input.max_joint_acceleration_offset,
        input.max_joint_acceleration_offset_array, joint_count, true,
        admittance.acceleration_offset, error) ||
      !resolve_override(
        ConfigurationStage::Admittance, "admittance.max_joint_position_step",
        input.position_step_limit_enabled, input.max_joint_position_step,
        input.max_joint_position_step_array, joint_count, false,
        admittance.position_step, error) ||
      !resolve_override(
        ConfigurationStage::Admittance, "admittance.max_joint_velocity_step",
        input.velocity_step_limit_enabled, input.max_joint_velocity_step,
        input.max_joint_velocity_step_array, joint_count, false,
        admittance.velocity_step, error))
    {
      return false;
    }
    admittance.position_limit_enabled = input.admittance_position_limit_enabled;
    admittance.velocity_limit_enabled = input.admittance_velocity_limit_enabled;
    admittance.acceleration_limit_enabled =
      input.admittance_acceleration_limit_enabled;
    if (
      !array_size_valid(input.admittance_position_margin, joint_count) ||
      !array_size_valid(input.admittance_max_velocity, joint_count) ||
      !array_size_valid(input.admittance_max_acceleration, joint_count) ||
      !finite_array(input.admittance_position_margin, true) ||
      !finite_array(input.admittance_max_velocity, true) ||
      !finite_array(input.admittance_max_acceleration, true))
    {
      return fail(
        ConfigurationStage::Admittance, "admittance.joint_limits",
        "逐关节限值长度必须为空或等于关节数，且为有限非负数", error);
    }
    admittance.position_margin = input.admittance_position_margin;
    admittance.max_velocity = input.admittance_max_velocity;
    admittance.max_acceleration = input.admittance_max_acceleration;

    kinematics.plugin_package = input.kinematics_plugin_package;
    kinematics.plugin_name = input.kinematics_plugin_name;
    kinematics.base_frame = input.kinematics_base_frame;
    kinematics.tip_frame = input.kinematics_tip_frame;
    kinematics.ft_frame = input.ft_frame;
    kinematics.control_frame = input.control_frame;
    kinematics.world_frame = input.world_frame;
    kinematics.cog_frame = input.cog_frame;
    kinematics.alpha = input.kinematics_alpha;
    kinematics.cog_force = input.cog_force;
    kinematics.model_digest = input.model_digest;
    kinematics.inverse_strategy = input.inverse_strategy;
    if (input.enable_admittance)
    {
      if (
        kinematics.plugin_package.empty() || kinematics.plugin_name.empty() ||
        kinematics.tip_frame.empty() || kinematics.ft_frame.empty() ||
        kinematics.control_frame.empty() || kinematics.world_frame.empty() ||
        kinematics.cog_frame.empty())
      {
        return fail(
          ConfigurationStage::Kinematics, "kinematics",
          "启用导纳时必须提供插件、tip/FT/control/world/CoG frame", error);
      }
      if (!std::isfinite(kinematics.alpha) || kinematics.alpha <= 0.0)
      {
        return fail(
          ConfigurationStage::Kinematics, "kinematics.alpha",
          "必须为有限正数", error);
      }
      if (input.cog_position.size() != 3)
      {
        return fail(
          ConfigurationStage::Kinematics, "gravity_compensation.CoG.pos",
          "必须恰好 3 项", error);
      }
      for (std::size_t index = 0; index < 3; ++index)
      {
        if (!std::isfinite(input.cog_position[index]))
        {
          return fail(
            ConfigurationStage::Kinematics, "gravity_compensation.CoG.pos",
            "每项必须为有限数", error);
        }
        kinematics.cog_position[index] = input.cog_position[index];
      }
      if (!std::isfinite(kinematics.cog_force))
      {
        return fail(
          ConfigurationStage::Kinematics, "gravity_compensation.CoG.force",
          "必须为有限数", error);
      }
    }
  }

  // ---- 提交 ---------------------------------------------------------------
  configuration.joints = input.joints;
  configuration.command_interfaces = input.command_interfaces;
  configuration.state_interfaces = input.state_interfaces;
  configuration.action_name = input.action_name;
  configuration.enable_admittance = input.enable_admittance;
  configuration.fixed_configuration = input.fixed_configuration;
  configuration.alpha = input.alpha;
  configuration.joint_limits.position_min = input.position_min;
  configuration.joint_limits.position_max = input.position_max;
  configuration.joint_limits.max_velocity = input.max_velocity;
  configuration.joint_limits.max_acceleration = input.max_acceleration;
  configuration.joint_limits.max_points =
    static_cast<std::size_t>(input.max_trajectory_points);
  configuration.joint_limits.max_duration = input.max_trajectory_duration;
  configuration.joint_limits.endpoint_velocity_tolerance =
    input.endpoint_velocity_tolerance;
  configuration.timing.start_position_tolerance = input.start_position_tolerance;
  configuration.timing.start_velocity_tolerance = input.start_velocity_tolerance;
  configuration.timing.goal_start_lateness_tolerance =
    input.goal_start_lateness_tolerance;
  configuration.timing.control_period_min = input.control_period_min;
  configuration.timing.control_period_max = input.control_period_max;
  configuration.timing.goal_completion_timeout = input.goal_completion_timeout;
  configuration.timing.feedback_rate_hz = input.feedback_rate_hz;
  configuration.timing.diagnostic_rate_hz = input.diagnostic_rate_hz;
  configuration.tolerance_defaults.path_position =
    input.default_path_position_tolerance;
  configuration.tolerance_defaults.path_position_per_joint =
    input.default_path_position_tolerance_per_joint;
  configuration.tolerance_defaults.goal_position =
    input.default_goal_position_tolerance;
  configuration.tolerance_defaults.goal_position_per_joint =
    input.default_goal_position_tolerance_per_joint;
  configuration.tolerance_defaults.goal_velocity =
    input.default_goal_velocity_tolerance;
  configuration.tolerance_defaults.goal_velocity_per_joint =
    input.default_goal_velocity_tolerance_per_joint;
  configuration.tolerance_defaults.following_position =
    input.following_position_tolerance;
  configuration.tolerance_defaults.following_position_per_joint =
    input.following_position_tolerance_per_joint;
  configuration.tolerance_defaults.completion_position =
    input.completion_position_tolerance;
  configuration.tolerance_defaults.completion_position_per_joint =
    input.completion_position_tolerance_per_joint;
  configuration.tolerance_defaults.completion_velocity =
    input.completion_velocity_tolerance;
  configuration.tolerance_defaults.completion_velocity_per_joint =
    input.completion_velocity_tolerance_per_joint;
  configuration.tolerance_defaults.completion_timeout =
    input.goal_completion_timeout;
  configuration.stop = std::move(stop);
  configuration.ft = ft;
  configuration.admittance = admittance;
  configuration.kinematics = kinematics;
  configuration.admittance_source = input.admittance_parameters_external
    ? AdmittanceConfigurationSource::Injected
    : AdmittanceConfigurationSource::Inline;
  configuration.versions = input.versions;

  // 构建器的逐字段检查提供输入级诊断；最终合法性只由统一验证器决定，
  // 直接构造 JtacConfiguration 的宿主走同一个入口。
  if (!validate_jtac_configuration(configuration, error))
  {
    configuration = JtacConfiguration{};
    return false;
  }
  return true;
}

bool validate_jtac_configuration(
  const JtacConfiguration & configuration, ConfigurationError & error)
{
  error = ConfigurationError{};

  // ---- 关节结构 -----------------------------------------------------------
  if (configuration.joints.empty())
  {
    return fail(
      ConfigurationStage::Structure, "joints", "至少需要一个受控关节", error);
  }
  if (configuration.joints.size() > kMaxJtacJoints)
  {
    return fail(
      ConfigurationStage::Structure, "joints",
      "关节数不能超过 " + std::to_string(kMaxJtacJoints), error);
  }
  std::set<std::string> joint_set;
  for (const auto & joint : configuration.joints)
  {
    if (joint.empty())
    {
      return fail(
        ConfigurationStage::Structure, "joints", "关节名不能为空", error);
    }
    if (!joint_set.insert(joint).second)
    {
      return fail(
        ConfigurationStage::Structure, "joints", "关节名不能重复", error);
    }
  }
  const auto contains = [](const std::vector<std::string> & values, const char * value) {
      return std::find(values.begin(), values.end(), value) != values.end();
    };
  if (!contains(configuration.command_interfaces, "position"))
  {
    return fail(
      ConfigurationStage::Structure, "command_interfaces",
      "第一版只支持 position 命令接口", error);
  }
  if (!contains(configuration.state_interfaces, "position"))
  {
    return fail(
      ConfigurationStage::Structure, "state_interfaces",
      "第一版要求 position 状态接口", error);
  }
  if (!finite_nonnegative(configuration.alpha) || configuration.alpha <= 0.0)
  {
    return fail(
      ConfigurationStage::Structure, "alpha", "alpha 必须是有限正数", error);
  }
  if (
    configuration.admittance_source != AdmittanceConfigurationSource::Inline &&
    configuration.admittance_source != AdmittanceConfigurationSource::Injected)
  {
    return fail(
      ConfigurationStage::Structure, "admittance_source",
      "导纳参数来源必须是 Inline 或 Injected", error);
  }
  const std::size_t joint_count = configuration.joints.size();

  // ---- 数组长度与有限性 ---------------------------------------------------
  const auto check_array =
    [joint_count, &error](
      const std::vector<double> & values, bool nonnegative,
      ConfigurationStage stage, const char * field) {
      if (!array_size_valid(values, joint_count))
      {
        return fail(stage, field, "数组长度必须为空或等于关节数", error);
      }
      if (!finite_array(values, nonnegative))
      {
        return fail(
          stage, field,
          nonnegative ? "每项必须为有限非负数" : "每项必须为有限数", error);
      }
      return true;
    };
  const auto & limits = configuration.joint_limits;
  if (
    !check_array(
      limits.position_min, false, ConfigurationStage::Trajectory, "joint_limits") ||
    !check_array(
      limits.position_max, false, ConfigurationStage::Trajectory, "joint_limits") ||
    !check_array(
      limits.max_velocity, true, ConfigurationStage::Trajectory, "joint_limits") ||
    !check_array(
      limits.max_acceleration, true, ConfigurationStage::Trajectory,
      "joint_limits"))
  {
    return false;
  }
  // 位置边界必须成对出现；只有一侧会静默改变连续关节语义。
  if (limits.position_min.empty() != limits.position_max.empty())
  {
    return fail(
      ConfigurationStage::Stop, "position_min/position_max",
      "位置上下界必须成对存在", error);
  }
  if (!limits.position_min.empty())
  {
    for (std::size_t joint = 0; joint < joint_count; ++joint)
    {
      if (limits.position_min[joint] > limits.position_max[joint])
      {
        return fail(
          ConfigurationStage::Stop, "position_min/position_max",
          "位置下界不能大于上界", error);
      }
    }
  }
  if (limits.max_points == 0)
  {
    return fail(
      ConfigurationStage::Trajectory, "joint_limits.max_points",
      "轨迹点数上限必须为正", error);
  }
  if (!std::isfinite(limits.max_duration) || limits.max_duration <= 0.0)
  {
    return fail(
      ConfigurationStage::Trajectory, "joint_limits.max_duration",
      "轨迹时长上限必须为有限正数", error);
  }
  if (!finite_nonnegative(limits.endpoint_velocity_tolerance))
  {
    return fail(
      ConfigurationStage::Trajectory, "joint_limits.endpoint_velocity_tolerance",
      "末端速度容差必须为有限非负数", error);
  }

  // ---- 接管/轨迹容差 ------------------------------------------------------
  const auto & tolerances = configuration.tolerance_defaults;
  if (
    !finite_nonnegative(tolerances.path_position) ||
    !finite_nonnegative(tolerances.goal_position) ||
    !finite_nonnegative(tolerances.goal_velocity) ||
    !finite_nonnegative(tolerances.following_position) ||
    !finite_nonnegative(tolerances.completion_position) ||
    !finite_nonnegative(tolerances.completion_velocity) ||
    !finite_nonnegative(tolerances.completion_timeout))
  {
    return fail(
      ConfigurationStage::Tolerances, "tolerances",
      "默认容差必须为有限非负数", error);
  }
  const std::vector<double> * tolerance_arrays[] = {
    &tolerances.path_position_per_joint,
    &tolerances.goal_position_per_joint,
    &tolerances.goal_velocity_per_joint,
    &tolerances.following_position_per_joint,
    &tolerances.completion_position_per_joint,
    &tolerances.completion_velocity_per_joint,
  };
  for (const auto * values : tolerance_arrays)
  {
    if (
      !array_size_valid(*values, joint_count) ||
      !finite_array(*values, true))
    {
      return fail(
        ConfigurationStage::Tolerances, "tolerances",
        "逐关节默认容差长度必须为空或等于关节数，且为有限非负数", error);
    }
  }

  // ---- 周期与时间 ---------------------------------------------------------
  const auto & timing = configuration.timing;
  const std::pair<const char *, double> timing_values[] = {
    {"start_position_tolerance", timing.start_position_tolerance},
    {"start_velocity_tolerance", timing.start_velocity_tolerance},
    {"goal_start_lateness_tolerance", timing.goal_start_lateness_tolerance},
    {"control_period.min", timing.control_period_min},
    {"control_period.max", timing.control_period_max},
    {"goal_completion_timeout", timing.goal_completion_timeout},
    {"feedback_rate_hz", timing.feedback_rate_hz},
    {"diagnostic_rate_hz", timing.diagnostic_rate_hz},
  };
  for (const auto & value : timing_values)
  {
    if (!finite_nonnegative(value.second))
    {
      return fail(
        ConfigurationStage::Timing, value.first, "必须为有限非负数", error);
    }
  }
  if (
    timing.control_period_min > 0.0 && timing.control_period_max > 0.0 &&
    timing.control_period_min > timing.control_period_max)
  {
    return fail(
      ConfigurationStage::Timing, "control_period",
      "最小周期不能大于最大周期", error);
  }

  // ---- 停止参数 -----------------------------------------------------------
  const auto & stop = configuration.stop;
  if (stop.configured && stop.deceleration.empty())
  {
    return fail(
      ConfigurationStage::Stop, "stop.stop_deceleration",
      "已配置停止参数时必须提供逐关节减速度", error);
  }
  if (
    !check_array(
      stop.deceleration, !stop.configured, ConfigurationStage::Stop,
      "stop.stop_deceleration") ||
    !check_array(
      stop.stopped_velocity_tolerance, true, ConfigurationStage::Stop,
      "stop.stopped_velocity_tolerance") ||
    !check_array(
      stop.position_tolerance, true, ConfigurationStage::Stop,
      "stop.stop_position_tolerance") ||
    !check_array(
      stop.following_error, true, ConfigurationStage::Stop,
      "stop.stop_following_error") ||
    !check_array(
      stop.position_margin, true, ConfigurationStage::Stop,
      "stop.stop_position_margin") ||
    !check_array(
      stop.lower, false, ConfigurationStage::Stop, "stop.lower") ||
    !check_array(
      stop.upper, false, ConfigurationStage::Stop, "stop.upper"))
  {
    return false;
  }
  if (stop.configured)
  {
    for (double value : stop.deceleration)
    {
      if (value <= 0.0)
      {
        return fail(
          ConfigurationStage::Stop, "stop.stop_deceleration",
          "每项必须为有限正数", error);
      }
    }
  }
  if (stop.lower.empty() != stop.upper.empty())
  {
    return fail(
      ConfigurationStage::Stop, "stop.lower/stop.upper",
      "停止位置上下界必须成对存在", error);
  }
  if (!stop.lower.empty())
  {
    for (std::size_t joint = 0; joint < joint_count; ++joint)
    {
      if (stop.lower[joint] > stop.upper[joint])
      {
        return fail(
          ConfigurationStage::Stop, "stop.lower/stop.upper",
          "停止位置下界不能大于上界", error);
      }
    }
  }
  if (!std::isfinite(stop.settle_duration) || stop.settle_duration < 0.0)
  {
    return fail(
      ConfigurationStage::Stop, "stop.stop_settle_duration",
      "必须为有限非负数", error);
  }
  if (!std::isfinite(stop.timeout) || stop.timeout <= 0.0)
  {
    return fail(
      ConfigurationStage::Stop, "stop.stop_timeout", "必须为有限正数", error);
  }

  // ---- FT / 力退出 --------------------------------------------------------
  const auto & ft = configuration.ft;
  if (!std::isfinite(ft.freshness_max_age) || ft.freshness_max_age <= 0.0)
  {
    return fail(
      ConfigurationStage::Ft, "ft_freshness_max_age", "必须为有限正数", error);
  }
  for (std::size_t axis = 0; axis < 3; ++axis)
  {
    if (
      !finite_nonnegative(ft.force_exit_max_force[axis]) ||
      !finite_nonnegative(ft.force_exit_max_torque[axis]))
    {
      return fail(
        ConfigurationStage::Ft, "force_exit",
        "力/力矩阈值必须为有限非负数", error);
    }
  }
  if (ft.force_exit_enabled)
  {
    if (!configuration.enable_admittance)
    {
      return fail(
        ConfigurationStage::Ft, "force_exit.enabled",
        "需要 enable_admittance=true 和有效 FT 输入", error);
    }
    const bool any = std::any_of(
      ft.force_exit_max_force.begin(), ft.force_exit_max_force.end(),
      [](double value) { return value > 0.0; }) ||
      std::any_of(
      ft.force_exit_max_torque.begin(), ft.force_exit_max_torque.end(),
      [](double value) { return value > 0.0; });
    if (!any)
    {
      return fail(
        ConfigurationStage::Ft, "force_exit",
        "启用力退出时至少需要一个非零阈值", error);
    }
  }

  // ---- 导纳参数 -----------------------------------------------------------
  // Injected 模式的数值/运动学字段由注入对象校验；核心只要求对象存在且
  // configure 成功。两种模式都必须通过上面的 JTAC 顶层检查。
  if (configuration.admittance_source == AdmittanceConfigurationSource::Inline)
  {
    const auto & admittance = configuration.admittance;
    if (configuration.enable_admittance)
    {
      for (std::size_t index = 0; index < 6; ++index)
      {
        if (!std::isfinite(admittance.mass[index]) || admittance.mass[index] <= 0.0)
        {
          return fail(
            ConfigurationStage::Admittance, "admittance.mass",
            "每项必须为有限正数", error);
        }
        if (!std::isfinite(admittance.stiffness[index]) ||
          admittance.stiffness[index] < 0.0)
        {
          return fail(
            ConfigurationStage::Admittance, "admittance.stiffness",
            "每项必须为有限非负数", error);
        }
        if (!std::isfinite(admittance.damping_ratio[index]) ||
          admittance.damping_ratio[index] < 0.0)
        {
          return fail(
            ConfigurationStage::Admittance, "admittance.damping_ratio",
            "每项必须为有限非负数", error);
        }
      }
    }
    if (!finite_nonnegative(admittance.joint_damping))
    {
      return fail(
        ConfigurationStage::Admittance, "admittance.joint_damping",
        "必须为有限非负数", error);
    }
    struct OverrideCheck
    {
      const JointScalarOverride * value;
      const char * field;
      bool strict_positive_array;
    };
    const OverrideCheck overrides[] = {
      {&admittance.position_offset, "admittance.max_joint_position_offset", true},
      {&admittance.velocity_offset, "admittance.max_joint_velocity_offset", true},
      {&admittance.acceleration_offset,
        "admittance.max_joint_acceleration_offset", true},
      {&admittance.position_step, "admittance.max_joint_position_step", false},
      {&admittance.velocity_step, "admittance.max_joint_velocity_step", false},
    };
    for (const auto & entry : overrides)
    {
      if (entry.strict_positive_array)
      {
        admittance_controller::AdmittanceLimitRuleError rule_error;
        if (!admittance_controller::validate_admittance_limit(
              entry.value->per_joint, entry.value->legacy_scalar, joint_count,
              rule_error))
        {
          switch (rule_error.kind)
          {
            case admittance_controller::AdmittanceLimitRuleErrorKind::InvalidScalar:
              return fail(
                ConfigurationStage::Admittance, entry.field,
                "legacy 标量必须为有限非负数", error);
            case admittance_controller::AdmittanceLimitRuleErrorKind::ArrayLengthMismatch:
              return fail(
                ConfigurationStage::Admittance, entry.field,
                "逐关节数组长度必须为空或等于关节数", error);
            case admittance_controller::AdmittanceLimitRuleErrorKind::InvalidArrayValue:
              return fail(
                ConfigurationStage::Admittance, entry.field,
                "逐关节数组每项必须为有限正数", error);
            case admittance_controller::AdmittanceLimitRuleErrorKind::None:
              break;
          }
          return fail(
            ConfigurationStage::Admittance, entry.field, "修正限值无效", error);
        }
      }
      else if (
        !finite_nonnegative(entry.value->legacy_scalar) ||
        !array_size_valid(entry.value->per_joint, joint_count) ||
        !finite_array(entry.value->per_joint, true))
      {
        return fail(
          ConfigurationStage::Admittance, entry.field,
          "标量必须为有限非负数，逐关节数组长度必须为空或等于关节数", error);
      }
    }
    if (
      !check_array(
        admittance.position_margin, true, ConfigurationStage::Admittance,
        "admittance.joint_limits") ||
      !check_array(
        admittance.max_velocity, true, ConfigurationStage::Admittance,
        "admittance.joint_limits") ||
      !check_array(
        admittance.max_acceleration, true, ConfigurationStage::Admittance,
        "admittance.joint_limits"))
    {
      return false;
    }
    if (configuration.enable_admittance)
    {
      const auto & kinematics = configuration.kinematics;
      if (
        kinematics.plugin_package.empty() || kinematics.plugin_name.empty() ||
        kinematics.tip_frame.empty() || kinematics.ft_frame.empty() ||
        kinematics.control_frame.empty() || kinematics.world_frame.empty() ||
        kinematics.cog_frame.empty())
      {
        return fail(
          ConfigurationStage::Kinematics, "kinematics",
          "启用导纳时必须提供插件、tip/FT/control/world/CoG frame", error);
      }
      if (!std::isfinite(kinematics.alpha) || kinematics.alpha <= 0.0)
      {
        return fail(
          ConfigurationStage::Kinematics, "kinematics.alpha",
          "必须为有限正数", error);
      }
      for (std::size_t axis = 0; axis < 3; ++axis)
      {
        if (!std::isfinite(kinematics.cog_position[axis]))
        {
          return fail(
            ConfigurationStage::Kinematics, "gravity_compensation.CoG.pos",
            "每项必须为有限数", error);
        }
      }
      if (!std::isfinite(kinematics.cog_force))
      {
        return fail(
          ConfigurationStage::Kinematics, "gravity_compensation.CoG.force",
          "必须为有限数", error);
      }
    }
  }
  return true;
}

bool derive_admittance_parameters(
  const JtacConfiguration::Admittance & admittance,
  admittance_controller::AdmittanceParameters & parameters, ConfigurationError & error)
{
  error = ConfigurationError{};
  for (std::size_t index = 0; index < 6; ++index)
  {
    const double mass = admittance.mass[index];
    const double stiffness = admittance.stiffness[index];
    const double ratio = admittance.damping_ratio[index];
    if (!std::isfinite(mass) || mass <= 0.0)
    {
      return fail(
        ConfigurationStage::Admittance, "admittance.mass",
        "每项必须为有限正数", error);
    }
    if (!std::isfinite(stiffness) || stiffness < 0.0)
    {
      return fail(
        ConfigurationStage::Admittance, "admittance.stiffness",
        "每项必须为有限非负数", error);
    }
    if (!std::isfinite(ratio) || ratio < 0.0)
    {
      return fail(
        ConfigurationStage::Admittance, "admittance.damping_ratio",
        "每项必须为有限非负数", error);
    }
    parameters.mass_inv[index] = 1.0 / mass;
    parameters.damping[index] = 2.0 * ratio * std::sqrt(mass * stiffness);
    parameters.stiffness[index] = stiffness;
    parameters.selected_axes[index] = admittance.selected_axes[index] ? 1.0 : 0.0;
  }
  if (!std::isfinite(admittance.joint_damping) || admittance.joint_damping < 0.0)
  {
    return fail(
      ConfigurationStage::Admittance, "admittance.joint_damping",
      "必须为有限非负数", error);
  }
  parameters.joint_damping = admittance.joint_damping;
  return true;
}

std::vector<admittance_controller::JointCommandLimit> build_command_limits(
  const JtacConfiguration & configuration)
{
  const std::size_t joint_count = configuration.joints.size();
  std::vector<admittance_controller::JointCommandLimit> limits(
    joint_count, admittance_controller::JointCommandLimit{});
  for (std::size_t joint = 0; joint < joint_count; ++joint)
  {
    auto & limit = limits[joint];
    limit.name = configuration.joints[joint];
    if (
      !configuration.joint_limits.position_min.empty() &&
      !configuration.joint_limits.position_max.empty())
    {
      limit.position_check_enabled = true;
      limit.position_limited = true;
      limit.runtime_lower = configuration.joint_limits.position_min[joint];
      limit.runtime_upper = configuration.joint_limits.position_max[joint];
    }
    if (!configuration.joint_limits.max_velocity.empty())
    {
      limit.velocity_check_enabled = true;
      limit.velocity_limited = true;
      limit.max_velocity = configuration.joint_limits.max_velocity[joint];
    }
    if (!configuration.joint_limits.max_acceleration.empty())
    {
      limit.acceleration_check_enabled = true;
      limit.acceleration_limited = true;
      limit.max_acceleration = configuration.joint_limits.max_acceleration[joint];
    }
  }
  return limits;
}

std::vector<bool> build_continuous_joints(const JtacConfiguration & configuration)
{
  const bool continuous =
    configuration.joint_limits.position_min.empty() ||
    configuration.joint_limits.position_max.empty();
  return std::vector<bool>(configuration.joints.size(), continuous);
}

}  // namespace moon_jtac_controller
