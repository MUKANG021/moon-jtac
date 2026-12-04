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

#ifndef MOON_JTAC_CONTROLLER__TYPES__JTAC_CONFIGURATION_HPP_
#define MOON_JTAC_CONTROLLER__TYPES__JTAC_CONFIGURATION_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "admittance_controller/admittance_core.hpp"
#include "admittance_controller/command_history.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"

namespace moon_jtac_controller
{
/// 全仓库统一的关节容量上限。配置入口按此拒绝超容量机器人；
/// 固定容量反馈/接管快照共用同一数值，内部异常时也不得越界复制。
constexpr std::size_t kMaxJtacJoints = 16;

/// 配置错误阶段：用于区分“环境读取失败”“纯解析失败”“模型/运动学失败”。
enum class ConfigurationStage : std::uint8_t
{
  Structure = 0,
  Trajectory,
  Tolerances,
  Timing,
  Stop,
  Ft,
  Admittance,
  Kinematics,
};

struct ConfigurationError
{
  ConfigurationStage stage = ConfigurationStage::Structure;
  std::string field;
  std::string reason;
};

struct ParameterVersions
{
  std::uint64_t motion = 0;
  std::uint64_t admittance = 0;
  std::uint64_t stop = 0;
};

/// 一个逐关节覆盖项：空数组回退到 legacy 标量；数组非空时优先。
struct JointScalarOverride
{
  bool enabled = true;
  double legacy_scalar = 0.0;
  std::vector<double> per_joint;
};

/// 已解析的纯配置。所有值已通过 build_jtac_configuration() 校验；
/// 控制周期只读取本结构或由其派生的快照，不再读取 ROS 参数。
/// 导纳参数来源：Inline 表示本结构携带完整导纳数值/运动学字段；
/// Injected 表示这些字段由注入的 AdmittanceInput 校验并持有，
/// 统一验证器只检查 JTAC 顶层配置与注入对象是否存在/配置成功。
enum class AdmittanceConfigurationSource : std::uint8_t
{
  Inline = 0,
  Injected,
};

/// 已解析的纯配置。所有值已通过 build_jtac_configuration() 校验；
/// 控制周期只读取本结构或由其派生的快照，不再读取 ROS 参数。
struct JtacConfiguration
{
  std::vector<std::string> joints;
  std::vector<std::string> command_interfaces;
  std::vector<std::string> state_interfaces;
  std::string action_name;
  bool enable_admittance = false;
  bool fixed_configuration = true;
  double alpha = 0.0005;

  AdmittanceConfigurationSource admittance_source =
    AdmittanceConfigurationSource::Inline;

  struct JointLimits
  {
    std::vector<double> position_min;
    std::vector<double> position_max;
    std::vector<double> max_velocity;
    std::vector<double> max_acceleration;
    std::size_t max_points = 10000;
    double max_duration = 60.0;
    double endpoint_velocity_tolerance = 1e-3;
  } joint_limits;

  struct Timing
  {
    double start_position_tolerance = 0.1;
    double start_velocity_tolerance = 0.1;
    double goal_start_lateness_tolerance = 0.1;
    double control_period_min = 0.0;
    double control_period_max = 0.0;
    double goal_completion_timeout = 1.0;
    double feedback_rate_hz = 50.0;
    double diagnostic_rate_hz = 50.0;
  } timing;

  ToleranceDefaults tolerance_defaults;

  struct Stop
  {
    bool configured = false;
    std::vector<double> deceleration;
    std::vector<double> stopped_velocity_tolerance;
    std::vector<double> position_tolerance;
    std::vector<double> following_error;
    std::vector<double> position_margin;
    std::vector<double> lower;
    std::vector<double> upper;
    double settle_duration = 0.1;
    double timeout = 1.0;
  } stop;

  struct Ft
  {
    double freshness_max_age = 0.5;
    bool force_exit_enabled = false;
    std::array<double, 3> force_exit_max_force{};
    std::array<double, 3> force_exit_max_torque{};
  } ft;

  /// 导纳规则参数。damping 不在这里保存，由
  /// derive_admittance_parameters() 按 2*zeta*sqrt(mass*stiffness) 派生。
  struct Admittance
  {
    std::array<bool, 6> selected_axes{};
    std::array<double, 6> mass{};
    std::array<double, 6> damping_ratio{};
    std::array<double, 6> stiffness{};
    double joint_damping = 5.0;
    JointScalarOverride position_offset;
    JointScalarOverride velocity_offset;
    JointScalarOverride acceleration_offset;
    JointScalarOverride position_step;
    JointScalarOverride velocity_step;
    bool position_limit_enabled = true;
    bool velocity_limit_enabled = true;
    bool acceleration_limit_enabled = true;
    std::vector<double> position_margin;
    std::vector<double> max_velocity;
    std::vector<double> max_acceleration;
  } admittance;

  struct Kinematics
  {
    std::string plugin_package;
    std::string plugin_name;
    std::string base_frame;
    std::string tip_frame;
    std::string ft_frame;
    std::string control_frame;
    std::string world_frame;
    std::string cog_frame;
    double alpha = 0.05;
    std::array<double, 3> cog_position{};
    double cog_force = 0.0;
    std::string model_digest;
    std::string inverse_strategy = "kdl";
  } kinematics;

  ParameterVersions versions;
};

/// 宿主适配器的原始输入：只含普通数值/字符串，不依赖 ROS。
/// ROS 参数、YAML 或其它宿主都先填成该结构，再交给同一份纯校验。
struct JtacConfigurationInput
{
  std::vector<std::string> joints;
  std::vector<std::string> command_interfaces;
  std::vector<std::string> state_interfaces;
  std::string action_name;
  bool enable_admittance = false;
  bool fixed_configuration = true;
  double alpha = 0.0005;

  std::vector<double> position_min;
  std::vector<double> position_max;
  std::vector<double> max_velocity;
  std::vector<double> max_acceleration;
  std::int64_t max_trajectory_points = 10000;
  double max_trajectory_duration = 60.0;
  double endpoint_velocity_tolerance = 1e-3;

  double start_position_tolerance = 0.1;
  double start_velocity_tolerance = 0.1;
  double goal_start_lateness_tolerance = 0.1;
  double control_period_min = 0.0;
  double control_period_max = 0.0;
  double goal_completion_timeout = 1.0;
  double feedback_rate_hz = 50.0;
  double diagnostic_rate_hz = 50.0;

  double default_path_position_tolerance = 0.0;
  std::vector<double> default_path_position_tolerance_per_joint;
  double default_goal_position_tolerance = 0.0;
  std::vector<double> default_goal_position_tolerance_per_joint;
  double default_goal_velocity_tolerance = 0.0;
  std::vector<double> default_goal_velocity_tolerance_per_joint;
  double following_position_tolerance = 0.0;
  std::vector<double> following_position_tolerance_per_joint;
  double completion_position_tolerance = 0.0;
  std::vector<double> completion_position_tolerance_per_joint;
  double completion_velocity_tolerance = 0.0;
  std::vector<double> completion_velocity_tolerance_per_joint;

  std::vector<double> stop_deceleration;
  std::vector<double> stopped_velocity_tolerance;
  std::vector<double> stop_position_tolerance;
  std::vector<double> stop_following_error;
  std::vector<double> stop_position_margin;
  double stop_settle_duration = 0.1;
  double stop_timeout = 1.0;

  double ft_freshness_max_age = 0.5;
  bool force_exit_enabled = false;
  std::vector<double> force_exit_max_force;
  std::vector<double> force_exit_max_torque;

  std::vector<bool> admittance_selected_axes;
  std::vector<double> admittance_mass;
  std::vector<double> admittance_damping_ratio;
  std::vector<double> admittance_stiffness;
  double admittance_joint_damping = 5.0;
  bool position_offset_limit_enabled = true;
  double max_joint_position_offset = 0.0;
  std::vector<double> max_joint_position_offset_array;
  bool velocity_offset_limit_enabled = true;
  double max_joint_velocity_offset = 0.0;
  std::vector<double> max_joint_velocity_offset_array;
  bool acceleration_offset_limit_enabled = true;
  double max_joint_acceleration_offset = 0.0;
  std::vector<double> max_joint_acceleration_offset_array;
  bool position_step_limit_enabled = true;
  double max_joint_position_step = 0.0;
  std::vector<double> max_joint_position_step_array;
  bool velocity_step_limit_enabled = true;
  double max_joint_velocity_step = 0.0;
  std::vector<double> max_joint_velocity_step_array;
  bool admittance_position_limit_enabled = true;
  bool admittance_velocity_limit_enabled = true;
  bool admittance_acceleration_limit_enabled = true;
  std::vector<double> admittance_position_margin;
  std::vector<double> admittance_max_velocity;
  std::vector<double> admittance_max_acceleration;

  std::string kinematics_plugin_package;
  std::string kinematics_plugin_name;
  std::string kinematics_base_frame;
  std::string kinematics_tip_frame;
  std::string ft_frame;
  std::string control_frame;
  std::string world_frame;
  std::string cog_frame;
  double kinematics_alpha = 0.05;
  std::vector<double> cog_position;
  double cog_force = 0.0;
  std::string model_digest;
  std::string inverse_strategy = "kdl";

  /// true 表示导纳数值参数与运动学字段由注入的导纳运行对象自行校验；
  /// 本结构只解析 JTAC 顶层配置。用于把纯配置交给 JtacCore，而不在核心
  /// 复制一份 ROS 导纳参数解析。
  bool admittance_parameters_external = false;

  ParameterVersions versions;
};

/// 纯解析/校验入口。任何宿主都必须经过此函数才能得到 JtacConfiguration。
bool build_jtac_configuration(
  const JtacConfigurationInput & input, JtacConfiguration & configuration,
  ConfigurationError & error);

/// 最终配置的唯一合法性入口。构建器在提交前调用；直接构造 JtacConfiguration
/// 的宿主（包括 JtacCore::configure()）也必须先调用，不能依赖结构体注释。
/// 原始输入的长度/类型转换由构建器负责，本函数只判断最终配置是否合法。
bool validate_jtac_configuration(
  const JtacConfiguration & configuration, ConfigurationError & error);

/// 由导纳规则原始值派生核心参数：
/// - mass_inv[i] = 1 / mass[i]
/// - damping[i] = 2 * damping_ratio[i] * sqrt(mass[i] * stiffness[i])
/// - selected_axes 转为 0/1
bool derive_admittance_parameters(
  const JtacConfiguration::Admittance & admittance,
  admittance_controller::AdmittanceParameters & parameters, ConfigurationError & error);

/// 由纯配置生成最终命令检查限值快照。
std::vector<admittance_controller::JointCommandLimit> build_command_limits(
  const JtacConfiguration & configuration);

/// 第一版连续关节规则：未同时配置位置上下界时按连续关节处理。
std::vector<bool> build_continuous_joints(const JtacConfiguration & configuration);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TYPES__JTAC_CONFIGURATION_HPP_
