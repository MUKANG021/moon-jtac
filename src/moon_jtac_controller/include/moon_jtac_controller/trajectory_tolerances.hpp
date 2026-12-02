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
//
// 容差语义参考本机安装的 ros2_controllers 2.54.1
// joint_trajectory_controller/tolerances.hpp
// （BSD-3-Clause, Copyright 2013 PAL Robotics S.L.）：
// 复用 JointTolerance 的 0/-1/正数覆盖规则与“绝对误差大于阈值才超限”的
// 比较语义，但按本项目的纯数值数据结构和执行流程重新实现，未链接或创建
// JTC 控制器对象，也未复制其日志、参数解析或异常处理代码。

#ifndef MOON_JTAC_CONTROLLER__TRAJECTORY_TOLERANCES_HPP_
#define MOON_JTAC_CONTROLLER__TRAJECTORY_TOLERANCES_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "admittance_controller/fault_types.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moon_jtac_controller/trajectory_validator.hpp"

namespace moon_jtac_controller
{
/// 一个标量容差的最终来源，只用于非实时诊断和快照记录。
enum class ToleranceSource : uint8_t
{
  Disabled = 0,       // 通用未启用（保留值）
  DisabledByAction,   // Action 显式 -1 关闭该项
  DefaultDisabled,    // 没有正默认值，内部检查关闭
  GlobalDefault,      // 统一默认值
  JointDefault,       // 逐关节默认值
  Action,             // 本次 Action 指定的正数
};

inline const char * tolerance_source_name(ToleranceSource source)
{
  switch (source)
  {
    case ToleranceSource::GlobalDefault:
      return "global";
    case ToleranceSource::JointDefault:
      return "joint";
    case ToleranceSource::Action:
      return "action";
    case ToleranceSource::DisabledByAction:
      return "disabled(action)";
    case ToleranceSource::DefaultDisabled:
      return "disabled(default)";
    default:
      return "disabled";
  }
}

/// 有效标量容差：启用的项必须满足 value > 0。
/// enabled=false 表示不检查；原始 Action 值 0 与内部关闭状态不会混为一谈。
struct ScalarTolerance
{
  bool enabled = false;
  double value = 0.0;
  ToleranceSource source = ToleranceSource::Disabled;
};

/// 单个关节的路径/目标/跟随/收尾容差。位置、速度、加速度分别启用。
struct JointTolerances
{
  ScalarTolerance position;
  ScalarTolerance velocity;
  ScalarTolerance acceleration;  // 第一版没有加速度反馈，始终关闭
  /// 连续关节使用 wrap 到 [-pi, pi] 的角差；有位置边界的关节使用原始差值。
  bool continuous = false;
};

/// 单个目标在接收阶段生成、执行期间只读的容差快照。
/// 控制周期按索引使用，不再按关节名查找，也不访问参数服务器。
struct TrajectoryToleranceSnapshot
{
  std::vector<JointTolerances> path;        // q_actual - q_nominal(tau)
  std::vector<JointTolerances> goal;        // q_actual - q_nominal_end
  std::vector<JointTolerances> following;   // q_actual - q_command_aligned
  std::vector<JointTolerances> completion;  // 项目附加收尾条件
  // Action 时间容差，单独按 Duration 解析；0 表示未指定。
  double action_goal_time_tolerance = 0.0;
  // 控制器级完成等待上限，从接收时参数版本快照；与 Action 时间容差分开记录。
  double completion_timeout = 0.0;
};

/// 控制器默认值。逐关节数组为空时使用统一默认值；数组元素 0 也回退到统一值。
/// 只有正数才启用对应检查。
struct ToleranceDefaults
{
  double path_position = 0.0;
  std::vector<double> path_position_per_joint;
  double goal_position = 0.0;
  std::vector<double> goal_position_per_joint;
  double goal_velocity = 0.0;
  std::vector<double> goal_velocity_per_joint;
  double following_position = 0.0;
  std::vector<double> following_position_per_joint;
  double completion_position = 0.0;
  std::vector<double> completion_position_per_joint;
  double completion_velocity = 0.0;
  std::vector<double> completion_velocity_per_joint;
  double completion_timeout = 0.0;
};

/// 非实时侧生成有效容差快照。未知/重复关节、非法数值和无法支持的加速度容差
/// 都在这里拒绝；成功后执行期间不再解析名称或读取参数。
bool build_tolerance_snapshot(
  const control_msgs::action::FollowJointTrajectory::Goal & goal,
  const std::vector<std::string> & configured_joints,
  const ToleranceDefaults & defaults, const std::vector<bool> & continuous,
  TrajectoryToleranceSnapshot & snapshot, TrajectoryValidationError & error);

/// 纯数值检查结果。四个语义分别映射到现有 CheckStatus：
/// Pass / ConstraintViolation / InputError / NotReady。
struct ToleranceCheckResult
{
  admittance_controller::CheckStatus status = admittance_controller::CheckStatus::Pass;
  int joint = -1;
  admittance_controller::ConstraintType component =
    admittance_controller::ConstraintType::None;
  double error = 0.0;
  double limit = 0.0;
};

/// 检查已启用的位置/速度分量。误差由调用方按关节顺序生成：
/// 位置误差使用项目角差规则，速度误差单位为 rad/s。
/// - 输入尺寸不一致或数值非有限：InputError
/// - 启用了速度检查但速度不可用：NotReady
/// - 绝对误差严格大于阈值：ConstraintViolation（记录最严重项；比值相同取先出现项）
/// 本函数不分配、不打印、不访问硬件、不触发状态切换。
ToleranceCheckResult check_tolerances(
  const std::vector<JointTolerances> & tolerances,
  const std::vector<double> & position_error,
  const std::vector<double> * velocity_error,
  admittance_controller::ConstraintType position_component,
  admittance_controller::ConstraintType velocity_component);

/// 是否至少启用了一项检查；用于诊断中区分“未检查”和“检查通过”。
bool any_tolerance_enabled(const std::vector<JointTolerances> & tolerances);

/// 统一角差规则：连续关节 wrap 到 [-pi, pi]，有界关节保留原始差值。
double joint_error(double actual_minus_reference, bool continuous);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TRAJECTORY_TOLERANCES_HPP_
