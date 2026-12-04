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

#ifndef ADMITTANCE_CONTROLLER__COMMAND_HISTORY_HPP_
#define ADMITTANCE_CONTROLLER__COMMAND_HISTORY_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "admittance_controller/fault_types.hpp"
#include "admittance_controller/joint_command_types.hpp"

namespace admittance_controller
{
// 单个关节在配置阶段解析并经校验的有效限值。数组顺序与 joints 参数一致。
// 只有 matched 为 true 时，type/URDF 限值才描述一个真实匹配到的 URDF 关节。
// 这里的值在配置阶段确定并记录来源；控制周期内只读取，不重新解析 URDF/YAML。
struct JointCommandLimit
{
  // URDF 身份与位置范围
  std::string name;
  std::string type;
  bool matched = false;
  bool continuous = false;
  bool position_limited = false;  // URDF 是否给出位置上下界
  double lower = 0.0;             // URDF 原始下界
  double upper = 0.0;             // URDF 原始上界

  // 运行位置边界 = URDF 边界向内收缩 margin；仅 position_check_enabled 时生效。
  bool position_check_enabled = false;
  double margin = 0.0;
  double runtime_lower = 0.0;
  double runtime_upper = 0.0;
  std::string position_source;  // "urdf", "urdf+margin", "continuous", "disabled"

  // 最终命令速度：模型上限与控制器上限取更严格值。
  bool model_velocity_limited = false;
  double model_velocity = 0.0;
  bool velocity_check_enabled = false;
  bool velocity_limited = false;
  double max_velocity = 0.0;
  std::string velocity_source;  // "model", "controller", "model+controller", "none", "disabled"

  // 最终命令加速度：只来自控制器显式配置。
  bool acceleration_check_enabled = false;
  bool acceleration_limited = false;
  double max_acceleration = 0.0;
  std::string acceleration_source;  // "controller", "disabled"

  // 相对上一次已写命令的单周期位置/速度变化。
  bool step_check_enabled = false;
  bool step_limited = false;
  double max_position_step = 0.0;
  std::string step_source;  // "array", "legacy-scalar", "disabled"
  bool velocity_step_check_enabled = false;
  bool velocity_step_limited = false;
  double max_velocity_step = 0.0;
  std::string velocity_step_source;  // "array", "legacy-scalar", "disabled"

  // 导纳位置/速度/加速度修正上限（仅用于配置期报告；规则层按同一份参数执行检查）。
  bool position_offset_limited = false;
  double max_position_offset = 0.0;
  std::string position_offset_source;  // "array", "legacy-scalar", "disabled"
  bool velocity_offset_limited = false;
  double max_velocity_offset = 0.0;
  std::string velocity_offset_source;
  bool acceleration_offset_limited = false;
  double max_acceleration_offset = 0.0;
  std::string acceleration_offset_source;
};

// 正式命令历史：只记录已经写入本地命令接口的位置序列。
// 位置对连续关节使用展开值；velocity/acceleration 是为检查位置指令差分而计算的离散量，
// 不代表硬件实际速度或加速度。
struct CommandHistory
{
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> acceleration;
  bool valid = false;               // 位置序列可继续用于本周期差分
  bool velocity_valid = false;      // velocity 可继续用于加速度差分
  bool acceleration_valid = false;  // 本周期差分加速度可用
  double period = 0.0;              // 产生该历史的速度所用周期
  uint64_t sequence = 0;
};

// 最终命令检查的显式输入：关节数、dt、限值快照、命令历史与执行就绪状态。
// 检查函数只使用这里的值，不读取控制器的其他成员，保证同一输入快照结果可复现。
struct FinalCommandCheckContext
{
  size_t num_joints = 0;
  double dt = 0.0;
  const std::vector<JointCommandLimit> * limits = nullptr;
  // 最近一次实际写入的命令；只读视图，不拥有数值。空视图或位置不可用
  // 表示没有有效命令基准，返回 ExecutionNotReady。已写入命令必须是完整
  // q/v/a；速度或加速度不可用时按输入错误处理。
  JointCommandView last_commanded;
  // 正式历史与“基于正式历史计算出的候选历史”。候选历史在检查通过前不得写回正式历史。
  const CommandHistory * history = nullptr;
  const CommandHistory * candidate_history = nullptr;
  // 输出本身是否可以计算/写入：只需命令基准有效。
  bool command_baseline_valid = false;
  // 正常跟踪是否被允许：只有正常候选需要 Running；故障保持/停止命令不因此被拒绝。
  bool normal_tracking_allowed = false;
  bool require_normal_tracking = true;
  bool reference_acceleration_available = false;
  // 停止/保持命令的加速度由控制器生成，是可信值；即使上游参考加速度不可用，
  // 也要用加速度上限检查该字段。正常候选保持 false。
  bool command_acceleration_trustworthy = false;
  bool position_step_from_array = false;
  double legacy_max_position_step = 0.0;
  bool velocity_step_from_array = false;
  double legacy_max_velocity_step = 0.0;
};

/// 按关节数准备历史缓冲；缓冲已匹配时不做任何操作。
void ensure_command_history_storage(CommandHistory & history, size_t num_joints);

/// 从正式历史计算候选命令的展开位置、差分速度与差分加速度。
/// 只读 history 与 limits；结果写入调用方预分配的 candidate，不分配内存。
/// command.position 中连续关节会被原地展开为与正式历史连续的等价位置，
/// 因此这里使用可写视图；最终检查使用只读视图。
/// position_available=false 时不读取位置、不生成有效候选；velocity/acceleration
/// 不参与候选差分计算，其可用性由最终命令检查处理。
void compute_candidate_command_history(
  MutableJointCommandView command, const CommandHistory & history,
  const std::vector<JointCommandLimit> & limits, size_t num_joints, double dt,
  CommandHistory & candidate);

/// 建立零速度命令基准：位置取自 last_positions，速度/加速度清零。
/// 只有 stationary 为 true 时历史才标记为有效；位置函数不做“是否静止”的判断。
void establish_command_history_baseline(
  CommandHistory & history, const std::vector<double> & last_positions,
  size_t num_joints, bool stationary);

/// 没有写入命令或历史不连续时，保留最后位置，但清空速度/加速度并标记差分基准无效。
void invalidate_command_history(CommandHistory & history);

/// 把已选定的候选历史复制到正式历史；两块缓冲区都已按关节数预分配。
void copy_command_history(
  CommandHistory & target, const CommandHistory & source, size_t num_joints);

/**
 * @brief 最终命令检查：只读，不修改命令、限值或历史。
 *
 * 检查输入全部来自 context：关节数、dt、限值快照、正式命令历史、候选历史与执行就绪状态。
 * 结果区分输入错误与约束违反；多项违反按固定优先级返回。
 *
 * 可用性规则：command 的 position_available=false 时直接拒绝，不读取位置缓冲；
 * velocity/acceleration 是最终命令的必需字段，任一不可用同样按输入错误拒绝。
 * `reference_acceleration_available` / `command_acceleration_trustworthy` 只表示
 * 加速度字段能否用于限值判断，不能让缺失字段变成有效命令。
 */
FaultDetail check_final_command(
  JointCommandView command, const FinalCommandCheckContext & context);

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__COMMAND_HISTORY_HPP_
