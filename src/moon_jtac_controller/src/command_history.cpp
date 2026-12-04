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

#include "admittance_controller/command_history.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace admittance_controller
{
namespace
{
constexpr double kTwoPi = 6.283185307179586476925286766559;
}  // namespace

void ensure_command_history_storage(CommandHistory & history, size_t num_joints)
{
  // 配置阶段一次分配；控制周期内缓冲区已匹配，不再触发 assign/realloc。
  if (
    history.position.size() != num_joints || history.velocity.size() != num_joints ||
    history.acceleration.size() != num_joints)
  {
    history.position.assign(num_joints, 0.0);
    history.velocity.assign(num_joints, 0.0);
    history.acceleration.assign(num_joints, 0.0);
  }
}

void compute_candidate_command_history(
  MutableJointCommandView command, const CommandHistory & history,
  const std::vector<JointCommandLimit> & limits, size_t num_joints, double dt,
  CommandHistory & candidate)
{
  // 候选历史是独立缓冲区：检查通过前不得覆盖正式历史。
  // 无效历史或异常周期时只保留位置/序号，速度和加速度保持无效；本函数不重建基准。
  // 基准重建只允许通过 establish_command_history_baseline() 明确执行。
  ensure_command_history_storage(candidate, num_joints);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  candidate.period = dt;
  candidate.sequence = history.sequence + 1;
  candidate.valid = false;
  candidate.velocity_valid = false;
  candidate.acceleration_valid = false;
  std::fill(candidate.position.begin(), candidate.position.end(), 0.0);
  std::fill(candidate.velocity.begin(), candidate.velocity.end(), nan);
  std::fill(candidate.acceleration.begin(), candidate.acceleration.end(), nan);

  // position_available=false 表示没有位置命令；即使调用方缓冲仍保留有限数值，
  // 也不得读取或据此生成候选历史。velocity/acceleration 不参与候选差分计算。
  if (!command.position_available)
  {
    return;
  }

  if (
    history.position.size() != num_joints || limits.size() != num_joints ||
    command.position.data == nullptr || command.position.size < num_joints)
  {
    return;
  }

  // 连续关节统一展开：写入和检查使用同一个展开位置，不能对差值取模后写入整圈位置。
  for (size_t i = 0; i < num_joints; ++i)
  {
    double position = command.position.data[i];
    if (limits[i].continuous)
    {
      position = history.position[i] + std::remainder(position - history.position[i], kTwoPi);
      command.position.data[i] = position;
    }
    candidate.position[i] = position;
  }

  // 位置未变化也不能证明速度和加速度历史有效：非零速度对应的保持命令仍可能
  // 需要超限加速度才能停下。历史无效或周期异常时保持无效，交由检查拒绝。
  const bool dt_valid = std::isfinite(dt) && dt > 0.0;
  if (!dt_valid || !history.valid)
  {
    return;
  }

  candidate.valid = true;
  candidate.velocity_valid = true;
  candidate.acceleration_valid = history.velocity_valid;
  for (size_t i = 0; i < num_joints; ++i)
  {
    candidate.velocity[i] = (candidate.position[i] - history.position[i]) / dt;
    if (history.velocity_valid)
    {
      candidate.acceleration[i] = (candidate.velocity[i] - history.velocity[i]) / dt;
    }
  }
}

void establish_command_history_baseline(
  CommandHistory & history, const std::vector<double> & last_positions,
  size_t num_joints, bool stationary)
{
  ensure_command_history_storage(history, num_joints);
  const size_t position_count = std::min(last_positions.size(), num_joints);
  std::copy_n(last_positions.begin(), position_count, history.position.begin());
  if (position_count < num_joints)
  {
    std::fill(
      history.position.begin() + static_cast<std::ptrdiff_t>(position_count),
      history.position.end(), 0.0);
  }
  std::fill(history.velocity.begin(), history.velocity.end(), 0.0);
  std::fill(history.acceleration.begin(), history.acceleration.end(), 0.0);
  history.period = 0.0;
  history.sequence = 0;
  history.valid = stationary;
  history.velocity_valid = stationary;
  history.acceleration_valid = stationary;
}

void invalidate_command_history(CommandHistory & history)
{
  // 保留最后写入位置，供显式基准重建使用；速度/加速度不再可信，填 NaN 防止被误用。
  history.valid = false;
  history.velocity_valid = false;
  history.acceleration_valid = false;
  std::fill(
    history.velocity.begin(), history.velocity.end(),
    std::numeric_limits<double>::quiet_NaN());
  std::fill(
    history.acceleration.begin(), history.acceleration.end(),
    std::numeric_limits<double>::quiet_NaN());
}

void copy_command_history(
  CommandHistory & target, const CommandHistory & source, size_t num_joints)
{
  ensure_command_history_storage(target, num_joints);
  if (
    source.position.size() < num_joints || source.velocity.size() < num_joints ||
    source.acceleration.size() < num_joints)
  {
    invalidate_command_history(target);
    return;
  }
  std::copy_n(source.position.begin(), num_joints, target.position.begin());
  std::copy_n(source.velocity.begin(), num_joints, target.velocity.begin());
  std::copy_n(source.acceleration.begin(), num_joints, target.acceleration.begin());
  target.valid = source.valid;
  target.velocity_valid = source.velocity_valid;
  target.acceleration_valid = source.acceleration_valid;
  target.period = source.period;
  target.sequence = source.sequence;
}

FaultDetail check_final_command(
  JointCommandView command, const FinalCommandCheckContext & context)
{
  // 检查入口只读：不修改 command/限值/历史，不提交积分、不写命令。
  const auto input_error = [](int joint, int component, double value) {
    FaultDetail detail{StopReason::InvalidInput, joint, component, value, 0.0};
    detail.status = CheckStatus::InputError;
    return detail;
  };
  const auto violation = [](StopReason reason, ConstraintType type, int joint, double value,
                            double limit, double allowed_lower, double allowed_upper) {
    FaultDetail detail{reason, joint, -1, value, limit};
    detail.status = CheckStatus::ConstraintViolation;
    detail.constraint = type;
    detail.allowed_lower = allowed_lower;
    detail.allowed_upper = allowed_upper;
    return detail;
  };

  const size_t num_joints = context.num_joints;
  // C0：输出本身是否可计算/写入，以及正常跟踪是否被允许，两者分开判断。
  // 故障保持/停止命令只要具备有效命令基准即可检查，不因为不处于 Running 被误拒绝。
  if (!context.command_baseline_valid)
  {
    FaultDetail detail;
    detail.reason = StopReason::ExecutionNotReady;
    detail.status = CheckStatus::NotReady;
    return detail;
  }
  if (context.require_normal_tracking && !context.normal_tracking_allowed)
  {
    FaultDetail detail;
    detail.reason = StopReason::ExecutionNotReady;
    detail.status = CheckStatus::NotReady;
    return detail;
  }
  if (context.limits == nullptr || !context.last_commanded.position_available)
  {
    FaultDetail detail;
    detail.reason = StopReason::ExecutionNotReady;
    detail.status = CheckStatus::NotReady;
    return detail;
  }
  // context.dt 由调用方显式提供，供后续受限命令生成使用；本轮的接受/拒绝不依赖 dt，
  // 周期合法性由调用方的输入检查负责，避免异常保持命令被周期值再次拦截。
  const auto & limits = *context.limits;
  const auto & history = context.last_commanded;
  // 已写入命令快照必须是完整 q/v/a；字段不可用时不能读取缓冲残留。
  if (
    !history.velocity_available || !history.acceleration_available ||
    limits.size() != num_joints || history.position.size < num_joints ||
    history.velocity.size < num_joints || history.acceleration.size < num_joints ||
    history.position.data == nullptr || history.velocity.data == nullptr ||
    history.acceleration.data == nullptr)
  {
    return input_error(-1, -1, 0.0);
  }

  // C1：命令位置、速度、加速度必须可用、尺寸正确且全部有限。
  // available=false 是“字段未提供”，与数组内容无关；加速度是否可信由
  // reference_acceleration_available / command_acceleration_trustworthy 另行表达，
  // 只影响加速度限值检查，不能把缺失字段变成可接受输入。
  if (
    !command.position_available || !command.velocity_available ||
    !command.acceleration_available ||
    command.position.size < num_joints ||
    command.velocity.size < num_joints ||
    command.acceleration.size < num_joints ||
    command.position.data == nullptr || command.velocity.data == nullptr ||
    command.acceleration.data == nullptr)
  {
    return input_error(-1, -1, 0.0);
  }
  for (size_t i = 0; i < num_joints; ++i)
  {
    double value = command.position.data[i];
    bool finite = std::isfinite(value);
    if (finite && !std::isfinite(command.velocity.data[i]))
    {
      value = command.velocity.data[i];
      finite = false;
    }
    if (finite && !std::isfinite(command.acceleration.data[i]))
    {
      value = command.acceleration.data[i];
      finite = false;
    }
    if (!finite)
    {
      return input_error(static_cast<int>(i), -1, value);
    }
  }

  // 固定优先级：字段检查 → CommandPosition → CommandVelocity → CommandAcceleration →
  // CommandStepPosition；历史差分检查放在其后，避免改变已有字段检查的拒绝顺序。
  const auto history_invalid = []() {
    FaultDetail detail;
    detail.reason = StopReason::CommandHistoryInvalid;
    detail.status = CheckStatus::NotReady;
    detail.constraint = ConstraintType::None;
    return detail;
  };

  const CommandHistory * formal_history = context.history;
  const CommandHistory * candidate_history = context.candidate_history;
  bool history_checks_needed = false;
  for (const auto & limit : limits)
  {
    if (
      (limit.velocity_check_enabled && limit.velocity_limited) ||
      (limit.acceleration_check_enabled && limit.acceleration_limited))
    {
      history_checks_needed = true;
      break;
    }
    if (limit.velocity_step_check_enabled)
    {
      const double max_step =
        context.velocity_step_from_array ? limit.max_velocity_step
                                         : context.legacy_max_velocity_step;
      if (max_step > 0.0)
      {
        history_checks_needed = true;
        break;
      }
    }
  }
  if (history_checks_needed)
  {
    if (formal_history == nullptr || candidate_history == nullptr)
    {
      return history_invalid();
    }
    if (!candidate_history->valid)
    {
      return history_invalid();
    }
    // 异常周期不能用来放宽本次差分：明显大于上一条历史的周期视为跳周期，
    // 历史失效并要求重新建立基准。正常周期抖动与零位置变化的保持命令不应触发。
    bool position_changed = false;
    for (size_t i = 0; i < num_joints; ++i)
    {
      if (candidate_history->position[i] != formal_history->position[i])
      {
        position_changed = true;
        break;
      }
    }
    if (
      position_changed && formal_history->period > 0.0 &&
      context.dt > 3.0 * formal_history->period)
    {
      return history_invalid();
    }
  }

  for (size_t i = 0; i < num_joints; ++i)
  {
    const JointCommandLimit & limit = limits[i];
    if (
      limit.position_check_enabled && limit.position_limited &&
      (command.position.data[i] < limit.runtime_lower ||
       command.position.data[i] > limit.runtime_upper))
    {
      const double bound = command.position.data[i] < limit.runtime_lower
                             ? limit.runtime_lower
                             : limit.runtime_upper;
      return violation(StopReason::JointLimit, ConstraintType::CommandPosition,
                       static_cast<int>(i), command.position.data[i], bound,
                       limit.runtime_lower, limit.runtime_upper);
    }
  }

  for (size_t i = 0; i < num_joints; ++i)
  {
    const JointCommandLimit & limit = limits[i];
    if (limit.velocity_check_enabled && limit.velocity_limited)
    {
      const double value = std::abs(command.velocity.data[i]);
      if (value > limit.max_velocity)
      {
        return violation(StopReason::VelocityLimit, ConstraintType::CommandVelocity,
                         static_cast<int>(i), value, limit.max_velocity,
                         -limit.max_velocity, limit.max_velocity);
      }
    }
  }

  for (size_t i = 0; i < num_joints; ++i)
  {
    const JointCommandLimit & limit = limits[i];
    // 参考加速度不可用时，command.accelerations 只包含导纳加速度偏移，
    // 不能据此声称最终位置命令满足加速度限制。字段有限性仍然检查，但约束跳过，
    // 并在诊断中记录“加速度信息不可信 / 未检查加速度上限”。
    if (
      (context.reference_acceleration_available || context.command_acceleration_trustworthy) &&
      limit.acceleration_check_enabled && limit.acceleration_limited)
    {
      const double value = std::abs(command.acceleration.data[i]);
      if (value > limit.max_acceleration)
      {
        return violation(StopReason::AccelerationLimit, ConstraintType::CommandAcceleration,
                         static_cast<int>(i), value, limit.max_acceleration,
                         -limit.max_acceleration, limit.max_acceleration);
      }
    }
  }

  for (size_t i = 0; i < num_joints; ++i)
  {
    const JointCommandLimit & limit = limits[i];
    if (!limit.step_check_enabled)
    {
      continue;
    }
    const double max_step =
      context.position_step_from_array ? limit.max_position_step
                                       : context.legacy_max_position_step;
    if (max_step <= 0.0)
    {
      continue;
    }
    double delta = command.position.data[i] - history.position.data[i];
    if (limit.continuous)
    {
      delta = std::remainder(delta, kTwoPi);
    }
    if (std::abs(delta) > max_step)
    {
      return violation(StopReason::StepLimit, ConstraintType::CommandStepPosition,
                       static_cast<int>(i), delta, max_step, -max_step, max_step);
    }
  }

  // 位置指令差分检查：只读取基于正式历史计算的候选历史。
  // v_cmd = (q_cmd - q_hist)/dt；a_cmd = (v_cmd - v_hist)/dt。
  if (formal_history != nullptr && candidate_history != nullptr && candidate_history->valid)
  {
    for (size_t i = 0; i < num_joints; ++i)
    {
      const JointCommandLimit & limit = limits[i];
      if (limit.velocity_check_enabled && limit.velocity_limited)
      {
        const double value = std::abs(candidate_history->velocity[i]);
        if (value > limit.max_velocity)
        {
          return violation(
            StopReason::VelocityLimit, ConstraintType::CommandVelocityFromHistory,
            static_cast<int>(i), value, limit.max_velocity, -limit.max_velocity,
            limit.max_velocity);
        }
      }

      if (limit.acceleration_check_enabled && limit.acceleration_limited)
      {
        if (!candidate_history->acceleration_valid)
        {
          return history_invalid();
        }
        const double value = std::abs(candidate_history->acceleration[i]);
        if (value > limit.max_acceleration)
        {
          return violation(
            StopReason::AccelerationLimit, ConstraintType::CommandAccelerationFromHistory,
            static_cast<int>(i), value, limit.max_acceleration, -limit.max_acceleration,
            limit.max_acceleration);
        }
      }

      if (limit.velocity_step_check_enabled)
      {
        const double max_step =
          context.velocity_step_from_array ? limit.max_velocity_step
                                           : context.legacy_max_velocity_step;
        if (max_step <= 0.0)
        {
          continue;
        }
        if (formal_history == nullptr || !formal_history->velocity_valid)
        {
          return history_invalid();
        }
        const double delta = candidate_history->velocity[i] - formal_history->velocity[i];
        if (std::abs(delta) > max_step)
        {
          return violation(
            StopReason::VelocityStepLimit, ConstraintType::CommandStepVelocity,
            static_cast<int>(i), delta, max_step, -max_step, max_step);
        }
      }
    }
  }

  return FaultDetail{};
}

}  // namespace admittance_controller
