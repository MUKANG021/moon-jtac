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

#include "admittance_controller/stop_generator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace admittance_controller
{
namespace
{
constexpr double kEpsilon = 1e-12;

bool finite_positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}
}  // namespace

bool StopGenerator::configure(size_t num_joints)
{
  if (num_joints == 0)
  {
    num_joints_ = 0;
    return false;
  }
  num_joints_ = num_joints;
  target_position_.assign(num_joints_, 0.0);
  reset();
  return true;
}

bool StopGenerator::buffers_ready() const
{
  return num_joints_ > 0 && target_position_.size() == num_joints_;
}

StopGeneratorResult StopGenerator::start(const StopGeneratorInput & input)
{
  // 先清除上一段轨迹，失败时不留下“仍处于活动状态”的半成品。
  reset();
  if (!buffers_ready() || input.num_joints != num_joints_)
  {
    return StopGeneratorResult::NotConfigured;
  }
  if (
    input.position == nullptr || input.velocity == nullptr || input.lower == nullptr ||
    input.upper == nullptr || input.deceleration == nullptr ||
    input.position_margin == nullptr)
  {
    return StopGeneratorResult::InvalidInput;
  }
  if (!input.history_valid || !input.velocity_valid)
  {
    return StopGeneratorResult::HistoryUnavailable;
  }

  initial_complete_ = true;
  for (size_t i = 0; i < num_joints_; ++i)
  {
    const double position = input.position[i];
    const double velocity = input.velocity[i];
    const double deceleration = input.deceleration[i];
    if (
      !std::isfinite(position) || !std::isfinite(velocity) || !finite_positive(deceleration) ||
      !std::isfinite(input.lower[i]) || !std::isfinite(input.upper[i]) ||
      input.lower[i] > input.upper[i] || !std::isfinite(input.position_margin[i]) ||
      input.position_margin[i] < 0.0 ||
      (input.acceleration_limit != nullptr &&
       (!std::isfinite(input.acceleration_limit[i]) || input.acceleration_limit[i] < 0.0)) ||
      (input.velocity_step_limit != nullptr &&
       (!std::isfinite(input.velocity_step_limit[i]) || input.velocity_step_limit[i] < 0.0)))
    {
      return StopGeneratorResult::InvalidInput;
    }

    const double speed = std::abs(velocity);
    const double direction = velocity > 0.0 ? 1.0 : (velocity < 0.0 ? -1.0 : 0.0);
    // 目标仅用于诊断/保持位置预测；实际停止命令由逐周期离散减速生成。
    const double distance =
      speed * speed / (2.0 * deceleration) + input.position_margin[i];
    const double target = position + direction * distance;
    if (!std::isfinite(target) || target < input.lower[i] || target > input.upper[i])
    {
      return StopGeneratorResult::TargetOutOfBounds;
    }

    target_position_[i] = target;
    initial_complete_ = initial_complete_ && speed <= kEpsilon;
  }

  active_ = true;
  return StopGeneratorResult::Ok;
}

StopState StopGenerator::initial_state(uint64_t stop_id) const
{
  StopState state;
  state.stop_id = stop_id;
  state.elapsed_time = 0.0;
  state.active = active_;
  state.complete = active_ && initial_complete_;
  return state;
}

StopGeneratorResult StopGenerator::step(
  const StopState & state, const StopGeneratorInput & input, double dt,
  StopGeneratorOutput & output) const
{
  if (!active_ || !buffers_ready() || !state.active || input.num_joints != num_joints_)
  {
    return StopGeneratorResult::NotConfigured;
  }
  if (!std::isfinite(dt) || dt <= 0.0)
  {
    return StopGeneratorResult::InvalidInput;
  }
  if (
    input.position == nullptr || input.velocity == nullptr || input.lower == nullptr ||
    input.upper == nullptr || input.deceleration == nullptr ||
    output.position == nullptr || output.velocity == nullptr ||
    output.acceleration == nullptr || output.target_position == nullptr)
  {
    return StopGeneratorResult::InvalidInput;
  }
  if (!input.history_valid || !input.velocity_valid)
  {
    return StopGeneratorResult::HistoryUnavailable;
  }

  bool all_stopped = true;
  double remaining_time = 0.0;
  for (size_t i = 0; i < num_joints_; ++i)
  {
    const double q_k = input.position[i];
    const double v_k = input.velocity[i];
    double b_k = input.deceleration[i];
    if (!std::isfinite(q_k) || !std::isfinite(v_k) || !finite_positive(b_k))
    {
      return StopGeneratorResult::InvalidInput;
    }
    if (input.acceleration_limit != nullptr && input.acceleration_limit[i] > 0.0)
    {
      b_k = std::min(b_k, input.acceleration_limit[i]);
    }
    if (input.velocity_step_limit != nullptr && input.velocity_step_limit[i] > 0.0)
    {
      b_k = std::min(b_k, input.velocity_step_limit[i] / dt);
    }
    if (!finite_positive(b_k))
    {
      return StopGeneratorResult::InvalidInput;
    }

    const double speed = std::abs(v_k);
    const double direction = v_k > 0.0 ? 1.0 : (v_k < 0.0 ? -1.0 : 0.0);
    const double next_speed = std::max(speed - b_k * dt, 0.0);
    const double v_next = direction * next_speed;
    const double q_next = q_k + v_next * dt;
    const double a_next = (v_next - v_k) / dt;

    if (!std::isfinite(q_next) || !std::isfinite(v_next) || !std::isfinite(a_next))
    {
      return StopGeneratorResult::InvalidInput;
    }
    if (q_next < input.lower[i] || q_next > input.upper[i])
    {
      return StopGeneratorResult::TargetOutOfBounds;
    }
    // 速度只能同向衰减或到零，不能越过零后反向。
    if (v_k != 0.0 && v_next * v_k < 0.0)
    {
      return StopGeneratorResult::InvalidInput;
    }

    output.position[i] = q_next;
    output.velocity[i] = v_next;
    output.acceleration[i] = a_next;
    output.target_position[i] = target_position_[i];

    if (next_speed > 0.0)
    {
      all_stopped = false;
      const double cycles = std::ceil(speed / (b_k * dt));
      remaining_time = std::max(remaining_time, cycles * dt);
    }
  }

  output.next_state.stop_id = state.stop_id;
  output.next_state.elapsed_time = state.elapsed_time + dt;
  output.next_state.active = true;
  output.next_state.complete = all_stopped;
  output.profile_complete = all_stopped;
  output.remaining_time = all_stopped ? 0.0 : remaining_time;
  return StopGeneratorResult::Ok;
}

void StopGenerator::reset()
{
  active_ = false;
  initial_complete_ = false;
}

}  // namespace admittance_controller
