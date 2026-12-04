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

#include "admittance_controller/brake_feasibility.hpp"

#include <algorithm>
#include <cmath>

namespace admittance_controller
{
namespace
{
// 制动可行性离散预测的硬上限；控制周期内绝不执行无界循环。
constexpr size_t kMaxBrakePredictionSteps = 10000;

bool array_ready(const std::vector<double> * values, size_t num_joints)
{
  return values != nullptr && values->size() == num_joints;
}
}  // namespace

bool check_brake_feasibility(
  const BrakeFeasibilityInput & input, FaultDetail & detail)
{
  detail = FaultDetail{};
  const size_t num_joints = input.num_joints;
  if (
    !array_ready(input.position, num_joints) || !array_ready(input.velocity, num_joints) ||
    !array_ready(input.lower, num_joints) || !array_ready(input.upper, num_joints) ||
    !array_ready(input.deceleration, num_joints) ||
    !array_ready(input.position_margin, num_joints) ||
    !array_ready(input.following_error, num_joints) ||
    (input.acceleration_limit_enabled &&
     !array_ready(input.acceleration_limit, num_joints)) ||
    (input.velocity_step_limit_enabled &&
     !array_ready(input.velocity_step_limit, num_joints)))
  {
    detail.reason = StopReason::StopNotAvailable;
    detail.status = CheckStatus::NotReady;
    return false;
  }
  const double dt = input.dt;
  if (!std::isfinite(dt) || dt <= 0.0)
  {
    detail = {StopReason::PeriodAnomaly, -1, -1, dt, 0.0};
    detail.status = CheckStatus::InputError;
    return false;
  }

  const auto & position = *input.position;
  const auto & velocity = *input.velocity;
  const auto & lower = *input.lower;
  const auto & upper = *input.upper;
  const auto & deceleration_config = *input.deceleration;
  const auto & position_margin = *input.position_margin;
  const auto & following_error = *input.following_error;
  const double settle_duration = input.settle_duration;
  const double timeout = input.timeout;

  const double settle_and_cycle = settle_duration + dt;
  if (settle_and_cycle > timeout)
  {
    detail.reason = StopReason::BrakeInfeasible;
    detail.status = CheckStatus::NotReady;
    detail.value = settle_and_cycle;
    detail.limit = timeout;
    return false;
  }

  for (size_t i = 0; i < num_joints; ++i)
  {
    const double q = position[i];
    const double v = velocity[i];
    if (!std::isfinite(q) || !std::isfinite(v))
    {
      detail = {StopReason::InvalidInput, static_cast<int>(i), -1, q, 0.0};
      detail.status = CheckStatus::InputError;
      return false;
    }

    double deceleration = deceleration_config[i];
    if (input.acceleration_limit_enabled)
    {
      deceleration = std::min(deceleration, (*input.acceleration_limit)[i]);
    }
    // 配置已保证停止减速度在最坏周期下满足速度步长限制；这里再按当前周期取保守值。
    if (input.velocity_step_limit_enabled && (*input.velocity_step_limit)[i] > 0.0)
    {
      deceleration = std::min(deceleration, (*input.velocity_step_limit)[i] / dt);
    }
    if (!std::isfinite(deceleration) || deceleration <= 0.0)
    {
      detail = {StopReason::BrakeInfeasible, static_cast<int>(i), -1, v, deceleration};
      detail.status = CheckStatus::NotReady;
      return false;
    }

    const double speed = std::abs(v);
    const double direction = v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0);
    const double extra_space =
      position_margin[i] + following_error[i] + speed * dt;
    const double required_space = speed * speed / (2.0 * deceleration) + extra_space;
    const double remaining_space =
      direction > 0.0 ? upper[i] - q
                      : (direction < 0.0 ? q - lower[i]
                                         : std::min(q - lower[i], upper[i] - q));
    if ((direction != 0.0 && required_space > remaining_space) || remaining_space < 0.0)
    {
      detail = {
        StopReason::BrakeInfeasible, static_cast<int>(i), -1, speed, deceleration};
      detail.status = CheckStatus::ConstraintViolation;
      detail.constraint = ConstraintType::CommandPosition;
      detail.allowed_lower = lower[i];
      detail.allowed_upper = upper[i];
      detail.required_space = required_space;
      detail.remaining_space = remaining_space;
      return false;
    }

    // 有界离散预测：使用与实际停止候选相同的逐周期减速关系。
    const double timeout_steps = std::ceil(timeout / dt) + 1.0;
    const size_t max_steps = timeout_steps < static_cast<double>(kMaxBrakePredictionSteps)
                               ? static_cast<size_t>(timeout_steps)
                               : kMaxBrakePredictionSteps;
    double predicted_position = q;
    double predicted_velocity = v;
    size_t steps = 0;
    while (predicted_velocity != 0.0 && steps < max_steps)
    {
      const double next_speed = std::max(std::abs(predicted_velocity) - deceleration * dt, 0.0);
      const double next_velocity =
        (predicted_velocity > 0.0 ? 1.0 : (predicted_velocity < 0.0 ? -1.0 : 0.0)) *
        next_speed;
      predicted_position += next_velocity * dt;
      predicted_velocity = next_velocity;
      ++steps;
      if (predicted_position < lower[i] || predicted_position > upper[i])
      {
        detail = {
          StopReason::BrakeInfeasible, static_cast<int>(i), -1, speed, deceleration};
        detail.status = CheckStatus::ConstraintViolation;
        detail.constraint = ConstraintType::CommandPosition;
        detail.allowed_lower = lower[i];
        detail.allowed_upper = upper[i];
        detail.required_space = required_space;
        detail.remaining_space = remaining_space;
        return false;
      }
    }
    if (predicted_velocity != 0.0)
    {
      detail = {StopReason::BrakeInfeasible, static_cast<int>(i), -1, speed, deceleration};
      detail.status = CheckStatus::NotReady;
      detail.value = static_cast<double>(steps) * dt;
      detail.limit = timeout;
      return false;
    }

    const double predicted_time = static_cast<double>(steps) * dt;
    const double required_time = predicted_time + settle_duration + dt;
    if (required_time > timeout + 1e-12)
    {
      detail = {StopReason::BrakeInfeasible, static_cast<int>(i), -1, speed, deceleration};
      detail.status = CheckStatus::NotReady;
      detail.value = required_time;
      detail.limit = timeout;
      return false;
    }

    const double final_position =
      predicted_position + direction * (position_margin[i] + following_error[i] +
                                        speed * dt);
    if (final_position < lower[i] || final_position > upper[i])
    {
      detail = {StopReason::BrakeInfeasible, static_cast<int>(i), -1, speed, deceleration};
      detail.status = CheckStatus::ConstraintViolation;
      detail.constraint = ConstraintType::CommandPosition;
      detail.allowed_lower = lower[i];
      detail.allowed_upper = upper[i];
      detail.required_space = required_space;
      detail.remaining_space = remaining_space;
      return false;
    }
  }
  return true;
}

}  // namespace admittance_controller
