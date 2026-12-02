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

#ifndef ADMITTANCE_CONTROLLER__BRAKE_FEASIBILITY_HPP_
#define ADMITTANCE_CONTROLLER__BRAKE_FEASIBILITY_HPP_

#include <cstddef>
#include <vector>

#include "admittance_controller/fault_types.hpp"

namespace admittance_controller
{
/// 制动可行性检查的显式输入。所有数组长度必须等于 num_joints。
/// 可选数组由 enabled 标志决定是否读取；nullptr 或 enabled=false 时忽略。
struct BrakeFeasibilityInput
{
  size_t num_joints = 0;
  const std::vector<double> * position = nullptr;
  const std::vector<double> * velocity = nullptr;
  const std::vector<double> * lower = nullptr;
  const std::vector<double> * upper = nullptr;
  const std::vector<double> * deceleration = nullptr;
  const std::vector<double> * position_margin = nullptr;
  const std::vector<double> * following_error = nullptr;
  const std::vector<double> * acceleration_limit = nullptr;
  const std::vector<double> * velocity_step_limit = nullptr;
  bool acceleration_limit_enabled = false;
  bool velocity_step_limit_enabled = false;
  double settle_duration = 0.0;
  double timeout = 0.0;
  double dt = 0.0;
};

/**
 * @brief 制动可行性：保守连续估计 + 有界离散预测。
 *
 * 对每个关节按当前速度、有效减速度、周期、跟随误差和位置余量估计所需空间，
 * 再按同一离散减速关系做有上限的预测；任一关节越界或时间不足即失败。
 * 只读，不修改任何输入。
 */
bool check_brake_feasibility(
  const BrakeFeasibilityInput & input, FaultDetail & detail);

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__BRAKE_FEASIBILITY_HPP_
