// Copyright (c) 2025 ros2_control Development Team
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

#include "admittance_controller/wrench_processor.hpp"

#include <cmath>

namespace admittance_controller
{

bool WrenchProcessor::process(
  const Wrench6d & measured_wrench, const Eigen::Matrix3d & rot_world_sensor,
  const Eigen::Matrix3d & rot_world_cog, const Eigen::Matrix3d & rot_world_base)
{
  // 测量、变换与滤波参数检查。任一无效时不进入候选计算。
  if (
    !measured_wrench.allFinite() || !rot_world_sensor.allFinite() ||
    !rot_world_cog.allFinite() || !rot_world_base.allFinite() ||
    !parameters_.end_effector_weight.allFinite() || !parameters_.cog_pos.allFinite() ||
    !std::isfinite(parameters_.filter_coefficient) || parameters_.filter_coefficient < 0.0 ||
    parameters_.filter_coefficient > 1.0)
  {
    return false;
  }

  // 在固定尺寸的局部候选中计算；正式 output_ 在全部检查通过前不被改写。
  WrenchProcessorOutput candidate;

  // 传感器系 -> world 系。
  candidate.world_raw.head<3>() = rot_world_sensor * measured_wrench.head<3>();
  candidate.world_raw.tail<3>() = rot_world_sensor * measured_wrench.tail<3>();

  // 重力补偿：先扣力，再按质心位置扣等效力矩（符号与坐标系沿用现有实现）。
  candidate.world_raw[2] -= parameters_.end_effector_weight[2];
  candidate.world_raw.tail<3>() -=
    (rot_world_cog * parameters_.cog_pos).cross(parameters_.end_effector_weight);

  // 指数平滑：w_f,k = α·w_k + (1−α)·w_f,k−1。
  // 记忆保存在 world 系；普通更新只读改写，不清零。
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    candidate.world_filtered[i] =
      parameters_.filter_coefficient * candidate.world_raw[i] +
      (1.0 - parameters_.filter_coefficient) * memory_.world_filtered[i];
  }

  // world 系 -> base 系（rot_world_base 的转置）。
  const Eigen::Matrix3d rot_base_world = rot_world_base.transpose();
  candidate.base_raw.head<3>() = rot_base_world * candidate.world_raw.head<3>();
  candidate.base_raw.tail<3>() = rot_base_world * candidate.world_raw.tail<3>();
  candidate.base_filtered.head<3>() = rot_base_world * candidate.world_filtered.head<3>();
  candidate.base_filtered.tail<3>() = rot_base_world * candidate.world_filtered.tail<3>();

  // 候选输出有限性检查：中间运算溢出产生 NaN/Inf 时整周期拒绝，不污染记忆。
  if (
    !candidate.world_raw.allFinite() || !candidate.world_filtered.allFinite() ||
    !candidate.base_raw.allFinite() || !candidate.base_filtered.allFinite())
  {
    return false;
  }

  // 全部检查通过后提交：正式输出与本周期滤波记忆同时更新。
  output_ = candidate;
  memory_.world_filtered = candidate.world_filtered;
  return true;
}

}  // namespace admittance_controller
