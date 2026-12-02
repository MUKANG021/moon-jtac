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

#ifndef MOON_JTAC_CONTROLLER__TRAJECTORY_SAMPLER_HPP_
#define MOON_JTAC_CONTROLLER__TRAJECTORY_SAMPLER_HPP_

#include <cstdint>
#include <vector>

#include "moon_jtac_controller/prepared_trajectory.hpp"

namespace moon_jtac_controller
{
/// 参考加速度的来源。None 表示本周期没有可用的参考加速度；
/// Polynomial 表示来自插值段多项式二阶导数；HoldConstant 表示单点保持，
/// 该点的加速度按定义恒为零。任何情况下都不能用“没有来源的初始化零值”冒充参考。
enum class ReferenceAccelerationSource : uint8_t
{
  None = 0,
  Polynomial,
  HoldConstant,
};

struct TrajectorySample
{
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> acceleration;
  size_t segment_index = 0;
  ReferenceAccelerationSource acceleration_source = ReferenceAccelerationSource::None;
  /// 仅表示采样时间已到达轨迹末点；不表示机械臂到位、停止或 Action 成功。
  bool at_trajectory_end = false;
};

/// 按轨迹时间从预计算的多项式段生成名义位置、速度、加速度。
/// 输出均为位置轨迹的同一多项式及其一阶、二阶导数；不访问硬件、Action 或执行状态。
class TrajectorySampler
{
public:
  /// 实时路径：把采样结果写入调用方预分配的缓冲区。
  /// 缓冲区长度必须等于轨迹关节数；本函数不分配内存、不解析 ROS 消息。
  bool sample_into(
    const PreparedTrajectory & trajectory, double time, std::vector<double> & position,
    std::vector<double> & velocity, std::vector<double> & acceleration,
    size_t & segment_index, bool & at_trajectory_end,
    ReferenceAccelerationSource * acceleration_source = nullptr) const;

  /// 非实时/测试便利接口；会按关节数分配结果向量。
  TrajectorySample sample(const PreparedTrajectory & trajectory, double time) const;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TRAJECTORY_SAMPLER_HPP_
