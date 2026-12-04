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

#include "moon_jtac_controller/trajectory_sampler.hpp"

#include <algorithm>
#include <cmath>

namespace moon_jtac_controller
{
bool TrajectorySampler::sample_into(
  const PreparedTrajectory & trajectory, double time, std::vector<double> & position,
  std::vector<double> & velocity, std::vector<double> & acceleration,
  size_t & segment_index, bool & at_trajectory_end,
  ReferenceAccelerationSource * acceleration_source) const
{
  if (acceleration_source != nullptr)
  {
    *acceleration_source = ReferenceAccelerationSource::None;
  }
  const auto & waypoints = trajectory.waypoints();
  const size_t joint_count = trajectory.joint_count();
  const bool segment_count_valid =
    waypoints.size() <= 1 ? trajectory.segments().empty()
                          : trajectory.segments().size() == waypoints.size() - 1;
  if (
    waypoints.empty() || joint_count == 0 || !std::isfinite(time) || time < 0.0 ||
    position.size() != joint_count || velocity.size() != joint_count ||
    acceleration.size() != joint_count || !segment_count_valid)
  {
    return false;
  }

  // 单点轨迹按保持处理：不构造零持续时间段。
  if (waypoints.size() == 1)
  {
    std::copy_n(waypoints.front().position.begin(), joint_count, position.begin());
    std::fill(velocity.begin(), velocity.end(), 0.0);
    std::fill(acceleration.begin(), acceleration.end(), 0.0);
    segment_index = 0;
    at_trajectory_end = true;
    if (acceleration_source != nullptr)
    {
      // 单点保持没有插值多项式，但“保持常量”的加速度按定义为 0，
      // 这是有明确来源的零，不是未初始化的占位值。
      *acceleration_source = ReferenceAccelerationSource::HoldConstant;
    }
    return true;
  }

  size_t segment = 0;
  double u = 0.0;
  if (time >= waypoints.back().time)
  {
    segment = trajectory.segments().size() - 1;
    u = trajectory.segments()[segment].duration;
    at_trajectory_end = true;
  }
  else
  {
    // 内部路点属于右侧段：time 恰好等于路点时选择从该点开始的段。
    while (
      segment + 1 < waypoints.size() && time >= waypoints[segment + 1].time)
    {
      ++segment;
    }
    u = time - trajectory.segments()[segment].start_time;
    at_trajectory_end = false;
  }

  const auto & segment_data = trajectory.segments()[segment];
  if (
    segment_data.coefficients.size() != joint_count ||
    !std::isfinite(u) || u < 0.0)
  {
    return false;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    evaluate_polynomial(
      segment_data.coefficients[joint], u, position[joint], velocity[joint],
      acceleration[joint]);
    if (
      !std::isfinite(position[joint]) || !std::isfinite(velocity[joint]) ||
      !std::isfinite(acceleration[joint]))
    {
      return false;
    }
  }
  segment_index = segment;
  if (acceleration_source != nullptr)
  {
    *acceleration_source = ReferenceAccelerationSource::Polynomial;
  }
  return true;
}

TrajectorySample TrajectorySampler::sample(
  const PreparedTrajectory & trajectory, double time) const
{
  TrajectorySample result;
  const size_t joint_count = trajectory.joint_count();
  result.position.assign(joint_count, 0.0);
  result.velocity.assign(joint_count, 0.0);
  result.acceleration.assign(joint_count, 0.0);
  if (trajectory.empty())
  {
    result.at_trajectory_end = true;
    return result;
  }
  if (!sample_into(
        trajectory, time, result.position, result.velocity, result.acceleration,
        result.segment_index, result.at_trajectory_end, &result.acceleration_source))
  {
    result.at_trajectory_end = false;
    result.acceleration_source = ReferenceAccelerationSource::None;
  }
  return result;
}

}  // namespace moon_jtac_controller
