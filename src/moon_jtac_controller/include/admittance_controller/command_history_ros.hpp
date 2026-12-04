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

#ifndef ADMITTANCE_CONTROLLER__COMMAND_HISTORY_ROS_HPP_
#define ADMITTANCE_CONTROLLER__COMMAND_HISTORY_ROS_HPP_

/// ROS 兼容层：只把消息容器适配成纯命令视图，不进入纯执行库。
/// `command_history.hpp` 与纯执行 target 不得包含本文件或消息头。

#include "admittance_controller/command_history.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace admittance_controller
{
/// 只读视图：调用期间消息必须保持有效，视图不拥有数值。
inline JointCommandView view(const trajectory_msgs::msg::JointTrajectoryPoint & point)
{
  JointCommandView result;
  result.position = {point.positions.data(), point.positions.size()};
  result.velocity = {point.velocities.data(), point.velocities.size()};
  result.acceleration = {point.accelerations.data(), point.accelerations.size()};
  result.position_available = !point.positions.empty();
  result.velocity_available = !point.velocities.empty();
  result.acceleration_available = !point.accelerations.empty();
  return result;
}

/// 可写视图：连续关节展开会原地修改消息中的 positions。
inline MutableJointCommandView mutable_view(
  trajectory_msgs::msg::JointTrajectoryPoint & point)
{
  MutableJointCommandView result;
  result.position = {point.positions.data(), point.positions.size()};
  result.velocity = {point.velocities.data(), point.velocities.size()};
  result.acceleration = {point.accelerations.data(), point.accelerations.size()};
  result.position_available = !point.positions.empty();
  result.velocity_available = !point.velocities.empty();
  result.acceleration_available = !point.accelerations.empty();
  return result;
}
}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__COMMAND_HISTORY_ROS_HPP_
