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

#ifndef ADMITTANCE_CONTROLLER__JOINT_COMMAND_TYPES_HPP_
#define ADMITTANCE_CONTROLLER__JOINT_COMMAND_TYPES_HPP_

#include <cstddef>
#include <vector>

namespace admittance_controller
{
/// C++17 的只读借用视图。调用方保证 data 在本次调用期间有效；
/// 核心不得保存指针或长度。size=0 表示该字段未提供。
template <typename T>
struct BorrowedSpan
{
  const T * data = nullptr;
  std::size_t size = 0;

  bool empty() const { return size == 0; }
};

/// C++17 的可写借用视图：只在同步调用期间有效，核心不得保存指针。
/// 用于连续关节位置展开等必须原地修改调用方数组的入口。
template <typename T>
struct BorrowedMutableSpan
{
  T * data = nullptr;
  std::size_t size = 0;

  bool empty() const { return size == 0; }
};

/// 实时输入视图：反馈或请求的 q/v/a 及逐字段可用性。
/// valid=false 表示该字段不可用，不得用 0 或上一次值代替。
struct JointSample
{
  BorrowedSpan<const double> position;
  BorrowedSpan<const double> velocity;
  BorrowedSpan<const double> acceleration;
  bool position_valid = false;
  bool velocity_valid = false;
  bool acceleration_valid = false;
  std::size_t joint_count = 0;
};

/// 非实时/候选命令的拥有型表示。空数组表示该字段未提供。
/// 顺序必须与配置的关节顺序一致。
struct JointCommand
{
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> acceleration;
  bool position_available = false;
  bool velocity_available = false;
  bool acceleration_available = false;
};

/// 命令出口使用的借用视图；只在同步写入调用期间有效。
struct JointCommandView
{
  BorrowedSpan<const double> position;
  BorrowedSpan<const double> velocity;
  BorrowedSpan<const double> acceleration;
  bool position_available = false;
  bool velocity_available = false;
  bool acceleration_available = false;

  std::size_t joint_count() const { return position.size; }
};

inline JointCommandView view(const JointCommand & command)
{
  JointCommandView result;
  result.position = {command.position.data(), command.position.size()};
  result.velocity = {command.velocity.data(), command.velocity.size()};
  result.acceleration = {command.acceleration.data(), command.acceleration.size()};
  result.position_available = command.position_available;
  result.velocity_available = command.velocity_available;
  result.acceleration_available = command.acceleration_available;
  return result;
}

/// 候选命令的可写视图：允许连续关节原地展开，随后可用只读视图检查/写入。
struct MutableJointCommandView
{
  BorrowedMutableSpan<double> position;
  BorrowedMutableSpan<double> velocity;
  BorrowedMutableSpan<double> acceleration;
  bool position_available = false;
  bool velocity_available = false;
  bool acceleration_available = false;

  std::size_t joint_count() const { return position.size; }
};

inline MutableJointCommandView mutable_view(JointCommand & command)
{
  MutableJointCommandView result;
  result.position = {command.position.data(), command.position.size()};
  result.velocity = {command.velocity.data(), command.velocity.size()};
  result.acceleration = {command.acceleration.data(), command.acceleration.size()};
  result.position_available = command.position_available;
  result.velocity_available = command.velocity_available;
  result.acceleration_available = command.acceleration_available;
  return result;
}

inline JointCommandView view(const MutableJointCommandView & command)
{
  JointCommandView result;
  result.position = {command.position.data, command.position.size};
  result.velocity = {command.velocity.data, command.velocity.size};
  result.acceleration = {command.acceleration.data, command.acceleration.size};
  result.position_available = command.position_available;
  result.velocity_available = command.velocity_available;
  result.acceleration_available = command.acceleration_available;
  return result;
}

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__JOINT_COMMAND_TYPES_HPP_
