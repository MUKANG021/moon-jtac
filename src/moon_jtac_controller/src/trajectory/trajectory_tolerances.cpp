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
//
// 语义来源：ros2_controllers 2.54.1 joint_trajectory_controller/tolerances.hpp
// （BSD-3-Clause, Copyright 2013 PAL Robotics S.L.）。

#include "moon_jtac_controller/trajectory_tolerances.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace moon_jtac_controller
{
namespace
{
const JointToleranceRequest * find_tolerance(
  const std::vector<JointToleranceRequest> & tolerances,
  const std::string & joint_name)
{
  for (const auto & tolerance : tolerances)
  {
    if (tolerance.joint == joint_name)
    {
      return &tolerance;
    }
  }
  return nullptr;
}

ScalarTolerance resolve_project_tolerance(double global_default, double joint_default)
{
  ScalarTolerance result;
  if (joint_default > 0.0)
  {
    result.enabled = true;
    result.value = joint_default;
    result.source = ToleranceSource::JointDefault;
  }
  else if (global_default > 0.0)
  {
    result.enabled = true;
    result.value = global_default;
    result.source = ToleranceSource::GlobalDefault;
  }
  else
  {
    result.source = ToleranceSource::DefaultDisabled;
  }
  return result;
}

/// Action 覆盖规则：-1 关闭该项；正数覆盖；0/未指定回退到逐关节默认值，
/// 再回退到统一默认值。只有正默认值才启用检查。
ScalarTolerance resolve_action_tolerance(
  double global_default, double joint_default, double action_value)
{
  ScalarTolerance result;
  if (action_value < 0.0)
  {
    // 语义上 -1 取消该项；其它负值已在目标校验阶段拒绝。
    result.enabled = false;
    result.source = ToleranceSource::DisabledByAction;
    return result;
  }
  if (action_value > 0.0)
  {
    result.enabled = true;
    result.value = action_value;
    result.source = ToleranceSource::Action;
    return result;
  }
  return resolve_project_tolerance(global_default, joint_default);
}

double joint_override(const std::vector<double> & values, size_t index)
{
  return index < values.size() ? values[index] : 0.0;
}

bool defaults_size_valid(const std::vector<double> & values, size_t joint_count)
{
  return values.empty() || values.size() == joint_count;
}

bool action_value_valid(double value)
{
  return std::isfinite(value) && (value == -1.0 || value >= 0.0);
}

/// 名称映射与数值合法性检查。虽然 TrajectoryValidator 已在接收阶段做过一次，
/// 本模块仍保持独立可测试：不依赖 ROS 节点、硬件或 Action 运行时。
bool validate_action_tolerances(
  const std::vector<JointToleranceRequest> & tolerances,
  const std::vector<std::string> & configured_joints, const std::string & prefix,
  TrajectoryValidationError & error)
{
  const std::unordered_set<std::string> configured(
    configured_joints.begin(), configured_joints.end());
  std::unordered_set<std::string> seen;
  for (size_t index = 0; index < tolerances.size(); ++index)
  {
    const auto & tolerance = tolerances[index];
    const std::string entry = prefix + "[" + std::to_string(index) + "]";
    if (tolerance.joint.empty())
    {
      error = {
        entry + ".name", TrajectoryValidationError::kNoPoint, "", "关节名不能为空"};
      return false;
    }
    if (configured.count(tolerance.joint) == 0)
    {
      error = {
        entry + ".name", TrajectoryValidationError::kNoPoint, tolerance.joint,
        "容差包含未配置关节"};
      return false;
    }
    if (!seen.insert(tolerance.joint).second)
    {
      error = {
        entry + ".name", TrajectoryValidationError::kNoPoint, tolerance.joint,
        "容差包含重复关节"};
      return false;
    }
    if (
      !action_value_valid(tolerance.position) ||
      !action_value_valid(tolerance.velocity) ||
      !action_value_valid(tolerance.acceleration))
    {
      error = {
        entry, TrajectoryValidationError::kNoPoint, tolerance.joint,
        "容差数值必须有限，且为 0、-1 或非负数"};
      return false;
    }
  }
  return true;
}
}  // namespace

bool build_tolerance_snapshot(
  const TrajectoryRequest & request,
  const std::vector<std::string> & configured_joints,
  const ToleranceDefaults & defaults, const std::vector<bool> & continuous,
  TrajectoryToleranceSnapshot & snapshot, TrajectoryValidationError & error)
{
  error = TrajectoryValidationError{};
  snapshot = TrajectoryToleranceSnapshot{};
  const size_t joint_count = configured_joints.size();
  if (joint_count == 0 || continuous.size() != joint_count)
  {
    error = {
      "controller.joints", TrajectoryValidationError::kNoPoint, "",
      "容差快照需要非空关节列表和逐关节连续标志"};
    return false;
  }
  if (
    !defaults_size_valid(defaults.path_position_per_joint, joint_count) ||
    !defaults_size_valid(defaults.goal_position_per_joint, joint_count) ||
    !defaults_size_valid(defaults.goal_velocity_per_joint, joint_count) ||
    !defaults_size_valid(defaults.following_position_per_joint, joint_count) ||
    !defaults_size_valid(defaults.completion_position_per_joint, joint_count) ||
    !defaults_size_valid(defaults.completion_velocity_per_joint, joint_count))
  {
    error = {
      "controller.tolerances", TrajectoryValidationError::kNoPoint, "",
      "逐关节默认容差数组长度必须为空或等于关节数"};
    return false;
  }

  if (
    !validate_action_tolerances(
      request.path_tolerance, configured_joints, "goal.path_tolerance", error) ||
    !validate_action_tolerances(
      request.goal_tolerance, configured_joints, "goal.goal_tolerance", error))
  {
    return false;
  }

  if (!request.goal_time_tolerance.valid)
  {
    error = {
      "goal.goal_time_tolerance", TrajectoryValidationError::kNoPoint, "",
      "goal_time_tolerance 编码非法"};
    return false;
  }
  const double goal_time_tolerance =
    static_cast<double>(request.goal_time_tolerance.nanoseconds) / 1e9;
  if (!std::isfinite(goal_time_tolerance) || goal_time_tolerance < 0.0)
  {
    error = {
      "goal.goal_time_tolerance", TrajectoryValidationError::kNoPoint, "",
      "goal_time_tolerance 必须有限且非负"};
    return false;
  }
  snapshot.action_goal_time_tolerance = goal_time_tolerance;
  snapshot.completion_timeout = defaults.completion_timeout;

  snapshot.path.resize(joint_count);
  snapshot.goal.resize(joint_count);
  snapshot.following.resize(joint_count);
  snapshot.completion.resize(joint_count);

  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    const std::string & name = configured_joints[joint];
    const auto * path_tolerance = find_tolerance(request.path_tolerance, name);
    const auto * goal_tolerance = find_tolerance(request.goal_tolerance, name);

    auto & path = snapshot.path[joint];
    auto & goal_state = snapshot.goal[joint];
    auto & following = snapshot.following[joint];
    auto & completion = snapshot.completion[joint];
    path.continuous = continuous[joint];
    goal_state.continuous = continuous[joint];
    following.continuous = continuous[joint];
    completion.continuous = continuous[joint];

    // 路径容差：位置有默认值；速度只由 Action 显式启用。
    path.position = resolve_action_tolerance(
      defaults.path_position,
      joint_override(defaults.path_position_per_joint, joint),
      path_tolerance == nullptr ? 0.0 : path_tolerance->position);
    path.velocity = resolve_action_tolerance(
      0.0, 0.0, path_tolerance == nullptr ? 0.0 : path_tolerance->velocity);
    const double path_acceleration =
      path_tolerance == nullptr ? 0.0 : path_tolerance->acceleration;
    if (path_acceleration > 0.0)
    {
      error = {
        "goal.path_tolerance.acceleration", TrajectoryValidationError::kNoPoint, name,
        "第一版没有加速度反馈，不能启用正加速度容差"};
      return false;
    }

    goal_state.position = resolve_action_tolerance(
      defaults.goal_position,
      joint_override(defaults.goal_position_per_joint, joint),
      goal_tolerance == nullptr ? 0.0 : goal_tolerance->position);
    goal_state.velocity = resolve_action_tolerance(
      defaults.goal_velocity,
      joint_override(defaults.goal_velocity_per_joint, joint),
      goal_tolerance == nullptr ? 0.0 : goal_tolerance->velocity);
    const double goal_acceleration =
      goal_tolerance == nullptr ? 0.0 : goal_tolerance->acceleration;
    if (goal_acceleration > 0.0)
    {
      error = {
        "goal.goal_tolerance.acceleration", TrajectoryValidationError::kNoPoint, name,
        "第一版没有加速度反馈，不能启用正加速度容差"};
      return false;
    }

    // 跟随保护与收尾条件属于项目配置，不受 Action 的 -1 影响。
    following.position = resolve_project_tolerance(
      defaults.following_position,
      joint_override(defaults.following_position_per_joint, joint));
    completion.position = resolve_project_tolerance(
      defaults.completion_position,
      joint_override(defaults.completion_position_per_joint, joint));
    completion.velocity = resolve_project_tolerance(
      defaults.completion_velocity,
      joint_override(defaults.completion_velocity_per_joint, joint));
  }
  return true;
}

bool any_tolerance_enabled(const std::vector<JointTolerances> & tolerances)
{
  for (const auto & joint : tolerances)
  {
    if (joint.position.enabled || joint.velocity.enabled || joint.acceleration.enabled)
    {
      return true;
    }
  }
  return false;
}

double joint_error(double actual_minus_reference, bool continuous)
{
  if (!continuous || !std::isfinite(actual_minus_reference))
  {
    return actual_minus_reference;
  }
  constexpr double kPi = 3.14159265358979323846;
  return std::remainder(actual_minus_reference, 2.0 * kPi);
}

ToleranceCheckResult check_tolerances(
  const std::vector<JointTolerances> & tolerances,
  const std::vector<double> & position_error,
  const std::vector<double> * velocity_error,
  admittance_controller::ConstraintType position_component,
  admittance_controller::ConstraintType velocity_component)
{
  ToleranceCheckResult result;
  if (tolerances.size() != position_error.size())
  {
    result.status = admittance_controller::CheckStatus::InputError;
    return result;
  }
  if (velocity_error != nullptr && velocity_error->size() != tolerances.size())
  {
    result.status = admittance_controller::CheckStatus::InputError;
    return result;
  }

  double worst_ratio = 0.0;
  bool violated = false;
  for (size_t joint = 0; joint < tolerances.size(); ++joint)
  {
    const auto & tolerance = tolerances[joint];
    if (tolerance.position.enabled)
    {
      const double error = position_error[joint];
      if (!std::isfinite(error))
      {
        result.status = admittance_controller::CheckStatus::InputError;
        result.joint = static_cast<int>(joint);
        result.component = position_component;
        result.error = error;
        result.limit = tolerance.position.value;
        return result;
      }
      const double magnitude = std::abs(error);
      if (magnitude > tolerance.position.value)
      {
        const double ratio = magnitude / tolerance.position.value;
        if (!violated || ratio > worst_ratio)
        {
          violated = true;
          worst_ratio = ratio;
          result.joint = static_cast<int>(joint);
          result.component = position_component;
          result.error = error;
          result.limit = tolerance.position.value;
        }
      }
    }

    if (tolerance.velocity.enabled)
    {
      if (velocity_error == nullptr)
      {
        result.status = admittance_controller::CheckStatus::NotReady;
        result.joint = static_cast<int>(joint);
        result.component = velocity_component;
        result.limit = tolerance.velocity.value;
        return result;
      }
      const double error = (*velocity_error)[joint];
      if (!std::isfinite(error))
      {
        result.status = admittance_controller::CheckStatus::InputError;
        result.joint = static_cast<int>(joint);
        result.component = velocity_component;
        result.error = error;
        result.limit = tolerance.velocity.value;
        return result;
      }
      const double magnitude = std::abs(error);
      if (magnitude > tolerance.velocity.value)
      {
        const double ratio = magnitude / tolerance.velocity.value;
        if (!violated || ratio > worst_ratio)
        {
          violated = true;
          worst_ratio = ratio;
          result.joint = static_cast<int>(joint);
          result.component = velocity_component;
          result.error = error;
          result.limit = tolerance.velocity.value;
        }
      }
    }
  }

  result.status = violated
    ? admittance_controller::CheckStatus::ConstraintViolation
    : admittance_controller::CheckStatus::Pass;
  return result;
}

}  // namespace moon_jtac_controller
