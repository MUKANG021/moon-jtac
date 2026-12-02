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

#include "moon_jtac_controller/trajectory_validator.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace moon_jtac_controller
{
namespace
{
constexpr int64_t kNanosecondsPerSecond = 1000000000;

std::string indexed_field(const std::string & prefix, size_t index)
{
  return prefix + "[" + std::to_string(index) + "]";
}

bool tolerance_value_valid(double value)
{
  // JointTolerance 规范：0 使用默认值，-1 取消该项容差；其它负值无定义。
  return std::isfinite(value) && (value == -1.0 || value >= 0.0);
}
}  // namespace

std::string TrajectoryValidationError::format() const
{
  std::string message = field.empty() ? "goal" : field;
  if (point != kNoPoint)
  {
    message += " point=" + std::to_string(point);
  }
  if (!joint.empty())
  {
    message += " joint=" + joint;
  }
  message += ": " + reason;
  return message;
}

bool TrajectoryValidator::validate_tolerances(
  const std::vector<JointToleranceRequest> & tolerances,
  const std::string & field_prefix, const std::vector<std::string> & configured_joints,
  TrajectoryValidationError & error) const
{
  const std::unordered_set<std::string> configured(
    configured_joints.begin(), configured_joints.end());
  std::unordered_set<std::string> seen;
  for (size_t index = 0; index < tolerances.size(); ++index)
  {
    const auto & tolerance = tolerances[index];
    const std::string entry = indexed_field(field_prefix, index);
    if (tolerance.joint.empty())
    {
      error = {entry + ".name", TrajectoryValidationError::kNoPoint, "", "关节名不能为空"};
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
    const std::pair<const char *, double> values[] = {
      {"position", tolerance.position},
      {"velocity", tolerance.velocity},
      {"acceleration", tolerance.acceleration},
    };
    for (const auto & value : values)
    {
      if (!tolerance_value_valid(value.second))
      {
        error = {
          entry + "." + value.first, TrajectoryValidationError::kNoPoint, tolerance.joint,
          "容差数值必须有限，且为 0、-1 或非负数"};
        return false;
      }
    }
    // 第一版没有加速度反馈；显式正加速度容差不能被静默忽略或补零通过。
    if (tolerance.acceleration > 0.0)
    {
      error = {
        entry + ".acceleration", TrajectoryValidationError::kNoPoint, tolerance.joint,
        "第一版没有加速度反馈，不能启用正加速度容差"};
      return false;
    }
  }
  return true;
}

bool TrajectoryValidator::validate(
  const TrajectoryRequest & request,
  const std::vector<std::string> & configured_joints, const JointLimits & limits,
  PreparedTrajectory & prepared, TrajectoryValidationError & error,
  const TrajectoryStartState * start) const
{
  error = TrajectoryValidationError{};
  if (!validate_tolerances(
        request.path_tolerance, "goal.path_tolerance", configured_joints, error))
  {
    return false;
  }
  if (!validate_tolerances(
        request.goal_tolerance, "goal.goal_tolerance", configured_joints, error))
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
  if (request.goal_time_tolerance.nanoseconds < 0)
  {
    error = {
      "goal.goal_time_tolerance", TrajectoryValidationError::kNoPoint, "",
      "goal_time_tolerance 不能为负"};
    return false;
  }
  return validate(
    request.joint_names, request.points, configured_joints, limits, prepared, error,
    start);
}

bool TrajectoryValidator::validate(
  const std::vector<std::string> & joint_names,
  const std::vector<TrajectoryPoint> & points,
  const std::vector<std::string> & configured_joints, const JointLimits & limits,
  PreparedTrajectory & prepared, TrajectoryValidationError & error,
  const TrajectoryStartState * start) const
{
  return validate_trajectory(
    joint_names, points, configured_joints, limits, prepared, error, start);
}

bool TrajectoryValidator::validate_trajectory(
  const std::vector<std::string> & joint_names,
  const std::vector<TrajectoryPoint> & points,
  const std::vector<std::string> & configured_joints, const JointLimits & limits,
  PreparedTrajectory & prepared, TrajectoryValidationError & error,
  const TrajectoryStartState * start) const
{
  prepared = PreparedTrajectory{};
  error = TrajectoryValidationError{};

  const size_t joint_count = configured_joints.size();
  if (joint_count == 0)
  {
    error = {
      "controller.joints", TrajectoryValidationError::kNoPoint, "", "控制器未配置关节"};
    return false;
  }
  if (limits.max_points == 0)
  {
    error = {
      "controller.max_trajectory_points", TrajectoryValidationError::kNoPoint, "",
      "最大轨迹点数配置无效"};
    return false;
  }
  if (!std::isfinite(limits.max_duration) || limits.max_duration <= 0.0)
  {
    error = {
      "controller.max_trajectory_duration", TrajectoryValidationError::kNoPoint, "",
      "最大轨迹时长配置无效"};
    return false;
  }
  if (
    !std::isfinite(limits.endpoint_velocity_tolerance) ||
    limits.endpoint_velocity_tolerance < 0.0)
  {
    error = {
      "controller.endpoint_velocity_tolerance", TrajectoryValidationError::kNoPoint, "",
      "末端速度容差必须有限且非负"};
    return false;
  }
  if (
    (!limits.min_position.empty() && limits.min_position.size() != joint_count) ||
    (!limits.max_position.empty() && limits.max_position.size() != joint_count) ||
    (!limits.max_velocity.empty() && limits.max_velocity.size() != joint_count) ||
    (!limits.max_acceleration.empty() && limits.max_acceleration.size() != joint_count))
  {
    error = {
      "controller.limits", TrajectoryValidationError::kNoPoint, "",
      "关节限值数组长度与关节数不一致"};
    return false;
  }

  if (start != nullptr)
  {
    if (start->position.size() != joint_count)
    {
      error = {
        "start.position", TrajectoryValidationError::kNoPoint, "",
        "起点快照长度与关节数不一致"};
      return false;
    }
    if (!start->velocity.empty() && start->velocity.size() != joint_count)
    {
      error = {
        "start.velocity", TrajectoryValidationError::kNoPoint, "",
        "起点速度长度与关节数不一致"};
      return false;
    }
    if (!start->acceleration.empty() && start->acceleration.size() != joint_count)
    {
      error = {
        "start.acceleration", TrajectoryValidationError::kNoPoint, "",
        "起点加速度长度与关节数不一致"};
      return false;
    }
    if (
      !std::isfinite(start->position_tolerance) ||
      start->position_tolerance < 0.0 ||
      !std::isfinite(start->velocity_tolerance) ||
      start->velocity_tolerance < 0.0)
    {
      error = {
        "start.tolerance", TrajectoryValidationError::kNoPoint, "",
        "起点容差必须有限且非负"};
      return false;
    }
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      if (!std::isfinite(start->position[joint]))
      {
        error = {
          "start.position", TrajectoryValidationError::kNoPoint,
          configured_joints[joint], "起点位置非有限"};
        return false;
      }
      if (!start->velocity.empty() && !std::isfinite(start->velocity[joint]))
      {
        error = {
          "start.velocity", TrajectoryValidationError::kNoPoint,
          configured_joints[joint], "起点速度非有限"};
        return false;
      }
      if (
        !start->acceleration.empty() &&
        !std::isfinite(start->acceleration[joint]))
      {
        error = {
          "start.acceleration", TrajectoryValidationError::kNoPoint,
          configured_joints[joint], "起点加速度非有限"};
        return false;
      }
    }
  }

  // 关节集合校验：先报未知/重复，再报缺失。
  std::unordered_set<std::string> configured_set(
    configured_joints.begin(), configured_joints.end());
  if (configured_set.size() != joint_count)
  {
    error = {
      "controller.joints", TrajectoryValidationError::kNoPoint, "", "控制器关节配置重复"};
    return false;
  }
  std::unordered_map<std::string, size_t> input_index;
  for (size_t index = 0; index < joint_names.size(); ++index)
  {
    const auto & name = joint_names[index];
    if (name.empty())
    {
      error = {
        indexed_field("trajectory.joint_names", index),
        TrajectoryValidationError::kNoPoint, "", "关节名不能为空"};
      return false;
    }
    if (configured_set.count(name) == 0)
    {
      error = {
        indexed_field("trajectory.joint_names", index),
        TrajectoryValidationError::kNoPoint, name, "轨迹包含未配置关节"};
      return false;
    }
    if (!input_index.emplace(name, index).second)
    {
      error = {
        indexed_field("trajectory.joint_names", index),
        TrajectoryValidationError::kNoPoint, name, "轨迹关节名重复"};
      return false;
    }
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    if (input_index.count(configured_joints[joint]) == 0)
    {
      error = {
        "trajectory.joint_names", TrajectoryValidationError::kNoPoint,
        configured_joints[joint], "轨迹缺少本臂关节"};
      return false;
    }
  }

  if (points.empty())
  {
    error = {
      "trajectory.points", TrajectoryValidationError::kNoPoint, "",
      "轨迹至少需要一个轨迹点"};
    return false;
  }
  if (points.size() > limits.max_points)
  {
    error = {
      "trajectory.points", TrajectoryValidationError::kNoPoint, "",
      "轨迹点数 " + std::to_string(points.size()) + " 超过上限 " +
        std::to_string(limits.max_points)};
    return false;
  }

  std::vector<size_t> reorder(joint_count, 0);
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    reorder[joint] = input_index.at(configured_joints[joint]);
  }

  bool acceleration_format = false;
  int64_t previous_time_ns = -1;
  int64_t last_time_ns = 0;

  for (size_t point_index = 0; point_index < points.size(); ++point_index)
  {
    const auto & point = points[point_index];
    const std::string point_field = indexed_field("trajectory.points", point_index);

    if (!point.time_from_start.valid)
    {
      error = {
        point_field + ".time_from_start", point_index, "",
        "time_from_start 编码非法"};
      return false;
    }
    const int64_t time_ns = point.time_from_start.nanoseconds;
    if (time_ns < 0)
    {
      error = {
        point_field + ".time_from_start", point_index, "",
        "time_from_start 不能为负"};
      return false;
    }
    if (time_ns <= previous_time_ns)
    {
      error = {
        point_field + ".time_from_start", point_index, "",
        "time_from_start 必须严格递增"};
      return false;
    }
    previous_time_ns = time_ns;
    last_time_ns = time_ns;

    if (point.effort_provided)
    {
      error = {
        point_field + ".effort", point_index, "", "第一版不支持 effort 字段"};
      return false;
    }
    if (!point.positions_provided || point.positions.size() != joint_count)
    {
      error = {
        point_field + ".positions", point_index, "",
        "positions 数量必须等于本臂关节数"};
      return false;
    }
    if (point.velocities_provided && point.velocities.size() != joint_count)
    {
      error = {
        point_field + ".velocities", point_index, "",
        "velocities 数量必须等于本臂关节数"};
      return false;
    }
    if (point.accelerations_provided && point.accelerations.size() != joint_count)
    {
      error = {
        point_field + ".accelerations", point_index, "",
        "accelerations 数量必须等于本臂关节数"};
      return false;
    }

    // 首版要求位置 + 速度；缺少速度不能解释为“每个点速度为零”。
    if (!point.velocities_provided)
    {
      error = {
        point_field + ".velocities", point_index, "",
        "首版要求每个轨迹点提供 velocities"};
      return false;
    }
    const bool has_acceleration = point.accelerations_provided;
    if (point_index == 0)
    {
      acceleration_format = has_acceleration;
    }
    else if (has_acceleration != acceleration_format)
    {
      error = {
        point_field + ".accelerations", point_index, "",
        "同一目标的 accelerations 字段格式不一致"};
      return false;
    }

    TrajectoryWaypoint waypoint;
    waypoint.time = static_cast<double>(time_ns) / static_cast<double>(kNanosecondsPerSecond);
    waypoint.position.resize(joint_count);
    waypoint.velocity.resize(joint_count);
    if (has_acceleration)
    {
      waypoint.acceleration.resize(joint_count);
    }
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      const size_t source = reorder[joint];
      const std::string & joint_name = configured_joints[joint];

      const double position = point.positions[source];
      if (!std::isfinite(position))
      {
        error = {
          point_field + ".positions", point_index, joint_name, "位置值非有限"};
        return false;
      }
      if (
        !limits.min_position.empty() && position < limits.min_position[joint])
      {
        error = {
          point_field + ".positions", point_index, joint_name,
          "位置 " + std::to_string(position) + " 低于下限 " +
            std::to_string(limits.min_position[joint])};
        return false;
      }
      if (
        !limits.max_position.empty() && position > limits.max_position[joint])
      {
        error = {
          point_field + ".positions", point_index, joint_name,
          "位置 " + std::to_string(position) + " 高于上限 " +
            std::to_string(limits.max_position[joint])};
        return false;
      }
      waypoint.position[joint] = position;

      {
        const double velocity = point.velocities[source];
        if (!std::isfinite(velocity))
        {
          error = {
            point_field + ".velocities", point_index, joint_name, "速度值非有限"};
          return false;
        }
        if (
          !limits.max_velocity.empty() &&
          std::abs(velocity) > limits.max_velocity[joint])
        {
          error = {
            point_field + ".velocities", point_index, joint_name,
            "速度 " + std::to_string(velocity) + " 超过上限 " +
              std::to_string(limits.max_velocity[joint])};
          return false;
        }
        waypoint.velocity[joint] = velocity;
      }
      if (has_acceleration)
      {
        const double acceleration = point.accelerations[source];
        if (!std::isfinite(acceleration))
        {
          error = {
            point_field + ".accelerations", point_index, joint_name,
            "加速度值非有限"};
          return false;
        }
        if (
          !limits.max_acceleration.empty() &&
          std::abs(acceleration) > limits.max_acceleration[joint])
        {
          error = {
            point_field + ".accelerations", point_index, joint_name,
            "加速度 " + std::to_string(acceleration) + " 超过上限 " +
              std::to_string(limits.max_acceleration[joint])};
          return false;
        }
        waypoint.acceleration[joint] = acceleration;
      }
    }
    prepared.waypoints_.push_back(std::move(waypoint));
  }

  if (
    static_cast<double>(last_time_ns) / static_cast<double>(kNanosecondsPerSecond) >
    limits.max_duration)
  {
    error = {
      "trajectory.duration", TrajectoryValidationError::kNoPoint, "",
      "轨迹时长超过上限 " + std::to_string(limits.max_duration)};
    return false;
  }

  prepared.interpolation_ =
    acceleration_format ? InterpolationType::Quintic : InterpolationType::Cubic;

  const bool single_point = prepared.waypoints_.size() == 1;
  const double first_time = prepared.waypoints_.front().time;
  if (single_point)
  {
    // 单点轨迹按保持处理：不伪造零持续时间段。位置导数的“接近零”统一由
    // 下方末端速度检查处理；加速度没有对应保持语义，仍要求精确为零。
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      if (
        !prepared.waypoints_[0].acceleration.empty() &&
        prepared.waypoints_[0].acceleration[joint] != 0.0)
      {
        error = {
          "trajectory.points[0].accelerations", 0, configured_joints[joint],
          "单点轨迹按保持处理，加速度必须为零"};
        return false;
      }
    }
  }

  if (first_time > 0.0)
  {
    // t>0：从保持起点显式构造过渡段。首点之前的相对时间由这段覆盖。
    if (start == nullptr)
    {
      error = {
        "start.position", TrajectoryValidationError::kNoPoint, "",
        "首点 time_from_start>0 时必须提供保持起点快照"};
      return false;
    }
    TrajectoryWaypoint transition_start;
    transition_start.time = 0.0;
    transition_start.position = start->position;
    transition_start.velocity.assign(joint_count, 0.0);
    if (!start->velocity.empty())
    {
      transition_start.velocity = start->velocity;
    }
    if (prepared.interpolation_ == InterpolationType::Quintic)
    {
      transition_start.acceleration.assign(joint_count, 0.0);
      if (!start->acceleration.empty())
      {
        transition_start.acceleration = start->acceleration;
      }
    }
    prepared.waypoints_.insert(
      prepared.waypoints_.begin(), std::move(transition_start));
  }
  else if (start != nullptr)
  {
    // t=0：首点必须满足当前起点条件，不需要过渡段。
    const auto & first = prepared.waypoints_.front();
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      if (
        std::abs(first.position[joint] - start->position[joint]) >
        start->position_tolerance)
      {
        error = {
          "trajectory.points[0].positions", 0, configured_joints[joint],
          "首点位置与保持起点不连续"};
        return false;
      }
      const double start_velocity =
        start->velocity.empty() ? 0.0 : start->velocity[joint];
      if (std::abs(first.velocity[joint] - start_velocity) > start->velocity_tolerance)
      {
        error = {
          "trajectory.points[0].velocities", 0, configured_joints[joint],
          "首点速度与保持起点不连续"};
        return false;
      }
    }
  }

  // 末端等待要求名义终点可保持：只接受末端速度接近零的轨迹。
  // 第一版不做减速曲线，也不把非零末速度悄悄截断为零。
  const size_t endpoint_index = points.size() - 1;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    const double endpoint_velocity = prepared.waypoints_.back().velocity[joint];
    if (std::abs(endpoint_velocity) > limits.endpoint_velocity_tolerance)
    {
      error = {
        "trajectory.points[" + std::to_string(endpoint_index) + "].velocities",
        endpoint_index, configured_joints[joint],
        "第一版要求末端速度接近零: |v|=" + std::to_string(endpoint_velocity) +
        " 超过容差 " + std::to_string(limits.endpoint_velocity_tolerance)};
      return false;
    }
  }

  if (single_point && first_time == 0.0)
  {
    prepared.joint_names_ = configured_joints;
    return true;
  }

  // 非实时侧生成段多项式系数。u 为段内秒数，采样与约束检查使用同一约定。
  // 三次/五次公式按 ros2_controllers 2.54.1（本机 JTC 2.54.1-1jammy）的
  // trajectory.cpp 重新实现，不调用或嵌入 JTC 控制器。
  prepared.segments_.resize(prepared.waypoints_.size() - 1);
  for (size_t segment = 0; segment < prepared.segments_.size(); ++segment)
  {
    const auto & from = prepared.waypoints_[segment];
    const auto & to = prepared.waypoints_[segment + 1];
    auto & segment_data = prepared.segments_[segment];
    segment_data.start_time = from.time;
    segment_data.duration = to.time - from.time;
    segment_data.type = prepared.interpolation_;
    if (!std::isfinite(segment_data.duration) || segment_data.duration <= 0.0)
    {
      error = {
        indexed_field("trajectory.points", segment + 1) + ".time_from_start",
        segment + 1, "", "段持续时间必须为有限正数"};
      return false;
    }
    const double duration = segment_data.duration;
    const double duration2 = duration * duration;
    const double duration3 = duration2 * duration;
    const double duration4 = duration3 * duration;
    const double duration5 = duration4 * duration;
    segment_data.coefficients.resize(joint_count);
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      const double q0 = from.position[joint];
      const double q1 = to.position[joint];
      const double v0 = from.velocity[joint];
      const double v1 = to.velocity[joint];
      auto & coefficients = segment_data.coefficients[joint];
      coefficients.fill(0.0);
      coefficients[0] = q0;
      coefficients[1] = v0;
      if (prepared.interpolation_ == InterpolationType::Cubic)
      {
        coefficients[2] =
          (-3.0 * q0 + 3.0 * q1 - 2.0 * v0 * duration - v1 * duration) / duration2;
        coefficients[3] =
          (2.0 * q0 - 2.0 * q1 + v0 * duration + v1 * duration) / duration3;
      }
      else
      {
        const double a0 = from.acceleration[joint];
        const double a1 = to.acceleration[joint];
        coefficients[2] = 0.5 * a0;
        coefficients[3] =
          (-20.0 * q0 + 20.0 * q1 - 3.0 * a0 * duration2 + a1 * duration2 -
           12.0 * v0 * duration - 8.0 * v1 * duration) / (2.0 * duration3);
        coefficients[4] =
          (30.0 * q0 - 30.0 * q1 + 3.0 * a0 * duration2 - 2.0 * a1 * duration2 +
           16.0 * v0 * duration + 14.0 * v1 * duration) / (2.0 * duration4);
        coefficients[5] =
          (-12.0 * q0 + 12.0 * q1 - a0 * duration2 + a1 * duration2 -
           6.0 * v0 * duration - 6.0 * v1 * duration) / (2.0 * duration5);
      }
      if (!coefficients_finite(coefficients))
      {
        error = {
          indexed_field("trajectory.segments", segment) + ".coefficients",
          segment + 1, configured_joints[joint], "多项式系数非有限"};
        return false;
      }
    }

    // 精确段内极值：对位置/速度/加速度分别寻找其导数在 [0, T] 内的实根，
    // 与段端点一起评估。根求解失败或求值非有限时拒绝目标。
    const bool check_position = !limits.min_position.empty() || !limits.max_position.empty();
    const bool check_velocity = !limits.max_velocity.empty();
    const bool check_acceleration = !limits.max_acceleration.empty();
    if (check_position || check_velocity || check_acceleration)
    {
      for (size_t joint = 0; joint < joint_count; ++joint)
      {
        const auto & q_coefficients = segment_data.coefficients[joint];
        PolynomialCoefficients v_coefficients;
        const int v_degree = derivative_coefficients(q_coefficients, 5, v_coefficients);
        PolynomialCoefficients a_coefficients;
        const int a_degree =
          v_degree > 0 ? derivative_coefficients(v_coefficients, v_degree, a_coefficients) : -1;
        PolynomialCoefficients jerk_coefficients;
        const int jerk_degree =
          a_degree > 0 ? derivative_coefficients(a_coefficients, a_degree, jerk_coefficients) : -1;

        std::vector<double> candidates;
        candidates.push_back(0.0);
        candidates.push_back(duration);
        std::vector<double> roots;
        if (check_position && v_degree > 0)
        {
          if (!find_real_roots(v_coefficients, v_degree, 0.0, duration, roots))
          {
            error = {
              indexed_field("trajectory.segments", segment) + ".positions",
              segment + 1, configured_joints[joint], "无法确定段内位置极值"};
            return false;
          }
          candidates.insert(candidates.end(), roots.begin(), roots.end());
        }
        if (check_velocity && a_degree > 0)
        {
          if (!find_real_roots(a_coefficients, a_degree, 0.0, duration, roots))
          {
            error = {
              indexed_field("trajectory.segments", segment) + ".velocities",
              segment + 1, configured_joints[joint], "无法确定段内速度极值"};
            return false;
          }
          candidates.insert(candidates.end(), roots.begin(), roots.end());
        }
        if (check_acceleration && jerk_degree > 0)
        {
          if (!find_real_roots(jerk_coefficients, jerk_degree, 0.0, duration, roots))
          {
            error = {
              indexed_field("trajectory.segments", segment) + ".accelerations",
              segment + 1, configured_joints[joint], "无法确定段内加速度极值"};
            return false;
          }
          candidates.insert(candidates.end(), roots.begin(), roots.end());
        }

        for (const double u : candidates)
        {
          double position = 0.0;
          double velocity = 0.0;
          double acceleration = 0.0;
          evaluate_polynomial(q_coefficients, u, position, velocity, acceleration);
          if (
            !std::isfinite(position) || !std::isfinite(velocity) ||
            !std::isfinite(acceleration))
          {
            error = {
              indexed_field("trajectory.segments", segment) + ".coefficients",
              segment + 1, configured_joints[joint], "段内求值非有限"};
            return false;
          }
          if (
            check_position &&
            ((!limits.min_position.empty() && position < limits.min_position[joint]) ||
             (!limits.max_position.empty() && position > limits.max_position[joint])))
          {
            error = {
              indexed_field("trajectory.segments", segment) + ".positions",
              segment + 1, configured_joints[joint],
              "段内位置超出关节限值"};
            return false;
          }
          if (
            check_velocity &&
            std::abs(velocity) > limits.max_velocity[joint])
          {
            error = {
              indexed_field("trajectory.segments", segment) + ".velocities",
              segment + 1, configured_joints[joint],
              "段内速度超过上限 " + std::to_string(limits.max_velocity[joint])};
            return false;
          }
          if (
            check_acceleration &&
            std::abs(acceleration) > limits.max_acceleration[joint])
          {
            error = {
              indexed_field("trajectory.segments", segment) + ".accelerations",
              segment + 1, configured_joints[joint],
              "段内加速度超过上限 " + std::to_string(limits.max_acceleration[joint])};
            return false;
          }
        }
      }
    }
  }

  prepared.joint_names_ = configured_joints;
  return true;
}

}  // namespace moon_jtac_controller
