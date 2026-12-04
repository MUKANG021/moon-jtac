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

#ifndef MOON_JTAC_CONTROLLER__TRAJECTORY_VALIDATOR_HPP_
#define MOON_JTAC_CONTROLLER__TRAJECTORY_VALIDATOR_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "moon_jtac_controller/prepared_trajectory.hpp"
#include "moon_jtac_controller/types/trajectory_request.hpp"

namespace moon_jtac_controller
{
/// 逐关节限值快照与目标规模上限；空数组表示该项未启用。
struct JointLimits
{
  std::vector<double> min_position;
  std::vector<double> max_position;
  std::vector<double> max_velocity;
  std::vector<double> max_acceleration;
  size_t max_points = 10000;
  double max_duration = 60.0;
  /// 第一版只执行末端速度接近零的轨迹；超过该阈值的目标在接收阶段拒绝。
  /// 该值不是运行时跟踪容差，不会把非零末速度截断成零。
  double endpoint_velocity_tolerance = 1e-3;
};

/// 校验失败的结构化定位：字段、点索引、关节名与原因。
/// point 为 kNoPoint 表示错误不针对具体轨迹点。
struct TrajectoryValidationError
{
  static constexpr size_t kNoPoint = static_cast<size_t>(-1);
  std::string field;
  size_t point = kNoPoint;
  std::string joint;
  std::string reason;

  std::string format() const;
};

/// 准备目标时记录的保持起点。首点 t>0 时用它构造显式过渡段；
/// 首点 t=0 时用它检查起点连续性。运行时控制器会再次复核该快照。
struct TrajectoryStartState
{
  std::vector<double> position;
  std::vector<double> velocity;      // 空表示零
  std::vector<double> acceleration;  // 空表示零
  double position_tolerance = 0.0;
  double velocity_tolerance = 0.0;
};

/// 目标字段校验、关节重排、导数字段一致性与轨迹约束验证。不访问 ROS 运行时。
class TrajectoryValidator
{
public:
  /// 验证完整纯请求：轨迹、路径/目标容差与 goal_time_tolerance。
  /// start 非空时用于起点连续性检查或首点前过渡段构造；首点 t>0 时必须提供。
  /// 时间策略：start_time 是目标启动时间；trajectory point 的 time_from_start
  /// 相对该启动时刻。纯层只读取 time.nanoseconds 且要求 time.valid。
  bool validate(
    const TrajectoryRequest & request,
    const std::vector<std::string> & configured_joints, const JointLimits & limits,
    PreparedTrajectory & prepared, TrajectoryValidationError & error,
    const TrajectoryStartState * start = nullptr) const;

  /// 仅验证轨迹的便利入口；容差与 goal_time_tolerance 视为未提供。
  bool validate(
    const std::vector<std::string> & joint_names,
    const std::vector<TrajectoryPoint> & points,
    const std::vector<std::string> & configured_joints, const JointLimits & limits,
    PreparedTrajectory & prepared, TrajectoryValidationError & error,
    const TrajectoryStartState * start = nullptr) const;

private:
  bool validate_tolerances(
    const std::vector<JointToleranceRequest> & tolerances,
    const std::string & field_prefix, const std::vector<std::string> & configured_joints,
    TrajectoryValidationError & error) const;

  bool validate_trajectory(
    const std::vector<std::string> & joint_names,
    const std::vector<TrajectoryPoint> & points,
    const std::vector<std::string> & configured_joints, const JointLimits & limits,
    PreparedTrajectory & prepared, TrajectoryValidationError & error,
    const TrajectoryStartState * start) const;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TRAJECTORY_VALIDATOR_HPP_
