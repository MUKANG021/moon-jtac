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

#ifndef MOON_JTAC_CONTROLLER__PREPARED_TRAJECTORY_HPP_
#define MOON_JTAC_CONTROLLER__PREPARED_TRAJECTORY_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "moon_jtac_controller/trajectory_polynomial.hpp"

namespace moon_jtac_controller
{
/// 一个已验证轨迹点。时间单位为秒，自轨迹起点计时。
/// velocities 在首版总是存在；accelerations 仅在五次插补时存在。
struct TrajectoryWaypoint
{
  double time = 0.0;
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> acceleration;
};

/// 相邻轨迹点之间的预计算多项式。系数和端点数据在非实时侧生成，
/// 执行期间不可变；u 为段内秒数。
struct TrajectorySegment
{
  double start_time = 0.0;
  double duration = 0.0;
  InterpolationType type = InterpolationType::Cubic;
  std::vector<PolynomialCoefficients> coefficients;  // 每个关节一组
};

/// 已验证且不可变的轨迹数据。只由 TrajectoryValidator 构造。
class PreparedTrajectory
{
public:
  bool empty() const { return waypoints_.empty(); }
  size_t joint_count() const { return joint_names_.size(); }
  size_t size() const { return waypoints_.size(); }
  double duration() const { return waypoints_.empty() ? 0.0 : waypoints_.back().time; }
  const std::vector<std::string> & joint_names() const { return joint_names_; }
  const std::vector<TrajectoryWaypoint> & waypoints() const { return waypoints_; }
  const std::vector<TrajectorySegment> & segments() const { return segments_; }
  InterpolationType interpolation() const { return interpolation_; }

private:
  friend class TrajectoryValidator;
  std::vector<std::string> joint_names_;
  std::vector<TrajectoryWaypoint> waypoints_;
  std::vector<TrajectorySegment> segments_;
  InterpolationType interpolation_ = InterpolationType::Cubic;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__PREPARED_TRAJECTORY_HPP_
