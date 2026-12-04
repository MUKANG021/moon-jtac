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

#ifndef MOON_JTAC_CONTROLLER__GOAL_MANAGEMENT_HPP_
#define MOON_JTAC_CONTROLLER__GOAL_MANAGEMENT_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "admittance_controller/execution_state_machine.hpp"
#include "admittance_controller/fault_types.hpp"
#include "moon_jtac_controller/prepared_trajectory.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"
#include "moon_jtac_controller/trajectory_validator.hpp"
#include "moon_jtac_controller/types/trajectory_request.hpp"

namespace moon_jtac_controller
{
/// 目标接收/准备阶段的结构化拒绝原因。ROS 层只负责映射为 Action 响应，
/// 不再复制业务判断。
enum class GoalRejectionReason : uint8_t
{
  None = 0,
  ControllerInactive,
  ExitRequested,
  ExecutionStateNotHold,
  ReservedGoalExists,
  ActiveGoalExists,
  NoFreeSlot,
  InvalidStartTimestamp,
  ExpiredStartTimestamp,
  StartSnapshotUnavailable,
  InvalidJoints,
  InvalidGoal,
  InvalidTolerance,
};

struct GoalAdmissionInput
{
  bool controller_active = true;
  bool exit_requested = false;
  admittance_controller::ExecutionState execution_state =
    admittance_controller::ExecutionState::Hold;
  bool has_reserved_goal = false;
  bool ledger_has_active_goal = false;
  bool ledger_has_free_slot = true;
};

struct GoalAdmissionDecision
{
  bool accepted = false;
  GoalRejectionReason reason = GoalRejectionReason::None;
};

/// 接收仲裁：只判断“现在能否接收新目标”，不分配槽位、不启动执行。
GoalAdmissionDecision evaluate_goal_admission(const GoalAdmissionInput & input);

struct GoalPreparationInput
{
  TrajectoryRequest request;
  /// make_start_state() 的结果；不可用时不得继续验证。
  bool start_snapshot_available = false;
  TrajectoryStartState start;
  std::vector<std::string> joint_names;
  JointLimits limits;
  ToleranceDefaults tolerance_defaults;
  std::vector<bool> continuous_joints;
  int64_t now_ns = 0;
  double start_lateness_tolerance = 0.0;
  /// handle_goal 只做接收校验；handle_accepted 才生成逐目标容差快照。
  bool build_tolerances = true;
};

struct GoalPreparationResult
{
  bool valid = false;
  GoalRejectionReason rejection = GoalRejectionReason::None;
  TrajectoryValidationError error;
  int64_t start_time_ns = 0;
  PreparedTrajectory prepared;
  TrajectoryToleranceSnapshot tolerances;
};

/// 纯准备入口：启动时间检查 -> 起点快照 -> 轨迹校验 -> 容差快照。
/// 成功结果包含不可变轨迹、起点时间和逐目标容差，供非实时侧一次性写入上下文。
bool prepare_goal(
  const GoalPreparationInput & input, GoalPreparationResult & result);

inline bool goal_rejection_is_joint_related(GoalRejectionReason reason)
{
  return reason == GoalRejectionReason::InvalidJoints;
}

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__GOAL_MANAGEMENT_HPP_
