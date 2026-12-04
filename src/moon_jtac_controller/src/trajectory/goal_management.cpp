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

#include "moon_jtac_controller/goal_management.hpp"

#include <cmath>

namespace moon_jtac_controller
{
namespace
{
bool field_is_joint_related(const std::string & field)
{
  return field.find("joint") != std::string::npos ||
         field.find("joints") != std::string::npos;
}

GoalRejectionReason classify_validation_error(
  const TrajectoryValidationError & error, GoalRejectionReason fallback)
{
  return field_is_joint_related(error.field) ? GoalRejectionReason::InvalidJoints
                                             : fallback;
}
}  // namespace

GoalAdmissionDecision evaluate_goal_admission(const GoalAdmissionInput & input)
{
  GoalAdmissionDecision decision;
  if (!input.controller_active)
  {
    decision.reason = GoalRejectionReason::ControllerInactive;
    return decision;
  }
  if (input.exit_requested)
  {
    decision.reason = GoalRejectionReason::ExitRequested;
    return decision;
  }
  if (input.execution_state != admittance_controller::ExecutionState::Hold)
  {
    decision.reason = GoalRejectionReason::ExecutionStateNotHold;
    return decision;
  }
  if (input.has_reserved_goal)
  {
    decision.reason = GoalRejectionReason::ReservedGoalExists;
    return decision;
  }
  if (input.ledger_has_active_goal)
  {
    decision.reason = GoalRejectionReason::ActiveGoalExists;
    return decision;
  }
  if (!input.ledger_has_free_slot)
  {
    decision.reason = GoalRejectionReason::NoFreeSlot;
    return decision;
  }
  decision.accepted = true;
  return decision;
}

bool prepare_goal(
  const GoalPreparationInput & input, GoalPreparationResult & result)
{
  result = GoalPreparationResult{};

  // 启动时间必须可编码且非负；0 表示下一个允许接管的控制周期。
  if (!input.request.start_time.valid || input.request.start_time.nanoseconds < 0)
  {
    result.rejection = GoalRejectionReason::InvalidStartTimestamp;
    result.error.field = "start_time";
    result.error.reason = "启动时间戳非法或为负";
    return false;
  }
  const int64_t stamp_ns = input.request.start_time.nanoseconds;
  result.start_time_ns = stamp_ns;
  if (
    stamp_ns != 0 &&
    static_cast<double>(input.now_ns - stamp_ns) / 1e9 >
    input.start_lateness_tolerance)
  {
    result.rejection = GoalRejectionReason::ExpiredStartTimestamp;
    result.error.field = "start_time";
    result.error.reason = "启动时间戳已超过允许延迟";
    return false;
  }

  if (!input.start_snapshot_available)
  {
    result.rejection = GoalRejectionReason::StartSnapshotUnavailable;
    result.error.field = "start_position";
    result.error.reason = "保持起点快照不可用";
    return false;
  }

  TrajectoryValidator validator;
  if (!validator.validate(
        input.request, input.joint_names, input.limits, result.prepared,
        result.error, &input.start))
  {
    result.rejection = classify_validation_error(
      result.error, GoalRejectionReason::InvalidGoal);
    return false;
  }

  if (input.build_tolerances && !build_tolerance_snapshot(
        input.request, input.joint_names, input.tolerance_defaults,
        input.continuous_joints, result.tolerances, result.error))
  {
    result.rejection = classify_validation_error(
      result.error, GoalRejectionReason::InvalidTolerance);
    return false;
  }

  result.valid = true;
  result.rejection = GoalRejectionReason::None;
  return true;
}

}  // namespace moon_jtac_controller
