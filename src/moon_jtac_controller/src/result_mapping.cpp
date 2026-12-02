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

#include "moon_jtac_controller/result_mapping.hpp"

#include "control_msgs/action/follow_joint_trajectory.hpp"

namespace moon_jtac_controller
{
namespace
{
using Result = control_msgs::action::FollowJointTrajectory::Result;

ActionResult project(
  int32_t code, const char * name, bool stop_unconfirmed = false)
{
  return ActionResult{code, name, stop_unconfirmed};
}
}  // namespace

ActionResult map_action_result(
  GoalOutcome outcome, admittance_controller::StopReason original_reason,
  admittance_controller::StopReason stop_failure_reason)
{
  if (outcome == GoalOutcome::Succeeded)
  {
    return ActionResult{Result::SUCCESSFUL, "SUCCEEDED", false};
  }
  if (outcome == GoalOutcome::Cancelled)
  {
    // 取消是正常终态；error_code 仍为 0，不能借用 INVALID_GOAL。
    return ActionResult{Result::SUCCESSFUL, "CANCELLED", false};
  }

  // 停用是明确的“停止未确认”场景，使用专门的项目码。
  if (
    stop_failure_reason == admittance_controller::StopReason::Deactivated ||
    original_reason == admittance_controller::StopReason::Deactivated)
  {
    return project(result_code::kProjectDeactivated, "PROJECT_DEACTIVATED", true);
  }

  // 其余停止失败同样必须明确标注停止未确认。
  // 原始任务失败原因由调用方另行保存和写入字符串。
  if (
    stop_failure_reason != admittance_controller::StopReason::None ||
    original_reason == admittance_controller::StopReason::StopNotAvailable ||
    original_reason == admittance_controller::StopReason::StopCommandRejected ||
    original_reason == admittance_controller::StopReason::StopConfirmationTimeout ||
    original_reason == admittance_controller::StopReason::StopFollowingError ||
    original_reason == admittance_controller::StopReason::BrakeInfeasible ||
    original_reason == admittance_controller::StopReason::HoldCommandRejected)
  {
    return project(result_code::kProjectStopNotConfirmed, "PROJECT_STOP_NOT_CONFIRMED", true);
  }

  switch (original_reason)
  {
    case admittance_controller::StopReason::PathToleranceViolation:
      return ActionResult{Result::PATH_TOLERANCE_VIOLATED, "PATH_TOLERANCE_VIOLATED", false};
    case admittance_controller::StopReason::GoalToleranceViolation:
    case admittance_controller::StopReason::GoalTimeToleranceViolation:
      return ActionResult{Result::GOAL_TOLERANCE_VIOLATED, "GOAL_TOLERANCE_VIOLATED", false};
    case admittance_controller::StopReason::StartRejected:
    case admittance_controller::StopReason::RecoveryRejected:
      return ActionResult{Result::INVALID_GOAL, "INVALID_GOAL", false};
    case admittance_controller::StopReason::OldHeaderTimestamp:
      return ActionResult{
        Result::OLD_HEADER_TIMESTAMP, "OLD_HEADER_TIMESTAMP", false};
    case admittance_controller::StopReason::ExecutionNotReady:
      return project(result_code::kProjectExecutionNotReady, "PROJECT_EXECUTION_NOT_READY");
    case admittance_controller::StopReason::ParameterChanged:
      return project(result_code::kProjectParameterChanged, "PROJECT_PARAMETER_CHANGED");
    case admittance_controller::StopReason::FtInputInvalid:
      return project(result_code::kProjectFtInputInvalid, "PROJECT_FT_INPUT_INVALID");
    case admittance_controller::StopReason::ForceLimit:
      return project(result_code::kProjectForceLimit, "PROJECT_FORCE_LIMIT");
    case admittance_controller::StopReason::AdmittanceLimit:
      return project(result_code::kProjectAdmittanceLimit, "PROJECT_ADMITTANCE_LIMIT");
    case admittance_controller::StopReason::FollowingError:
      return project(result_code::kProjectFollowingError, "PROJECT_FOLLOWING_ERROR");
    case admittance_controller::StopReason::KinematicsFailure:
    case admittance_controller::StopReason::KinematicsInvalidOutput:
      return project(result_code::kProjectKinematicsFailure, "PROJECT_KINEMATICS_FAILURE");
    case admittance_controller::StopReason::NumericalFailure:
      return project(result_code::kProjectNumericalFailure, "PROJECT_NUMERICAL_FAILURE");
    case admittance_controller::StopReason::PeriodAnomaly:
      return project(result_code::kProjectPeriodAnomaly, "PROJECT_PERIOD_ANOMALY");
    case admittance_controller::StopReason::JointLimit:
    case admittance_controller::StopReason::StepLimit:
    case admittance_controller::StopReason::VelocityLimit:
    case admittance_controller::StopReason::AccelerationLimit:
    case admittance_controller::StopReason::VelocityStepLimit:
    case admittance_controller::StopReason::CommandHistoryInvalid:
      return project(result_code::kProjectCommandConstraint, "PROJECT_COMMAND_CONSTRAINT");
    case admittance_controller::StopReason::WriteFailure:
      return project(
        result_code::kProjectCommandWriteFailure, "PROJECT_COMMAND_WRITE_FAILURE");
    case admittance_controller::StopReason::FeedbackStale:
    case admittance_controller::StopReason::ToleranceUnavailable:
      return project(
        result_code::kProjectFeedbackUnavailable, "PROJECT_FEEDBACK_UNAVAILABLE");
    case admittance_controller::StopReason::GoalCompletionTimeout:
      return project(result_code::kProjectCompletionTimeout, "PROJECT_COMPLETION_TIMEOUT");
    case admittance_controller::StopReason::CompletionConditionNotSatisfied:
      return project(
        result_code::kProjectCompletionCondition, "PROJECT_COMPLETION_CONDITION");
    case admittance_controller::StopReason::None:
    case admittance_controller::StopReason::Cancel:
    case admittance_controller::StopReason::InvalidInput:
    case admittance_controller::StopReason::Unknown:
    default:
      return project(result_code::kProjectInternalError, "PROJECT_INTERNAL_ERROR");
  }
}

}  // namespace moon_jtac_controller
