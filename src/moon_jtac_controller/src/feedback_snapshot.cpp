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

#include "moon_jtac_controller/feedback_snapshot.hpp"

#include <algorithm>
#include <iomanip>
#include <sstream>

#include "admittance_controller/execution_state_machine.hpp"
#include "moon_jtac_controller/execution_trace.hpp"
#include "moon_jtac_controller/goal_context.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"

namespace moon_jtac_controller
{
namespace
{
template <size_t N>
void append_array(
  std::ostringstream & stream,
  const std::array<double, N> & values, size_t count)
{
  stream << '[';
  for (size_t index = 0; index < count; ++index)
  {
    if (index != 0)
    {
      stream << ',';
    }
    stream << values[index];
  }
  stream << ']';
}

template <size_t N>
void append_optional_array(
  std::ostringstream & stream,
  const std::array<double, N> & values, size_t count, bool available)
{
  if (available)
  {
    append_array(stream, values, count);
  }
  else
  {
    stream << "null";
  }
}

void append_escaped_text(std::ostringstream & stream, const char * value)
{
  stream << '"';
  for (const char * cursor = value; cursor != nullptr && *cursor != '\0'; ++cursor)
  {
    switch (*cursor)
    {
      case '"':
        stream << "\\\"";
        break;
      case '\\':
        stream << "\\\\";
        break;
      case '\n':
        stream << "\\n";
        break;
      case '\r':
        stream << "\\r";
        break;
      case '\t':
        stream << "\\t";
        break;
      default:
        if (static_cast<unsigned char>(*cursor) < 0x20)
        {
          stream << '?';
        }
        else
        {
          stream << *cursor;
        }
        break;
    }
  }
  stream << '"';
}

template <size_t N>
void append_tolerance_series(
  std::ostringstream & stream,
  const std::array<double, N> & values,
  const std::array<uint8_t, N> & sources, size_t count)
{
  stream << "{\"values\":";
  append_array(stream, values, count);
  stream << ",\"sources\":[";
  for (size_t index = 0; index < count; ++index)
  {
    if (index != 0)
    {
      stream << ',';
    }
    stream << '"'
           << tolerance_source_name(
                static_cast<ToleranceSource>(sources[index]))
           << '"';
  }
  stream << "]}";
}

void append_goal_uuid(
  std::ostringstream & stream, const std::array<uint8_t, 16> & uuid)
{
  const bool present = std::any_of(
    uuid.begin(), uuid.end(), [](uint8_t value) {return value != 0;});
  if (!present)
  {
    stream << "null";
    return;
  }
  static constexpr char kHex[] = "0123456789abcdef";
  stream << '"';
  for (const uint8_t byte : uuid)
  {
    stream << kHex[byte >> 4] << kHex[byte & 0x0f];
  }
  stream << '"';
}

void append_diagnostic_fault(
  std::ostringstream & stream, const DiagnosticFault & fault)
{
  stream << "{\"reason\":\"" << stop_reason_name(fault.reason)
         << "\",\"status\":\"" << check_status_name(fault.status)
         << "\",\"constraint\":\"" << constraint_type_name(fault.constraint)
         << "\",\"joint\":" << fault.joint
         << ",\"component\":" << fault.component
         << ",\"value\":" << fault.value
         << ",\"limit\":" << fault.limit
         << ",\"allowed_lower\":" << fault.allowed_lower
         << ",\"allowed_upper\":" << fault.allowed_upper
         << ",\"required_space\":" << fault.required_space
         << ",\"remaining_space\":" << fault.remaining_space
         << '}';
}
}  // namespace

const char * diagnostic_event_kind_name(uint8_t event_kind)
{
  switch (static_cast<DiagnosticEventKind>(event_kind))
  {
    case DiagnosticEventKind::Final:
      return "final";
    case DiagnosticEventKind::CandidateRejected:
      return "candidate_rejected";
    case DiagnosticEventKind::Result:
      return "result";
    case DiagnosticEventKind::None:
    default:
      return "none";
  }
}

const char * candidate_commit_result_name(uint8_t result)
{
  switch (static_cast<CandidateCommitResult>(result))
  {
    case CandidateCommitResult::Committed:
      return "committed";
    case CandidateCommitResult::Rejected:
      return "rejected";
    case CandidateCommitResult::NotApplicable:
    default:
      return "not_applicable";
  }
}

const char * check_status_name(int32_t status)
{
  switch (static_cast<admittance_controller::CheckStatus>(status))
  {
    case admittance_controller::CheckStatus::Pass:
      return "Pass";
    case admittance_controller::CheckStatus::InputError:
      return "InputError";
    case admittance_controller::CheckStatus::ConstraintViolation:
      return "ConstraintViolation";
    case admittance_controller::CheckStatus::NotReady:
      return "NotReady";
    case admittance_controller::CheckStatus::ExecutionError:
      return "ExecutionError";
    case admittance_controller::CheckStatus::Cancelled:
      return "Cancelled";
    default:
      return "UnknownStatus";
  }
}

const char * constraint_type_name(int32_t constraint)
{
  using admittance_controller::ConstraintType;
  switch (static_cast<ConstraintType>(constraint))
  {
    case ConstraintType::None:
      return "None";
    case ConstraintType::OffsetPosition:
      return "OffsetPosition";
    case ConstraintType::OffsetVelocity:
      return "OffsetVelocity";
    case ConstraintType::OffsetAcceleration:
      return "OffsetAcceleration";
    case ConstraintType::CommandPosition:
      return "CommandPosition";
    case ConstraintType::CommandVelocity:
      return "CommandVelocity";
    case ConstraintType::CommandAcceleration:
      return "CommandAcceleration";
    case ConstraintType::CommandStepPosition:
      return "CommandStepPosition";
    case ConstraintType::CommandStepVelocity:
      return "CommandStepVelocity";
    case ConstraintType::CommandVelocityFromHistory:
      return "CommandVelocityFromHistory";
    case ConstraintType::CommandAccelerationFromHistory:
      return "CommandAccelerationFromHistory";
    case ConstraintType::PathPosition:
      return "PathPosition";
    case ConstraintType::PathVelocity:
      return "PathVelocity";
    case ConstraintType::GoalPosition:
      return "GoalPosition";
    case ConstraintType::GoalVelocity:
      return "GoalVelocity";
    case ConstraintType::FollowingPosition:
      return "FollowingPosition";
    case ConstraintType::CompletionCommandPosition:
      return "CompletionCommandPosition";
    case ConstraintType::CompletionVelocity:
      return "CompletionVelocity";
    default:
      return "UnknownConstraint";
  }
}

const char * goal_outcome_name(uint8_t outcome)
{
  switch (static_cast<GoalOutcome>(outcome))
  {
    case GoalOutcome::Succeeded:
      return "Succeeded";
    case GoalOutcome::Cancelled:
      return "Cancelled";
    case GoalOutcome::Aborted:
      return "Aborted";
    case GoalOutcome::None:
    default:
      return "None";
  }
}

const char * feedback_stop_phase_name(uint8_t stop_phase)
{
  switch (stop_phase)
  {
    case 1:
      return "stopping";
    case 2:
      return "fault";
    default:
      return "none";
  }
}

const char * feedback_phase_name(
  uint8_t goal_phase, uint8_t execution_state, uint8_t stop_phase)
{
  if (stop_phase == 1)
  {
    return "stopping";
  }
  if (stop_phase == 2)
  {
    return "fault";
  }
  switch (static_cast<admittance_controller::ExecutionState>(execution_state))
  {
    case admittance_controller::ExecutionState::Fault:
      return "fault";
    case admittance_controller::ExecutionState::Stopping:
      return "stopping";
    case admittance_controller::ExecutionState::Hold:
      return "hold";
    default:
      break;
  }
  switch (static_cast<GoalPhase>(goal_phase))
  {
    case GoalPhase::Pending:
      return "pending";
    case GoalPhase::Executing:
      return "executing";
    case GoalPhase::EndpointWait:
      return "endpoint_wait";
    case GoalPhase::WaitingStopResult:
      return "stopping";
    case GoalPhase::ResultPending:
    case GoalPhase::Succeeded:
    case GoalPhase::Cancelled:
    case GoalPhase::Aborted:
      return "result_pending";
    case GoalPhase::Idle:
    default:
      return "idle";
  }
}

std::string feedback_status_json(
  const GoalFeedbackSnapshot & snapshot, int64_t published_ns)
{
  std::ostringstream stream;
  stream << std::setprecision(10);
  const bool velocity_available = snapshot.velocity_valid;
  const bool offset_available = snapshot.admittance_offset_valid;
  const bool candidate_available = snapshot.admittance_candidate_valid;
  const bool command_valid = snapshot.written_command_sequence != 0;
  const bool versions_match =
    snapshot.goal_motion_parameter_version == snapshot.active_motion_parameter_version &&
    snapshot.goal_admittance_parameter_version ==
    snapshot.active_admittance_parameter_version &&
    snapshot.goal_stop_parameter_version == snapshot.active_stop_parameter_version;
  const char * stop_state = "not_requested";
  if (snapshot.stop_unconfirmed)
  {
    stop_state = "unconfirmed";
  }
  else if (snapshot.stop_confirmed)
  {
    stop_state = "confirmed";
  }
  else if (snapshot.stop_requested && snapshot.stop_phase == 1)
  {
    stop_state = "stopping";
  }
  else if (snapshot.stop_phase == 2)
  {
    stop_state = "fault";
  }
  // 停止请求可能先于目标结果决定（例如候选拒绝事件）：此时任务原因还没
  // 写入 GoalContext，但本周期触发原因已经是“为什么开始停止”。
  const int32_t stop_reason_value =
    snapshot.original_reason != static_cast<int32_t>(
    admittance_controller::StopReason::None)
    ? snapshot.original_reason
    : snapshot.trigger.reason;

  stream << "{\"diagnostic_version\":" << kDiagnosticFormatVersion
         << ",\"kind\":\"" << (snapshot.event ? "event" : "sample") << '"'
         << ",\"event_kind\":\""
         << diagnostic_event_kind_name(snapshot.event_kind) << '"'
         << ",\"seq\":" << snapshot.sequence
         << ",\"cycle_sequence\":" << snapshot.cycle_sequence
         << ",\"control_time_ns\":" << snapshot.control_time_ns
         << ",\"cycle_compute_ns\":" << snapshot.cycle_compute_ns
         << ",\"cycle_compute_max_ns\":" << snapshot.cycle_compute_max_ns
         << ",\"cycle_overrun_count\":" << snapshot.cycle_overrun_count
         << ",\"measured_cycle_count\":" << snapshot.measured_cycle_count
         << ",\"published_ns\":" << published_ns
         << ",\"diagnostic_event_drops\":" << snapshot.diagnostic_event_drops
         << ",\"goal_id\":" << snapshot.goal_id
         << ",\"generation\":" << snapshot.execution_generation
         << ",\"goal_uuid\":";
  append_goal_uuid(stream, snapshot.goal_uuid);
  stream << ",\"controller_instance\":";
  append_escaped_text(stream, snapshot.configuration_session.data());
  stream << ",\"outcome\":\"" << goal_outcome_name(snapshot.outcome) << '"'
         << ",\"state\":\""
         << execution_state_name(snapshot.execution_state) << '"'
         << ",\"phase\":\""
         << feedback_phase_name(
              snapshot.goal_phase, snapshot.execution_state, snapshot.stop_phase)
         << '"'
         << ",\"stop_phase\":\""
         << feedback_stop_phase_name(snapshot.stop_phase) << '"'
         << ",\"final\":" << (snapshot.final ? "true" : "false")
         << ",\"trajectory_time\":" << snapshot.trajectory_time
         << ",\"segment_index\":" << snapshot.segment_index
         << ",\"joint_count\":" << snapshot.joint_count
         << ",\"velocity_available\":" << (velocity_available ? "true" : "false")
         << ",\"velocity_source\":\""
         << velocity_source_name(snapshot.velocity_source) << '"'
         << ",\"actual_acceleration_available\":false"
         << ",\"reference\":{\"positions\":";
  append_array(stream, snapshot.desired_position, snapshot.joint_count);
  stream << ",\"velocities\":";
  append_array(stream, snapshot.desired_velocity, snapshot.joint_count);
  stream << ",\"source\":\"nominal_reference\",\"acceleration_source\":\""
         << acceleration_source_name(snapshot.reference_acceleration_source)
         << "\",\"acceleration_valid\":"
         << (snapshot.reference_acceleration_valid ? "true" : "false") << '}';
  // 最终已写命令与名义参考分开：command 只包含最后成功写入控制器接口的值。
  stream << ",\"actual\":{\"positions\":";
  append_array(stream, snapshot.actual_position, snapshot.joint_count);
  stream << ",\"velocities\":";
  append_optional_array(
    stream, snapshot.actual_velocity, snapshot.joint_count, velocity_available);
  stream << ",\"source\":\"hardware_feedback\"}";
  stream << ",\"error\":{\"positions\":";
  append_array(stream, snapshot.error, snapshot.joint_count);
  stream << ",\"velocities\":";
  append_optional_array(
    stream, snapshot.error_velocity, snapshot.joint_count, velocity_available);
  stream << "},\"command\":{\"positions\":";
  append_array(stream, snapshot.command_position, snapshot.joint_count);
  stream << ",\"velocities\":";
  append_array(stream, snapshot.command_velocity, snapshot.joint_count);
  stream << ",\"accelerations\":";
  append_array(stream, snapshot.command_acceleration, snapshot.joint_count);
  stream << ",\"source\":\"last_written_command\",\"valid\":"
         << (command_valid ? "true" : "false")
         << ",\"sequence\":" << snapshot.written_command_sequence
         << ",\"hash\":\"";
  {
    std::ostringstream hash;
    hash << std::hex << std::setw(16) << std::setfill('0')
         << snapshot.written_command_hash;
    stream << hash.str();
  }
  stream << "\"}";
  // 候选是“本周期算出的值”，与是否提交、是否写入分开标记。
  stream << ",\"candidate\":{\"available\":"
         << (candidate_available ? "true" : "false")
         << ",\"positions\":";
  append_optional_array(
    stream, snapshot.candidate_position, snapshot.joint_count, candidate_available);
  stream << ",\"velocities\":";
  append_optional_array(
    stream, snapshot.candidate_velocity, snapshot.joint_count, candidate_available);
  stream << ",\"accelerations\":";
  append_optional_array(
    stream, snapshot.candidate_acceleration, snapshot.joint_count, candidate_available);
  stream << ",\"source\":\""
         << (snapshot.admittance_enabled ? "admittance_candidate" : "nominal_reference")
         << "\",\"committed\":"
         << (snapshot.admittance_candidate_committed ? "true" : "false")
         << ",\"commit_result\":\""
         << candidate_commit_result_name(snapshot.candidate_commit_result) << "\"}";
  // 偏移只表示候选减名义参考；是否提交由 committed/commit_result 单独标记。
  stream << ",\"admittance_offset\":{\"available\":"
         << (offset_available ? "true" : "false")
         << ",\"positions\":";
  append_optional_array(
    stream, snapshot.offset_position, snapshot.joint_count, offset_available);
  stream << ",\"velocities\":";
  append_optional_array(
    stream, snapshot.offset_velocity, snapshot.joint_count, offset_available);
  stream << ",\"source\":\"candidate_minus_nominal_reference\",\"committed\":"
         << (snapshot.admittance_candidate_committed ? "true" : "false")
         << ",\"commit_result\":\""
         << candidate_commit_result_name(snapshot.candidate_commit_result) << "\"}";

  // 候选拒绝与一般检查触发分开：前者说明候选已算出但未被接受。
  stream << ",\"candidate_rejection\":{\"rejected\":"
         << (snapshot.candidate_rejected ? "true" : "false")
         << ",\"detail\":";
  append_diagnostic_fault(stream, snapshot.candidate_rejection);
  stream << '}';

  // 四类检查状态与本周期触发项；数值 0/1/2/3 与 ExecutionTrace 一致。
  stream << ",\"checks\":{\"path\":" << snapshot.path_check
         << ",\"goal\":" << snapshot.goal_check
         << ",\"following\":" << snapshot.following_check
         << ",\"completion\":" << snapshot.completion_check
         << ",\"worst_joint\":" << snapshot.worst_joint
         << ",\"trigger\":";
  append_diagnostic_fault(stream, snapshot.trigger);
  stream << '}';

  // 停止阶段、确认状态与原始/停止失败原因分别保存，不能互相覆盖。
  stream << ",\"stop\":{\"requested\":"
         << (snapshot.stop_requested ? "true" : "false")
         << ",\"state\":\"" << stop_state << '"'
         << ",\"phase\":\"" << feedback_stop_phase_name(snapshot.stop_phase) << '"'
         << ",\"confirmed\":" << (snapshot.stop_confirmed ? "true" : "false")
         << ",\"unconfirmed\":" << (snapshot.stop_unconfirmed ? "true" : "false")
         << ",\"reason\":\"" << stop_reason_name(stop_reason_value) << '"'
         << ",\"failure_reason\":\""
         << stop_reason_name(snapshot.stop_failure.reason)
         << "\",\"failure\":";
  append_diagnostic_fault(stream, snapshot.stop_failure);
  stream << '}';
  stream << ",\"reasons\":{\"original\":\""
         << stop_reason_name(snapshot.original_reason)
         << "\",\"stop_failure\":\""
         << stop_reason_name(snapshot.stop_failure.reason)
         << "\",\"outcome\":\"" << goal_outcome_name(snapshot.outcome)
         << "\",\"trigger\":\""
         << stop_reason_name(snapshot.trigger.reason) << "\"}";

  // 三个参数版本必须同时一致，才说明执行期间没有混用新旧配置。
  stream << ",\"versions\":{\"goal\":{\"motion\":"
         << snapshot.goal_motion_parameter_version
         << ",\"admittance\":" << snapshot.goal_admittance_parameter_version
         << ",\"stop\":" << snapshot.goal_stop_parameter_version
         << "},\"active\":{\"motion\":"
         << snapshot.active_motion_parameter_version
         << ",\"admittance\":" << snapshot.active_admittance_parameter_version
         << ",\"stop\":" << snapshot.active_stop_parameter_version
         << "},\"match\":" << (versions_match ? "true" : "false") << '}';

  // 输入可用性汇总：未评估与“评估后无效”必须能区分。
  stream << ",\"inputs\":{\"velocity\":{\"available\":"
         << (velocity_available ? "true" : "false") << ",\"source\":\""
         << velocity_source_name(snapshot.velocity_source) << "\"}"
         << ",\"reference_acceleration\":{\"available\":"
         << (snapshot.reference_acceleration_valid ? "true" : "false")
         << ",\"source\":\""
         << acceleration_source_name(snapshot.reference_acceleration_source) << "\"}"
         << ",\"actual_acceleration\":{\"available\":false,"
            "\"source\":\"unavailable\"}"
         << ",\"admittance_inputs_evaluated\":"
         << (snapshot.admittance_inputs_evaluated ? "true" : "false")
         << ",\"force_raw\":{\"available\":"
         << (snapshot.raw_wrench_valid ? "true" : "false") << "}"
         << ",\"force_compensated\":{\"available\":"
         << (snapshot.compensated_wrench_valid ? "true" : "false") << "}"
         << ",\"external_transform\":{\"required\":"
         << (snapshot.external_transform_required ? "true" : "false")
         << ",\"valid\":"
         << (snapshot.external_transform_valid ? "true" : "false") << "}"
         << ",\"ft_freshness\":{\"available\":"
         << (snapshot.ft_freshness_available ? "true" : "false")
         << ",\"valid\":"
         << (snapshot.ft_freshness_valid ? "true" : "false") << "}}";

  const auto append_wrench = [&stream](
    const char * name, bool available, const char * frame,
    const std::array<double, 6> & values) {
    stream << ",\"" << name << "\":{\"available\":"
           << (available ? "true" : "false")
           << ",\"frame\":\"" << (frame != nullptr ? frame : "") << "\""
           << ",\"force\":";
    if (available)
    {
      stream << '[' << values[0] << ',' << values[1] << ',' << values[2] << ']';
    }
    else
    {
      stream << "null";
    }
    stream << ",\"torque\":";
    if (available)
    {
      stream << '[' << values[3] << ',' << values[4] << ',' << values[5] << ']';
    }
    else
    {
      stream << "null";
    }
    stream << '}';
  };
  append_wrench(
    "wrench_raw", snapshot.raw_wrench_valid,
    snapshot.raw_wrench_frame.data(), snapshot.raw_wrench);
  append_wrench(
    "wrench_compensated", snapshot.compensated_wrench_valid,
    snapshot.compensated_wrench_frame.data(), snapshot.compensated_wrench);
  stream << ",\"external_transform\":{\"required\":"
         << (snapshot.external_transform_required ? "true" : "false")
         << ",\"valid\":"
         << (snapshot.external_transform_valid ? "true" : "false") << '}';
  stream << ",\"ft_freshness\":{\"available\":"
         << (snapshot.ft_freshness_available ? "true" : "false")
         << ",\"valid\":"
         << (snapshot.ft_freshness_valid ? "true" : "false")
         << ",\"valid_value\":" << snapshot.ft_valid_value
         << ",\"age\":" << snapshot.ft_age
         << ",\"sequence\":" << snapshot.ft_sequence << '}';

  // 配置身份与逐目标有效容差分开：前者在整个配置内不变，后者只属于本目标。
  stream << ",\"configuration\":{\"name\":";
  append_escaped_text(stream, snapshot.configuration_name.data());
  stream << ",\"source\":";
  append_escaped_text(stream, snapshot.configuration_source.data());
  stream << ",\"source_digest\":";
  append_escaped_text(stream, snapshot.configuration_source_digest.data());
  stream << ",\"session_id\":";
  append_escaped_text(stream, snapshot.configuration_session.data());
  stream << ",\"parameter_digest\":";
  append_escaped_text(stream, snapshot.configuration_parameter_digest.data());
  stream << ",\"code_version\":";
  append_escaped_text(stream, snapshot.configuration_code_version.data());
  stream << ",\"fixed_configuration\":"
         << (snapshot.fixed_configuration ? "true" : "false")
         << ",\"admittance_enabled\":"
         << (snapshot.admittance_enabled ? "true" : "false") << '}';

  stream << ",\"goal_tolerances\":{\"available\":"
         << (snapshot.goal_tolerances_available ? "true" : "false")
         << ",\"action_goal_time_tolerance\":"
         << snapshot.action_goal_time_tolerance
         << ",\"completion_timeout\":" << snapshot.effective_completion_timeout
         << ",\"action_override_counts\":{\"path\":"
         << snapshot.path_action_override_count << ",\"goal\":"
         << snapshot.goal_action_override_count << '}';
  if (snapshot.goal_tolerances_available)
  {
    stream << ",\"path_position\":";
    append_tolerance_series(
      stream, snapshot.path_position_tolerance,
      snapshot.path_position_tolerance_source, snapshot.joint_count);
    stream << ",\"goal_position\":";
    append_tolerance_series(
      stream, snapshot.goal_position_tolerance,
      snapshot.goal_position_tolerance_source, snapshot.joint_count);
    stream << ",\"goal_velocity\":";
    append_tolerance_series(
      stream, snapshot.goal_velocity_tolerance,
      snapshot.goal_velocity_tolerance_source, snapshot.joint_count);
    stream << ",\"following_position\":";
    append_tolerance_series(
      stream, snapshot.following_position_tolerance,
      snapshot.following_position_tolerance_source, snapshot.joint_count);
    stream << ",\"completion_position\":";
    append_tolerance_series(
      stream, snapshot.completion_position_tolerance,
      snapshot.completion_position_tolerance_source, snapshot.joint_count);
    stream << ",\"completion_velocity\":";
    append_tolerance_series(
      stream, snapshot.completion_velocity_tolerance,
      snapshot.completion_velocity_tolerance_source, snapshot.joint_count);
  }
  stream << '}';
  stream << '}';
  return stream.str();
}

}  // namespace moon_jtac_controller
