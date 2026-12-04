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

#ifndef MOON_JTAC_CONTROLLER__TEST__JTAC_REPLAY_RECORDER_HPP_
#define MOON_JTAC_CONTROLLER__TEST__JTAC_REPLAY_RECORDER_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <ostream>
#include <sstream>
#include <string>
#include <vector>

#include "moon_jtac_controller/execution_trace.hpp"
#include "moon_jtac_controller/feedback_snapshot.hpp"

namespace jtac_replay
{
// 录制器只用于测试：所有记录都来自实时侧已有的定长快照、轨迹缓冲和
// Testable 测试 seam。它不进入生产 RT 日志路径，也不改变控制决策。

constexpr size_t kMaxJoints = 8;
constexpr size_t kMaxTraces = 4;
constexpr size_t kMaxWrites = 4;
// 一个周期最多三次检查/写入尝试（正常→停止→故障保持）；留一个空槽便于
// 记录意外的额外尝试而不截断。
constexpr size_t kMaxChecks = 4;

struct WriteAttempt
{
  size_t joint_count = 0;
  std::array<double, kMaxJoints> positions{};
  bool ok = false;
};

/// 单个周期的逐关节观察值。有效标志区分“本周期不适用”和“数值恰好为零”。
struct JointObservation
{
  size_t joint_count = 0;
  uint8_t nominal_source = 0;   // 0 无，1 轨迹采样，2 末端名义终点
  bool nominal_valid = false;   // 本周期名义参考（轨迹采样或末端名义终点）
  bool candidate_valid = false;  // 本周期已生成导纳候选
  bool command_valid = false;    // 存在最近一次成功写入的命令
  bool command_written_this_cycle = false;
  bool history_valid = false;    // 正式命令历史可用
  bool history_velocity_valid = false;
  std::array<double, kMaxJoints> nominal_position{};
  std::array<double, kMaxJoints> nominal_velocity{};
  std::array<double, kMaxJoints> nominal_acceleration{};
  std::array<double, kMaxJoints> candidate_position{};
  std::array<double, kMaxJoints> candidate_velocity{};
  std::array<double, kMaxJoints> candidate_acceleration{};
  std::array<double, kMaxJoints> command_position{};
  std::array<double, kMaxJoints> command_velocity{};
  std::array<double, kMaxJoints> command_acceleration{};
  std::array<double, kMaxJoints> history_position{};
  std::array<double, kMaxJoints> history_velocity{};
};

/// 一次 write_checked_command 尝试：输入命令、纯检查结果和接口调用结果。
/// 拒绝可能发生在制动检查/最终检查（未调用接口），也可能发生在接口写入。
struct CheckAttempt
{
  size_t index = 0;
  bool require_normal_tracking = false;
  size_t joint_count = 0;
  std::array<double, kMaxJoints> positions{};
  std::array<double, kMaxJoints> velocities{};
  std::array<double, kMaxJoints> accelerations{};
  bool accepted = false;       // write_checked_command 整体成功
  bool sink_called = false;    // 纯检查通过后是否实际调用命令出口
  uint8_t sink_outcome = 0;    // WriteOutcome；只在 sink_called 时有意义
  int32_t sink_reason = 0;     // WriteResult::reason
  bool interface_called = false;
  bool interface_accepted = false;
  int32_t reason = 0;
  int32_t status = 0;
  int32_t constraint = 0;
  int32_t joint = -1;
  int32_t component = -1;
  double value = 0.0;
  double limit = 0.0;
  double allowed_lower = 0.0;
  double allowed_upper = 0.0;
  double required_space = 0.0;
  double remaining_space = 0.0;
};

struct RequestRecord
{
  uint64_t index = 0;
  size_t joint_count = 0;
  size_t point_count = 0;
  bool all_have_positions = false;
  bool all_have_velocities = false;
  bool all_have_accelerations = false;
  bool all_have_efforts = false;
  bool consistent_velocity_sizes = false;
  bool consistent_acceleration_sizes = false;
  bool finite_values = false;
  double first_position0 = 0.0;
  double first_velocity0 = 0.0;
  double first_acceleration0 = 0.0;
  double first_time_from_start = 0.0;
  int32_t response = 0;  // rclcpp_action::GoalResponse
};

struct CycleRecord
{
  std::string instance;
  uint64_t cycle_index = 0;
  int64_t update_time_ns = 0;  // 本周期 update() 收到的 ROS 时间
  double dt = 0.0;
  int32_t return_code = 0;  // controller_interface::return_type：0 OK，1 ERROR
  size_t joint_count = 0;
  std::array<double, kMaxJoints> q_before{};
  std::array<double, kMaxJoints> v_before{};
  bool velocity_state_available = false;
  bool has_scheduled_start = false;
  int64_t scheduled_start_ns = 0;
  bool has_pending_goal = false;
  uint64_t pending_goal_id = 0;
  uint64_t pending_request_sequence = 0;

  moon_jtac_controller::GoalFeedbackSnapshot snapshot;
  bool snapshot_fresh = false;

  std::array<moon_jtac_controller::ExecutionTrace, kMaxTraces> traces{};
  size_t trace_count = 0;

  std::array<WriteAttempt, kMaxWrites> writes{};
  size_t write_count = 0;

  // ===== 9.1 观察字段：只在测试/非实时侧录制，不进入 run1/run2 的冻结 schema =====
  uint64_t current_goal_id = 0;
  uint64_t current_execution_generation = 0;
  uint64_t current_request_sequence = 0;
  bool has_current_goal = false;
  JointObservation joints;
  std::array<CheckAttempt, kMaxChecks> checks{};
  size_t check_count = 0;
  bool filter_committed = false;
  bool admittance_candidate_prepared = false;

  bool goal_active = false;
  size_t ready_result_count = 0;
  uint8_t exit_phase = 0;
  bool takeover_verified = false;
  uint8_t state = 0;
  uint8_t stop_phase = 0;
  uint64_t last_consumed_request = 0;
  uint64_t next_request_sequence = 0;
  uint64_t last_consumed_cancel = 0;
  uint64_t next_cancel_sequence = 0;
  uint64_t motion_parameter_version = 0;
  uint64_t admittance_parameter_version = 0;
  uint64_t stop_parameter_version = 0;

  bool stop_active = false;
  uint64_t stop_id = 0;
  double stop_elapsed = 0.0;
  bool stop_command_complete = false;
  bool stop_endpoint_valid = false;
  bool stop_feedback_settled = false;
  bool stop_confirmed = false;
  uint64_t stop_confirm_count = 0;
  double stop_settle_elapsed = 0.0;

  // 非确定字段，单独放在 nd 中，不参与重复运行比较。
  int64_t steady_clock_ns = 0;
};

struct Capture
{
  std::vector<RequestRecord> requests;
  std::vector<CycleRecord> cycles;
};

inline std::string replay_directory()
{
  const char * value = std::getenv("JTAC_REPLAY_DIR");
  return value == nullptr ? std::string{} : std::string(value);
}

inline bool replay_enabled()
{
  return !replay_directory().empty();
}

inline void json_number(std::ostream & os, double value)
{
  if (!std::isfinite(value))
  {
    os << "null";
    return;
  }
  os << std::setprecision(17) << value;
}

inline void json_array(
  std::ostream & os, const double * values, size_t count)
{
  os << '[';
  for (size_t i = 0; i < count; ++i)
  {
    if (i != 0)
    {
      os << ',';
    }
    json_number(os, values[i]);
  }
  os << ']';
}

inline void json_string(std::ostream & os, const std::string & value)
{
  os << '"';
  for (const char c : value)
  {
    switch (c)
    {
      case '\\':
        os << "\\\\";
        break;
      case '"':
        os << "\\\"";
        break;
      case '\n':
        os << "\\n";
        break;
      case '\r':
        os << "\\r";
        break;
      case '\t':
        os << "\\t";
        break;
      default:
        os << c;
        break;
    }
  }
  os << '"';
}

inline void json_fixed_string(
  std::ostream & os, const char * value, size_t capacity)
{
  const size_t length = strnlen(value, capacity);
  json_string(os, std::string(value, length));
}

inline void json_fault(std::ostream & os, const moon_jtac_controller::DiagnosticFault & fault)
{
  os << "{\"reason\":" << fault.reason
     << ",\"status\":" << fault.status
     << ",\"constraint\":" << fault.constraint
     << ",\"joint\":" << fault.joint
     << ",\"component\":" << fault.component
     << ",\"value\":";
  json_number(os, fault.value);
  os << ",\"limit\":";
  json_number(os, fault.limit);
  os << ",\"allowed_lower\":";
  json_number(os, fault.allowed_lower);
  os << ",\"allowed_upper\":";
  json_number(os, fault.allowed_upper);
  os << ",\"required_space\":";
  json_number(os, fault.required_space);
  os << ",\"remaining_space\":";
  json_number(os, fault.remaining_space);
  os << '}';
}

inline void serialize_trace(std::ostream & os, const moon_jtac_controller::ExecutionTrace & trace)
{
  os << "{\"cycle\":" << trace.cycle
     << ",\"goal_id\":" << trace.goal_id
     << ",\"execution_generation\":" << trace.execution_generation
     << ",\"trajectory_slot\":" << trace.trajectory_slot
     << ",\"command_sequence\":" << trace.command_sequence
     << ",\"command_hash\":" << trace.command_hash
     << ",\"reference_hash\":" << trace.reference_hash
     << ",\"dt\":";
  json_number(os, trace.dt);
  os << ",\"sampled_time\":";
  json_number(os, trace.sampled_time);
  os << ",\"committed_before\":";
  json_number(os, trace.committed_before);
  os << ",\"committed_after\":";
  json_number(os, trace.committed_after);
  os << ",\"wait_elapsed\":";
  json_number(os, trace.wait_elapsed);
  os << ",\"path_check\":" << trace.path_check
     << ",\"goal_check\":" << trace.goal_check
     << ",\"following_check\":" << trace.following_check
     << ",\"completion_check\":" << trace.completion_check
     << ",\"goal_worst_joint\":" << trace.goal_worst_joint
     << ",\"check_joint\":" << trace.check_joint
     << ",\"check_component\":" << trace.check_component
     << ",\"check_value\":";
  json_number(os, trace.check_value);
  os << ",\"check_limit\":";
  json_number(os, trace.check_limit);
  os << ",\"path_error0\":";
  json_number(os, trace.path_error0);
  os << ",\"goal_position_error\":";
  json_number(os, trace.goal_position_error);
  os << ",\"goal_velocity_error\":";
  json_number(os, trace.goal_velocity_error);
  os << ",\"following_error0\":";
  json_number(os, trace.following_error0);
  os << ",\"actual_velocity0\":";
  json_number(os, trace.actual_velocity0);
  os << ",\"velocity_source\":" << static_cast<int>(trace.velocity_source)
     << ",\"stop_failure_reason\":" << trace.stop_failure_reason
     << ",\"stop_failure_joint\":" << trace.stop_failure_joint
     << ",\"stop_failure_value\":";
  json_number(os, trace.stop_failure_value);
  os << ",\"stop_failure_limit\":";
  json_number(os, trace.stop_failure_limit);
  os << ",\"reference_position0\":";
  json_number(os, trace.reference_position0);
  os << ",\"reference_velocity0\":";
  json_number(os, trace.reference_velocity0);
  os << ",\"reference_acceleration0\":";
  json_number(os, trace.reference_acceleration0);
  os << ",\"correction_position0\":";
  json_number(os, trace.correction_position0);
  os << ",\"correction_velocity0\":";
  json_number(os, trace.correction_velocity0);
  os << ",\"correction_acceleration0\":";
  json_number(os, trace.correction_acceleration0);
  os << ",\"command_position0\":";
  json_number(os, trace.command_position0);
  os << ",\"command_velocity0\":";
  json_number(os, trace.command_velocity0);
  os << ",\"command_acceleration0\":";
  json_number(os, trace.command_acceleration0);
  os << ",\"segment_index\":" << trace.segment_index
     << ",\"execution_state\":" << trace.execution_state
     << ",\"goal_phase\":" << trace.goal_phase
     << ",\"reason\":" << trace.reason
     << ",\"reference_acceleration_source\":"
     << static_cast<int>(trace.reference_acceleration_source)
     << ",\"output_source\":" << static_cast<int>(trace.output_source)
     << ",\"kind\":" << static_cast<int>(trace.kind)
     << ",\"have_goal\":" << (trace.have_goal ? "true" : "false")
     << ",\"sampled\":" << (trace.sampled ? "true" : "false")
     << ",\"first_sample\":" << (trace.first_sample ? "true" : "false")
     << ",\"write_attempted\":" << (trace.write_attempted ? "true" : "false")
     << ",\"write_ok\":" << (trace.write_ok ? "true" : "false")
     << ",\"candidate_write_attempted\":"
     << (trace.candidate_write_attempted ? "true" : "false")
     << ",\"candidate_write_ok\":" << (trace.candidate_write_ok ? "true" : "false")
     << ",\"committed\":" << (trace.committed ? "true" : "false")
     << ",\"frozen\":" << (trace.frozen ? "true" : "false")
     << ",\"admittance_enabled\":" << (trace.admittance_enabled ? "true" : "false")
     << ",\"admittance_candidate_prepared\":"
     << (trace.admittance_candidate_prepared ? "true" : "false")
     << ",\"reference_acceleration_valid\":"
     << (trace.reference_acceleration_valid ? "true" : "false")
     << '}';
}

inline void serialize_snapshot(std::ostream & os, const moon_jtac_controller::GoalFeedbackSnapshot & s)
{
  const size_t n = std::min<size_t>(s.joint_count, moon_jtac_controller::kMaxFeedbackJoints);
  os << "{\"sequence\":" << s.sequence
     << ",\"slot\":" << s.slot
     << ",\"goal_id\":" << s.goal_id
     << ",\"execution_generation\":" << s.execution_generation
     << ",\"trajectory_time\":";
  json_number(os, s.trajectory_time);
  os << ",\"segment_index\":" << s.segment_index
     << ",\"joint_count\":" << s.joint_count
     << ",\"goal_phase\":" << static_cast<int>(s.goal_phase)
     << ",\"execution_state\":" << static_cast<int>(s.execution_state)
     << ",\"stop_phase\":" << static_cast<int>(s.stop_phase)
     << ",\"velocity_valid\":" << (s.velocity_valid ? "true" : "false")
     << ",\"final\":" << (s.final ? "true" : "false")
     << ",\"cycle_sequence\":" << s.cycle_sequence
     << ",\"control_time_ns\":" << s.control_time_ns
     << ",\"measured_cycle_count\":" << s.measured_cycle_count
     << ",\"written_command_sequence\":" << s.written_command_sequence
     << ",\"written_command_hash\":" << s.written_command_hash
     << ",\"fixed_configuration\":" << (s.fixed_configuration ? "true" : "false")
     << ",\"admittance_enabled\":" << (s.admittance_enabled ? "true" : "false")
     << ",\"admittance_inputs_evaluated\":"
     << (s.admittance_inputs_evaluated ? "true" : "false")
     << ",\"reference_acceleration_valid\":"
     << (s.reference_acceleration_valid ? "true" : "false")
     << ",\"reference_acceleration_source\":"
     << static_cast<int>(s.reference_acceleration_source)
     << ",\"velocity_source\":" << static_cast<int>(s.velocity_source)
     << ",\"desired_position\":";
  json_array(os, s.desired_position.data(), n);
  os << ",\"desired_velocity\":";
  json_array(os, s.desired_velocity.data(), n);
  os << ",\"actual_position\":";
  json_array(os, s.actual_position.data(), n);
  os << ",\"actual_velocity\":";
  json_array(os, s.actual_velocity.data(), n);
  os << ",\"error\":";
  json_array(os, s.error.data(), n);
  os << ",\"error_velocity\":";
  json_array(os, s.error_velocity.data(), n);
  os << ",\"command_position\":";
  json_array(os, s.command_position.data(), n);
  os << ",\"command_velocity\":";
  json_array(os, s.command_velocity.data(), n);
  os << ",\"command_acceleration\":";
  json_array(os, s.command_acceleration.data(), n);
  os << ",\"offset_position\":";
  json_array(os, s.offset_position.data(), n);
  os << ",\"offset_velocity\":";
  json_array(os, s.offset_velocity.data(), n);
  os << ",\"admittance_candidate_valid\":"
     << (s.admittance_candidate_valid ? "true" : "false")
     << ",\"admittance_candidate_committed\":"
     << (s.admittance_candidate_committed ? "true" : "false")
     << ",\"candidate_commit_result\":" << static_cast<int>(s.candidate_commit_result)
     << ",\"candidate_position\":";
  json_array(os, s.candidate_position.data(), n);
  os << ",\"candidate_velocity\":";
  json_array(os, s.candidate_velocity.data(), n);
  os << ",\"candidate_acceleration\":";
  json_array(os, s.candidate_acceleration.data(), n);
  os << ",\"raw_wrench_valid\":" << (s.raw_wrench_valid ? "true" : "false")
     << ",\"compensated_wrench_valid\":"
     << (s.compensated_wrench_valid ? "true" : "false")
     << ",\"raw_wrench\":";
  json_array(os, s.raw_wrench.data(), s.raw_wrench.size());
  os << ",\"compensated_wrench\":";
  json_array(os, s.compensated_wrench.data(), s.compensated_wrench.size());
  os << ",\"external_transform_required\":"
     << (s.external_transform_required ? "true" : "false")
     << ",\"external_transform_valid\":"
     << (s.external_transform_valid ? "true" : "false")
     << ",\"ft_freshness_available\":"
     << (s.ft_freshness_available ? "true" : "false")
     << ",\"ft_freshness_valid\":"
     << (s.ft_freshness_valid ? "true" : "false")
     << ",\"ft_valid_value\":";
  json_number(os, s.ft_valid_value);
  os << ",\"ft_sequence\":";
  json_number(os, s.ft_sequence);
  os << ",\"path_check\":" << s.path_check
     << ",\"goal_check\":" << s.goal_check
     << ",\"following_check\":" << s.following_check
     << ",\"completion_check\":" << s.completion_check
     << ",\"worst_joint\":" << s.worst_joint
     << ",\"trigger\":";
  json_fault(os, s.trigger);
  os << ",\"candidate_rejected\":" << (s.candidate_rejected ? "true" : "false")
     << ",\"candidate_rejection\":";
  json_fault(os, s.candidate_rejection);
  os << ",\"stop_requested\":" << (s.stop_requested ? "true" : "false")
     << ",\"stop_confirmed\":" << (s.stop_confirmed ? "true" : "false")
     << ",\"stop_unconfirmed\":" << (s.stop_unconfirmed ? "true" : "false")
     << ",\"original_reason\":" << s.original_reason
     << ",\"stop_failure\":";
  json_fault(os, s.stop_failure);
  os << ",\"goal_motion_parameter_version\":" << s.goal_motion_parameter_version
     << ",\"goal_admittance_parameter_version\":"
     << s.goal_admittance_parameter_version
     << ",\"goal_stop_parameter_version\":" << s.goal_stop_parameter_version
     << ",\"active_motion_parameter_version\":" << s.active_motion_parameter_version
     << ",\"active_admittance_parameter_version\":"
     << s.active_admittance_parameter_version
     << ",\"active_stop_parameter_version\":" << s.active_stop_parameter_version
     << ",\"configuration_name\":";
  json_fixed_string(os, s.configuration_name.data(), s.configuration_name.size());
  os << ",\"configuration_source\":";
  json_fixed_string(os, s.configuration_source.data(), s.configuration_source.size());
  os << ",\"configuration_parameter_digest\":";
  json_fixed_string(
    os, s.configuration_parameter_digest.data(),
    s.configuration_parameter_digest.size());
  os << ",\"configuration_source_digest\":";
  json_fixed_string(
    os, s.configuration_source_digest.data(), s.configuration_source_digest.size());
  os << '}';
}

inline void serialize_write(std::ostream & os, const WriteAttempt & write)
{
  os << "{\"joint_count\":" << write.joint_count << ",\"positions\":";
  json_array(os, write.positions.data(), write.joint_count);
  os << ",\"ok\":" << (write.ok ? "true" : "false") << '}';
}

inline void serialize_joint_observation(
  std::ostream & os, const JointObservation & observation)
{
  os << "{\"joint_count\":" << observation.joint_count
     << ",\"nominal_source\":"
     << static_cast<int>(observation.nominal_source)
     << ",\"nominal_valid\":"
     << (observation.nominal_valid ? "true" : "false")
     << ",\"nominal_position\":";
  json_array(os, observation.nominal_position.data(), observation.joint_count);
  os << ",\"nominal_velocity\":";
  json_array(os, observation.nominal_velocity.data(), observation.joint_count);
  os << ",\"nominal_acceleration\":";
  json_array(os, observation.nominal_acceleration.data(), observation.joint_count);
  os << ",\"candidate_valid\":"
     << (observation.candidate_valid ? "true" : "false")
     << ",\"candidate_position\":";
  json_array(os, observation.candidate_position.data(), observation.joint_count);
  os << ",\"candidate_velocity\":";
  json_array(os, observation.candidate_velocity.data(), observation.joint_count);
  os << ",\"candidate_acceleration\":";
  json_array(os, observation.candidate_acceleration.data(), observation.joint_count);
  os << ",\"command_valid\":"
     << (observation.command_valid ? "true" : "false")
     << ",\"command_written_this_cycle\":"
     << (observation.command_written_this_cycle ? "true" : "false")
     << ",\"command_position\":";
  json_array(os, observation.command_position.data(), observation.joint_count);
  os << ",\"command_velocity\":";
  json_array(os, observation.command_velocity.data(), observation.joint_count);
  os << ",\"command_acceleration\":";
  json_array(os, observation.command_acceleration.data(), observation.joint_count);
  os << ",\"history_valid\":"
     << (observation.history_valid ? "true" : "false")
     << ",\"history_velocity_valid\":"
     << (observation.history_velocity_valid ? "true" : "false")
     << ",\"history_position\":";
  json_array(os, observation.history_position.data(), observation.joint_count);
  os << ",\"history_velocity\":";
  json_array(os, observation.history_velocity.data(), observation.joint_count);
  os << '}';
}

inline void serialize_check_attempt(std::ostream & os, const CheckAttempt & check)
{
  os << "{\"index\":" << check.index
     << ",\"require_normal_tracking\":"
     << (check.require_normal_tracking ? "true" : "false")
     << ",\"joint_count\":" << check.joint_count
     << ",\"positions\":";
  json_array(os, check.positions.data(), check.joint_count);
  os << ",\"velocities\":";
  json_array(os, check.velocities.data(), check.joint_count);
  os << ",\"accelerations\":";
  json_array(os, check.accelerations.data(), check.joint_count);
  os << ",\"accepted\":" << (check.accepted ? "true" : "false")
     << ",\"sink_called\":" << (check.sink_called ? "true" : "false")
     << ",\"sink_outcome\":" << static_cast<int>(check.sink_outcome)
     << ",\"sink_reason\":" << check.sink_reason
     << ",\"interface_called\":"
     << (check.interface_called ? "true" : "false")
     << ",\"interface_accepted\":"
     << (check.interface_accepted ? "true" : "false")
     << ",\"reason\":" << check.reason
     << ",\"status\":" << check.status
     << ",\"constraint\":" << check.constraint
     << ",\"joint\":" << check.joint
     << ",\"component\":" << check.component
     << ",\"value\":";
  json_number(os, check.value);
  os << ",\"limit\":";
  json_number(os, check.limit);
  os << ",\"allowed_lower\":";
  json_number(os, check.allowed_lower);
  os << ",\"allowed_upper\":";
  json_number(os, check.allowed_upper);
  os << ",\"required_space\":";
  json_number(os, check.required_space);
  os << ",\"remaining_space\":";
  json_number(os, check.remaining_space);
  os << '}';
}

// serialize_cycle_det 定义在下方；观察记录复用同一份完整基础字段。
inline void serialize_cycle_det(std::ostream & os, const CycleRecord & record);

/// 9.1 观察记录：完整循环记录的嵌套副本 + 逐关节数值/每次尝试结果。
/// run1/run2 的冻结 schema 不变；本记录单独写入 observe*.jsonl。
inline void serialize_cycle_observe(
  std::ostream & os, const CycleRecord & record)
{
  os << "{\"record\":\"cycle_observe\",\"base\":";
  serialize_cycle_det(os, record);
  os << ",\"current_goal_id\":" << record.current_goal_id
     << ",\"current_execution_generation\":"
     << record.current_execution_generation
     << ",\"current_request_sequence\":" << record.current_request_sequence
     << ",\"has_current_goal\":"
     << (record.has_current_goal ? "true" : "false")
     << ",\"filter_committed\":"
     << (record.filter_committed ? "true" : "false")
     << ",\"admittance_candidate_prepared\":"
     << (record.admittance_candidate_prepared ? "true" : "false")
     << ",\"joints\":";
  serialize_joint_observation(os, record.joints);
  os << ",\"checks\":[";
  for (size_t i = 0; i < record.check_count; ++i)
  {
    if (i != 0)
    {
      os << ',';
    }
    serialize_check_attempt(os, record.checks[i]);
  }
  os << "]}";
}

inline void serialize_cycle_det(std::ostream & os, const CycleRecord & record)
{
  os << "{\"record\":\"cycle\""
     << ",\"instance\":";
  json_string(os, record.instance);
  os << ",\"cycle_index\":" << record.cycle_index
     << ",\"update_time_ns\":" << record.update_time_ns
     << ",\"dt\":";
  json_number(os, record.dt);
  os << ",\"return_code\":" << record.return_code
     << ",\"joint_count\":" << record.joint_count
     << ",\"q_before\":";
  json_array(os, record.q_before.data(), record.joint_count);
  os << ",\"v_before\":";
  json_array(os, record.v_before.data(), record.joint_count);
  os << ",\"velocity_state_available\":"
     << (record.velocity_state_available ? "true" : "false")
     << ",\"has_scheduled_start\":"
     << (record.has_scheduled_start ? "true" : "false")
     << ",\"scheduled_start_ns\":" << record.scheduled_start_ns
     << ",\"has_pending_goal\":"
     << (record.has_pending_goal ? "true" : "false")
     << ",\"pending_goal_id\":" << record.pending_goal_id
     << ",\"pending_request_sequence\":" << record.pending_request_sequence
     << ",\"snapshot_fresh\":" << (record.snapshot_fresh ? "true" : "false")
     << ",\"snapshot\":";
  serialize_snapshot(os, record.snapshot);
  os << ",\"traces\":[";
  for (size_t i = 0; i < record.trace_count; ++i)
  {
    if (i != 0)
    {
      os << ',';
    }
    serialize_trace(os, record.traces[i]);
  }
  os << "],\"writes\":[";
  for (size_t i = 0; i < record.write_count; ++i)
  {
    if (i != 0)
    {
      os << ',';
    }
    serialize_write(os, record.writes[i]);
  }
  os << ']'
     << ",\"goal_active\":" << (record.goal_active ? "true" : "false")
     << ",\"ready_result_count\":" << record.ready_result_count
     << ",\"exit_phase\":" << static_cast<int>(record.exit_phase)
     << ",\"takeover_verified\":"
     << (record.takeover_verified ? "true" : "false")
     << ",\"state\":" << static_cast<int>(record.state)
     << ",\"stop_phase\":" << static_cast<int>(record.stop_phase)
     << ",\"last_consumed_request\":" << record.last_consumed_request
     << ",\"next_request_sequence\":" << record.next_request_sequence
     << ",\"last_consumed_cancel\":" << record.last_consumed_cancel
     << ",\"next_cancel_sequence\":" << record.next_cancel_sequence
     << ",\"motion_parameter_version\":" << record.motion_parameter_version
     << ",\"admittance_parameter_version\":" << record.admittance_parameter_version
     << ",\"stop_parameter_version\":" << record.stop_parameter_version
     << ",\"stop_active\":" << (record.stop_active ? "true" : "false")
     << ",\"stop_id\":" << record.stop_id
     << ",\"stop_elapsed\":";
  json_number(os, record.stop_elapsed);
  os << ",\"stop_command_complete\":"
     << (record.stop_command_complete ? "true" : "false")
     << ",\"stop_endpoint_valid\":"
     << (record.stop_endpoint_valid ? "true" : "false")
     << ",\"stop_feedback_settled\":"
     << (record.stop_feedback_settled ? "true" : "false")
     << ",\"stop_confirmed\":" << (record.stop_confirmed ? "true" : "false")
     << ",\"stop_confirm_count\":" << record.stop_confirm_count
     << ",\"stop_settle_elapsed\":";
  json_number(os, record.stop_settle_elapsed);
  os << '}';
}

inline void serialize_request_det(std::ostream & os, const RequestRecord & record)
{
  os << "{\"record\":\"request\""
     << ",\"index\":" << record.index
     << ",\"joint_count\":" << record.joint_count
     << ",\"point_count\":" << record.point_count
     << ",\"all_have_positions\":"
     << (record.all_have_positions ? "true" : "false")
     << ",\"all_have_velocities\":"
     << (record.all_have_velocities ? "true" : "false")
     << ",\"all_have_accelerations\":"
     << (record.all_have_accelerations ? "true" : "false")
     << ",\"all_have_efforts\":" << (record.all_have_efforts ? "true" : "false")
     << ",\"consistent_velocity_sizes\":"
     << (record.consistent_velocity_sizes ? "true" : "false")
     << ",\"consistent_acceleration_sizes\":"
     << (record.consistent_acceleration_sizes ? "true" : "false")
     << ",\"finite_values\":" << (record.finite_values ? "true" : "false")
     << ",\"first_position0\":";
  json_number(os, record.first_position0);
  os << ",\"first_velocity0\":";
  json_number(os, record.first_velocity0);
  os << ",\"first_acceleration0\":";
  json_number(os, record.first_acceleration0);
  os << ",\"first_time_from_start\":";
  json_number(os, record.first_time_from_start);
  os << ",\"response\":" << record.response << '}';
}

inline std::string serialize_cycle_nd(const CycleRecord & record)
{
  std::ostringstream os;
  os.imbue(std::locale::classic());
  os << "{\"steady_clock_ns\":" << record.steady_clock_ns
     << ",\"snapshot_sequence\":" << record.snapshot.sequence
     << ",\"cycle_compute_ns\":" << record.snapshot.cycle_compute_ns
     << ",\"cycle_compute_max_ns\":" << record.snapshot.cycle_compute_max_ns
     << ",\"cycle_overrun_count\":" << record.snapshot.cycle_overrun_count
     << ",\"ft_age\":";
  json_number(os, record.snapshot.ft_age);
  os << ",\"configuration_session\":";
  json_fixed_string(
    os, record.snapshot.configuration_session.data(),
    record.snapshot.configuration_session.size());
  os << ",\"configuration_code_version\":";
  json_fixed_string(
    os, record.snapshot.configuration_code_version.data(),
    record.snapshot.configuration_code_version.size());
  os << '}';
  return os.str();
}

inline std::string serialize_capture_det(const Capture & capture)
{
  std::ostringstream os;
  os.imbue(std::locale::classic());
  for (const auto & request : capture.requests)
  {
    serialize_request_det(os, request);
    os << '\n';
  }
  for (const auto & cycle : capture.cycles)
  {
    serialize_cycle_det(os, cycle);
    os << '\n';
  }
  return os.str();
}

inline bool write_capture(
  const std::string & scenario, const Capture & capture, int run)
{
  const std::string directory = replay_directory();
  if (directory.empty())
  {
    return true;
  }
  const std::filesystem::path scenario_dir =
    std::filesystem::path(directory) / scenario;
  std::error_code error;
  std::filesystem::create_directories(scenario_dir, error);
  if (error)
  {
    return false;
  }
  std::ofstream file(scenario_dir / ("run" + std::to_string(run) + ".jsonl"));
  if (!file)
  {
    return false;
  }
  file.imbue(std::locale::classic());
  std::ofstream observe(
    scenario_dir / ("observe" + std::to_string(run) + ".jsonl"));
  if (!observe)
  {
    return false;
  }
  observe.imbue(std::locale::classic());
  file << "{\"det\":{\"record\":\"meta\",\"schema\":1,\"scenario\":";
  json_string(file, scenario);
  file << ",\"run\":" << run
       << ",\"cycle_records\":" << capture.cycles.size()
       << ",\"request_records\":" << capture.requests.size()
       << "},\"nd\":{\"wall_time_ns\":"
       << std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count()
       << "}}\n";
  for (const auto & request : capture.requests)
  {
    file << "{\"det\":";
    serialize_request_det(file, request);
    file << ",\"nd\":{}}\n";
  }
  observe << "{\"det\":{\"record\":\"meta\",\"schema\":2,"
          << "\"source\":\"observe\",\"scenario\":";
  json_string(observe, scenario);
  observe << ",\"run\":" << run
          << ",\"cycle_records\":" << capture.cycles.size()
          << "},\"nd\":{}}\n";
  for (const auto & cycle : capture.cycles)
  {
    file << "{\"det\":";
    serialize_cycle_det(file, cycle);
    file << ",\"nd\":" << serialize_cycle_nd(cycle) << "}\n";
    observe << "{\"det\":";
    serialize_cycle_observe(observe, cycle);
    observe << ",\"nd\":" << serialize_cycle_nd(cycle) << "}\n";
  }
  return static_cast<bool>(file) && static_cast<bool>(observe);
}
}  // namespace jtac_replay

#endif  // MOON_JTAC_CONTROLLER__TEST__JTAC_REPLAY_RECORDER_HPP_
