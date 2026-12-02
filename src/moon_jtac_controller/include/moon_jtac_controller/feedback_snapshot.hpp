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

#ifndef MOON_JTAC_CONTROLLER__FEEDBACK_SNAPSHOT_HPP_
#define MOON_JTAC_CONTROLLER__FEEDBACK_SNAPSHOT_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

#include "moon_jtac_controller/types/jtac_configuration.hpp"

namespace moon_jtac_controller
{
/// 固定上限；实时侧只写数组元素，不分配内存。数值与配置入口共用同一常量。
constexpr size_t kMaxFeedbackJoints = kMaxJtacJoints;

/// 诊断 JSON 契约版本。字段只追加；改变既有字段含义时必须递增，
/// 消费端按版本决定如何解释。第一版沿用 JSON，不新增消息包。
constexpr uint32_t kDiagnosticFormatVersion = 1;

/// 终态/拒绝事件类别。事件与周期采样走不同通道，不经过采样限频。
enum class DiagnosticEventKind : uint8_t
{
  None = 0,
  Final = 1,              // 目标结束/停止/故障的最后一帧
  CandidateRejected = 2,  // 正常候选已算出但最终检查或写入拒绝
  Result = 3,             // 目标结果已决定（原始原因与停止失败原因已写入）
};

/// 导纳候选的提交结果；不能把“候选已算出”当成“积分已提交”。
enum class CandidateCommitResult : uint8_t
{
  NotApplicable = 0,
  Committed = 1,
  Rejected = 2,
};

/// 拒绝/故障的位置与数值。实时侧只复制 POD 字段，不复制字符串。
struct DiagnosticFault
{
  int32_t reason = 0;      // admittance_controller::StopReason
  int32_t status = 0;      // admittance_controller::CheckStatus
  int32_t constraint = 0;  // admittance_controller::ConstraintType
  int32_t joint = -1;
  int32_t component = -1;
  double value = 0.0;
  double limit = 0.0;
  double allowed_lower = 0.0;
  double allowed_upper = 0.0;
  double required_space = 0.0;
  double remaining_space = 0.0;
};

/**
 * @brief 实时侧写、非实时侧读的定长反馈/诊断快照。
 *
 * 四类数值严格分开，不能用同一数组互相替代：
 * - desired_* 是名义参考（不是导纳后的最终命令）；
 * - candidate_* 是本周期算出的导纳/正常候选；
 * - command_* 是最后成功写入的命令；
 * - actual_* 是可信反馈；error_* = actual - reference。
 *
 * offset_* 是“导纳候选 - 名义参考”，只表示候选偏移；是否提交由
 * admittance_candidate_committed / candidate_commit_result 单独标记。
 *
 * 实际加速度没有可靠来源：本结构不保存也不发布它，JSON 中只给
 * `actual_acceleration_available=false`，不会用零冒充测量。
 */
struct GoalFeedbackSnapshot
{
  uint64_t sequence = 0;
  size_t slot = static_cast<size_t>(-1);
  uint64_t goal_id = 0;
  uint64_t execution_generation = 0;
  double trajectory_time = 0.0;
  size_t segment_index = 0;
  size_t joint_count = 0;
  uint8_t goal_phase = 0;
  uint8_t execution_state = 0;
  // 0 = 不处于停止；1 = 正在停止；2 = 故障保持。
  uint8_t stop_phase = 0;
  bool velocity_valid = false;
  bool admittance_offset_valid = false;
  // 目标已结束/停止/故障时的最后一个快照；不受发布限频影响。
  bool final = false;

  // ===== 诊断数据契约：采样身份 =====
  // cycle_sequence 是控制周期序号，control_time_ns 是 update() 收到的 ROS
  // 时间；published_ns/receive_ns 分别由非实时发布侧和日志消费侧填写。
  uint64_t cycle_sequence = 0;
  int64_t control_time_ns = 0;
  // 上一完整 update() 的实际执行耗时与本次配置以来的统计。超周期按
  // update() 耗时超过本次调用收到的 period 计数；用于双臂各自测量，
  // 不参与控制计算。
  uint64_t cycle_compute_ns = 0;
  uint64_t cycle_compute_max_ns = 0;
  uint64_t cycle_overrun_count = 0;
  uint64_t measured_cycle_count = 0;
  uint64_t written_command_sequence = 0;
  uint64_t written_command_hash = 0;
  // Action 目标 UUID；没有目标上下文时保持全零。
  std::array<uint8_t, 16> goal_uuid{};
  // true 表示终态/拒绝事件而非周期采样；事件通道不受 diagnostic_rate_hz
  // 限频，也不与采样三缓冲互相覆盖。
  bool event = false;
  uint8_t event_kind = 0;  // DiagnosticEventKind
  uint8_t outcome = 0;     // GoalOutcome
  // 实时事件队列累计丢弃数；日志器据此判断事件是否完整。
  uint64_t diagnostic_event_drops = 0;

  // 输入可用性：admittance_inputs_evaluated=false 表示本周期未调用 prepare()，
  // 力/变换字段是“未评估”，不能解释为零输入。
  bool fixed_configuration = true;
  bool admittance_enabled = false;
  bool admittance_inputs_evaluated = false;
  bool reference_acceleration_valid = false;
  uint8_t reference_acceleration_source = 0;
  uint8_t velocity_source = 0;

  std::array<double, kMaxFeedbackJoints> desired_position{};
  std::array<double, kMaxFeedbackJoints> desired_velocity{};
  std::array<double, kMaxFeedbackJoints> actual_position{};
  std::array<double, kMaxFeedbackJoints> actual_velocity{};
  std::array<double, kMaxFeedbackJoints> error{};
  std::array<double, kMaxFeedbackJoints> error_velocity{};
  std::array<double, kMaxFeedbackJoints> command_position{};
  std::array<double, kMaxFeedbackJoints> command_velocity{};
  std::array<double, kMaxFeedbackJoints> command_acceleration{};
  std::array<double, kMaxFeedbackJoints> offset_position{};
  std::array<double, kMaxFeedbackJoints> offset_velocity{};
  // 本周期算出的正常/导纳候选。与最终命令分开保存；拒绝的候选也保留，
  // 用于回答“候选算出了什么、最终写了什么、积分是否提交”。
  bool admittance_candidate_valid = false;
  bool admittance_candidate_committed = false;
  uint8_t candidate_commit_result = 0;  // CandidateCommitResult
  std::array<double, kMaxFeedbackJoints> candidate_position{};
  std::array<double, kMaxFeedbackJoints> candidate_velocity{};
  std::array<double, kMaxFeedbackJoints> candidate_acceleration{};

  // 力输入诊断：原始输入在传感器系，补偿后控制输入在 base 系，两者分别
  // 记录，不用补偿后的值反推“原始力”。frame 名称在配置期填充，实时侧只复制。
  bool raw_wrench_valid = false;
  bool compensated_wrench_valid = false;
  std::array<double, 6> raw_wrench{};
  std::array<double, 6> compensated_wrench{};
  std::array<char, 64> raw_wrench_frame{};
  std::array<char, 64> compensated_wrench_frame{};
  // 外部基座变换：required=false 表示控制器本周期不依赖外部变换。
  bool external_transform_required = false;
  bool external_transform_valid = false;
  // 本周期读取的 FT 有效性接口；available=false 表示本周期未执行导纳准备。
  bool ft_freshness_available = false;
  bool ft_freshness_valid = false;
  double ft_valid_value = 0.0;
  double ft_age = -1.0;
  double ft_sequence = -1.0;

  // 本次配置的运行身份。只在配置期写入，实时周期只做定长复制；
  // 磁盘 YAML 修改不会改变这些值，重新 configure 才生成新会话。
  std::array<char, 96> configuration_name{};
  std::array<char, 160> configuration_source{};
  std::array<char, 96> configuration_session{};
  std::array<char, 80> configuration_parameter_digest{};
  std::array<char, 80> configuration_source_digest{};
  std::array<char, 96> configuration_code_version{};

  // 本目标的有效容差快照：默认值来自配置记录，正数 Action 覆盖只影响本目标。
  // available=false 表示本帧没有目标上下文（例如仅保持/停止诊断）。
  bool goal_tolerances_available = false;
  uint16_t path_action_override_count = 0;
  uint16_t goal_action_override_count = 0;
  double action_goal_time_tolerance = 0.0;
  double effective_completion_timeout = 0.0;
  std::array<double, kMaxFeedbackJoints> path_position_tolerance{};
  std::array<double, kMaxFeedbackJoints> goal_position_tolerance{};
  std::array<double, kMaxFeedbackJoints> goal_velocity_tolerance{};
  std::array<double, kMaxFeedbackJoints> following_position_tolerance{};
  std::array<double, kMaxFeedbackJoints> completion_position_tolerance{};
  std::array<double, kMaxFeedbackJoints> completion_velocity_tolerance{};
  // 与上面的值一一对应；存储 ToleranceSource 的数值，发布时转成名称。
  std::array<uint8_t, kMaxFeedbackJoints> path_position_tolerance_source{};
  std::array<uint8_t, kMaxFeedbackJoints> goal_position_tolerance_source{};
  std::array<uint8_t, kMaxFeedbackJoints> goal_velocity_tolerance_source{};
  std::array<uint8_t, kMaxFeedbackJoints> following_position_tolerance_source{};
  std::array<uint8_t, kMaxFeedbackJoints> completion_position_tolerance_source{};
  std::array<uint8_t, kMaxFeedbackJoints> completion_velocity_tolerance_source{};

  // ===== 诊断数据契约：检查、拒绝、停止与原因 =====
  // 0 未检查，1 通过，2 超限，3 输入无效/反馈不可用（与 ExecutionTrace 一致）。
  int32_t path_check = 0;
  int32_t goal_check = 0;
  int32_t following_check = 0;
  int32_t completion_check = 0;
  int32_t worst_joint = -1;
  // 本周期触发检查/拒绝的具体项；与 candidate_rejection 分开，后者只描述
  // “候选已算出但未被接受”的那一类事件。
  DiagnosticFault trigger;
  bool candidate_rejected = false;
  DiagnosticFault candidate_rejection;
  // 停止状态：requested 表示本次激活后已进入过停止流程，confirmed 只来自
  // 多周期反馈确认，unconfirmed 来自“停止阶段失败”的终态。
  bool stop_requested = false;
  bool stop_confirmed = false;
  bool stop_unconfirmed = false;
  int32_t original_reason = 0;  // 任务/主原因
  DiagnosticFault stop_failure;  // 停止阶段附加失败原因

  // 本目标固化的三个参数版本，以及本周期读到的当前版本。三者都相等才能
  // 说明执行期间没有混用新旧配置。
  uint64_t goal_motion_parameter_version = 0;
  uint64_t goal_admittance_parameter_version = 0;
  uint64_t goal_stop_parameter_version = 0;
  uint64_t active_motion_parameter_version = 0;
  uint64_t active_admittance_parameter_version = 0;
  uint64_t active_stop_parameter_version = 0;
};

/**
 * @brief 终态/拒绝事件的定长环形队列，与周期采样三缓冲分开。
 *
 * 周期采样只保留最新一帧；事件必须逐条交付，不能被后续周期覆盖，也不能
 * 因为 diagnostic_rate_hz=0 或限频窗口而被丢弃。队列满时丢弃并计数，
 * 绝不阻塞实时线程。
 */
class FeedbackEventBuffer
{
public:
  static constexpr size_t kCapacity = 16;

  /// 只能在实时生产者停止时调用（configure/activate 清理）。
  void reset()
  {
    write_sequence_.store(0, std::memory_order_release);
    read_sequence_.store(0, std::memory_order_release);
    dropped_.store(0, std::memory_order_release);
  }

  void push(const GoalFeedbackSnapshot & snapshot)
  {
    const uint64_t write = write_sequence_.load(std::memory_order_relaxed);
    const uint64_t read = read_sequence_.load(std::memory_order_acquire);
    if (write - read >= kCapacity)
    {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    entries_[static_cast<size_t>(write % kCapacity)] = snapshot;
    write_sequence_.store(write + 1, std::memory_order_release);
  }

  bool pop(GoalFeedbackSnapshot & snapshot)
  {
    const uint64_t read = read_sequence_.load(std::memory_order_relaxed);
    if (read == write_sequence_.load(std::memory_order_acquire))
    {
      return false;
    }
    snapshot = entries_[static_cast<size_t>(read % kCapacity)];
    read_sequence_.store(read + 1, std::memory_order_release);
    return true;
  }

  uint64_t dropped() const { return dropped_.load(std::memory_order_acquire); }

  /// 尚未被非实时消费者取走的事件数；用于诊断队列是否积压。
  uint64_t pending() const
  {
    return write_sequence_.load(std::memory_order_acquire) -
           read_sequence_.load(std::memory_order_acquire);
  }

private:
  std::array<GoalFeedbackSnapshot, kCapacity> entries_{};
  std::atomic<uint64_t> write_sequence_{0};
  std::atomic<uint64_t> read_sequence_{0};
  std::atomic<uint64_t> dropped_{0};
};

/**
 * @brief 非实时目标接收/接管检查使用的实际状态快照。
 *
 * 实时线程每周期发布一次；非实时线程只读取完整快照，不直接读反馈数组。
 * `velocity_valid=false` 时不能把速度当作零，也不能建立静止起点。
 */
struct TakeoverStateSnapshot
{
  uint64_t sequence = 0;
  size_t joint_count = 0;
  bool position_valid = false;
  bool velocity_valid = false;
  std::array<double, kMaxFeedbackJoints> position{};
  std::array<double, kMaxFeedbackJoints> velocity{};
};

/// Action feedback 的 header.frame_id 阶段标签，也用于诊断 JSON。
/// 标准 FollowJointTrajectory 没有阶段字段，使用 frame_id 不改变消息结构。
const char * feedback_phase_name(
  uint8_t goal_phase, uint8_t execution_state, uint8_t stop_phase);

const char * feedback_stop_phase_name(uint8_t stop_phase);
const char * diagnostic_event_kind_name(uint8_t event_kind);
const char * candidate_commit_result_name(uint8_t result);
const char * constraint_type_name(int32_t constraint);
const char * check_status_name(int32_t status);
const char * goal_outcome_name(uint8_t outcome);

/// 独立诊断 JSON：导纳候选/偏移、最终命令、执行状态、停止阶段、目标编号、
/// 采样与事件身份、检查/拒绝/停止原因、参数版本与输入可用性。
/// 只在非实时线程调用（允许分配）。published_ns 由发布侧填写，0 表示未知。
std::string feedback_status_json(
  const GoalFeedbackSnapshot & snapshot, int64_t published_ns = 0);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__FEEDBACK_SNAPSHOT_HPP_
