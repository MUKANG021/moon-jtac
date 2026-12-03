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

#ifndef MOON_JTAC_CONTROLLER__TEST__PURE_CORE_GOAL_HARNESS_HPP_
#define MOON_JTAC_CONTROLLER__TEST__PURE_CORE_GOAL_HARNESS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "admittance_runtime_test_support.hpp"
#include "moon_jtac_controller/admittance_runtime_adapter.hpp"
#include "moon_jtac_controller/jtac_core.hpp"
#include "moon_jtac_controller/types/cycle_clock.hpp"
#include "moon_jtac_controller/types/jtac_configuration.hpp"
#include "moon_jtac_controller/types/trajectory_request.hpp"

namespace jtac_test
{
/// 纯核心完整目标夹具：无 ROS、无消息、无 action。
///
/// 轨迹在配置后一次性验证；每个控制周期只通过 `JtacCore::update()` 推进。
/// 反馈默认跟随最后一条已写命令（测试宿主策略），可在测试中覆盖。
struct PureCoreGoalOptions
{
  size_t joint_count = 6;
  std::vector<double> start_positions;
  double position_delta = 0.2;
  double duration = 0.5;
  double dt = 0.01;
  bool enable_admittance = false;
  /// 使用与 ROS 控制器测试夹具一致的默认限制/停止/容差参数。
  bool controller_defaults = false;
  /// 在第 N 个周期（从 0 开始）注入取消；SIZE_MAX 表示不取消。
  size_t cancel_cycle = std::numeric_limits<size_t>::max();
  /// 在第 N 个周期注入采样失败；SIZE_MAX 表示不注入。
  size_t fail_sampling_cycle = std::numeric_limits<size_t>::max();
  /// 宿主 FT 视图：读取成功但 raw_valid=false 时六维值仍有限，用于验证
  /// 核心不能只依赖读取成功或数值有限性。
  bool wrench_raw_valid = true;
  std::array<double, 6> wrench_raw{10.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  /// 宿主 FT 元数据标志与实际序列号，用于注入有限但超范围/非有限的序列号。
  bool ft_values_finite = true;
  double ft_sequence = 1.0;
  /// 在第 N 个周期注入一次正常候选写入拒绝（随后同周期停止回退）。
  size_t fail_normal_write_cycle = std::numeric_limits<size_t>::max();
  /// 在第 N 个周期注入一次停止/故障保持写入拒绝（通常与取消同周期）。
  size_t fail_stop_write_cycle = std::numeric_limits<size_t>::max();
  size_t max_cycles = 600;
};

/// 一次命令写入尝试：正常候选/停止/故障保持可能在同一周期各尝试一次。
struct PureCoreWriteAttempt
{
  bool require_normal_tracking = false;
  bool accepted = false;
  size_t joint_count = 0;
  std::array<double, moon_jtac_controller::kMaxFeedbackJoints> positions{};
  std::array<double, moon_jtac_controller::kMaxFeedbackJoints> velocities{};
  std::array<double, moon_jtac_controller::kMaxFeedbackJoints> accelerations{};
};

struct PureCoreCycleRecord
{
  static constexpr size_t kMaxWriteAttempts = 4;
  uint64_t cycle = 0;
  int state = 0;
  int stop_phase = 0;
  uint8_t source = 0;
  bool write_attempted = false;
  bool write_ok = false;
  bool committed = false;
  double committed_after = 0.0;
  bool stop_active = false;
  uint64_t stop_id = 0;
  bool stop_command_complete = false;
  bool stop_confirmed = false;
  bool result_ready = false;
  bool goal_active = false;
  int trace_reason = 0;
  int trace_stop_failure_reason = 0;
  double correction_position0 = 0.0;
  std::vector<double> command_positions;
  std::vector<double> trajectory_time_vector;  // 仅调试；不参与比较
  std::array<PureCoreWriteAttempt, kMaxWriteAttempts> write_attempts{};
  size_t write_attempt_count = 0;
};

struct PureCoreGoalResult
{
  bool setup_ok = false;
  std::string setup_error;
  bool cycle_failed = false;
  std::vector<PureCoreCycleRecord> cycles;
  moon_jtac_controller::GoalOutcome outcome =
    moon_jtac_controller::GoalOutcome::None;
  admittance_controller::StopReason reason =
    admittance_controller::StopReason::None;
  admittance_controller::StopReason stop_failure_reason =
    admittance_controller::StopReason::None;
  bool result_ready = false;
  int admittance_commits = 0;
  int admittance_prepares = 0;
  int sink_calls = 0;
};

/// 委托给真实 AdmittanceRuntimeAdapter，并记录 prepare/commit 次数。
class CountingAdmittanceInput final : public moon_jtac_controller::AdmittanceInput
{
public:
  CountingAdmittanceInput(
    moon_jtac_controller::AdmittanceRuntimeAdapter & inner)
  : inner_(inner) {}

  bool configure(size_t num_joints) override
  {
    return inner_.configure(num_joints);
  }
  void update_parameters() override { inner_.update_parameters(); }
  uint64_t parameter_version() const override
  {
    return inner_.parameter_version();
  }
  const std::string & ft_sensor_name() const override
  {
    return inner_.ft_sensor_name();
  }
  bool reset_for_hold(const std::vector<double> & hold) override
  {
    return inner_.reset_for_hold(hold);
  }
  admittance_controller::StopReason prepare(
    const moon_jtac_controller::AdmittanceCycleInput & input, double dt,
    moon_jtac_controller::AdmittanceCandidateCommand & candidate) override
  {
    ++prepares;
    return inner_.prepare(input, dt, candidate);
  }
  bool commit_candidate() override
  {
    ++commits;
    return inner_.commit_candidate();
  }
  void discard_candidate() override { inner_.discard_candidate(); }
  const admittance_controller::FaultDetail & last_fault_detail() const override
  {
    return inner_.last_fault_detail();
  }
  void last_wrench_sample(
    moon_jtac_controller::AdmittanceWrenchSample & sample) const override
  {
    inner_.last_wrench_sample(sample);
  }
  void last_transform(
    moon_jtac_controller::AdmittanceTransformSample & sample) const override
  {
    inner_.last_transform(sample);
  }
  bool read_transform_status(
    moon_jtac_controller::AdmittanceTransformStatus & status) override
  {
    return inner_.read_transform_status(status);
  }
  const std::string & raw_wrench_frame() const override
  {
    return inner_.raw_wrench_frame();
  }
  const std::string & compensated_wrench_frame() const override
  {
    return inner_.compensated_wrench_frame();
  }

  int prepares = 0;
  int commits = 0;

private:
  moon_jtac_controller::AdmittanceRuntimeAdapter & inner_;
};

/// 纯输入源：有效 FT 元数据与恒定原始力，不依赖 ROS。
class HarnessInputSource final : public moon_jtac_controller::CycleInputSource
{
public:
  bool read_joint_feedback(
    moon_jtac_controller::JointFeedbackView & /*view*/) override
  {
    return false;
  }
  bool read_ft_metadata(
    moon_jtac_controller::FtMetadataView & view) override
  {
    view = moon_jtac_controller::FtMetadataView{};
    view.valid_present = true;
    view.age_present = true;
    view.sequence_present = true;
    view.valid = 1.0;
    view.age_seconds = 0.0;
    view.sequence = sequence;
    view.values_finite = values_finite;
    return true;
  }
  bool read_wrench(moon_jtac_controller::WrenchView & view) override
  {
    view = moon_jtac_controller::WrenchView{};
    view.raw = raw;
    view.raw_valid = raw_valid;
    view.compensated = view.raw;
    view.compensated_valid = raw_valid;
    return true;
  }
  bool read_transform(
    moon_jtac_controller::TransformView & /*view*/) override
  {
    return false;
  }

  double sequence = 1.0;
  bool values_finite = true;
  bool raw_valid = true;
  std::array<double, 6> raw{10.0, 0.0, 0.0, 0.0, 0.0, 0.0};
};

inline moon_jtac_controller::JtacConfiguration make_harness_configuration(
  size_t joint_count, bool enable_admittance, bool configured_stop = true,
  std::string * error_out = nullptr, bool controller_defaults = false)
{
  moon_jtac_controller::JtacConfigurationInput input;
  input.joints.clear();
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    input.joints.push_back("joint_" + std::to_string(joint + 1));
  }
  input.command_interfaces = {"position"};
  input.state_interfaces = {"position"};
  input.action_name = "follow_joint_trajectory";
  input.enable_admittance = enable_admittance;
  input.admittance_parameters_external = true;
  input.max_trajectory_points = 100;
  input.max_trajectory_duration = 60.0;
  input.start_position_tolerance = 0.1;
  input.start_velocity_tolerance = 0.1;
  input.goal_start_lateness_tolerance = 0.1;
  input.control_period_min = 0.0;
  input.control_period_max = 0.0;
  input.goal_completion_timeout = 1.0;
  input.stop_settle_duration = 0.1;
  input.stop_timeout = 1.0;
  if (configured_stop)
  {
    input.stop_deceleration.assign(
      joint_count, controller_defaults ? 1.9 : 1.0);
  }
  if (controller_defaults)
  {
    input.position_min.assign(joint_count, -3.0);
    input.position_max.assign(joint_count, 3.0);
    input.max_velocity.assign(joint_count, 1.0);
    input.max_acceleration.assign(joint_count, 2.0);
    input.stop_settle_duration = 0.0;
    input.stop_timeout = 1.0;
    input.stopped_velocity_tolerance.assign(joint_count, 1e-3);
    input.stop_position_tolerance.assign(joint_count, 1e-3);
    input.stop_following_error.assign(joint_count, 0.1);
    input.default_path_position_tolerance = 0.1;
    input.default_goal_position_tolerance = 0.01;
    input.default_goal_velocity_tolerance = 0.01;
    input.following_position_tolerance = 0.1;
    input.completion_position_tolerance = 0.02;
    input.completion_velocity_tolerance = 0.01;
    input.endpoint_velocity_tolerance = 1e-3;
  }
  moon_jtac_controller::JtacConfiguration configuration;
  moon_jtac_controller::ConfigurationError error;
  if (!moon_jtac_controller::build_jtac_configuration(
      input, configuration, error))
  {
    if (error_out != nullptr)
    {
      *error_out = error.field + ": " + error.reason;
    }
    return moon_jtac_controller::JtacConfiguration{};
  }
  return configuration;
}

inline bool build_harness_trajectory(
  moon_jtac_controller::TrajectoryValidator & validator,
  const std::vector<std::string> & joint_names, size_t joint_count,
  const std::vector<double> & start_positions,
  double position_delta, double duration,
  moon_jtac_controller::PreparedTrajectory & prepared,
  moon_jtac_controller::TrajectoryRequest & request)
{
  request = moon_jtac_controller::TrajectoryRequest{};
  request.joint_names = joint_names;
  moon_jtac_controller::TrajectoryPoint first;
  first.time_from_start = moon_jtac_controller::TrajectoryTime{};
  first.positions.assign(joint_count, 0.0);
  for (size_t joint = 0; joint < std::min(start_positions.size(), joint_count); ++joint)
  {
    first.positions[joint] = start_positions[joint];
  }
  first.velocities.assign(joint_count, 0.0);
  first.positions_provided = true;
  first.velocities_provided = true;
  moon_jtac_controller::TrajectoryPoint last = first;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    last.positions[joint] = first.positions[joint] + position_delta;
  }
  const int64_t duration_ns =
    static_cast<int64_t>(std::llround(duration * 1e9));
  moon_jtac_controller::make_trajectory_time_from_nanoseconds(
    duration_ns, moon_jtac_controller::TrajectoryTimeKind::Duration,
    last.time_from_start);
  request.points.push_back(first);
  request.points.push_back(last);

  moon_jtac_controller::JointLimits limits;
  limits.min_position.assign(joint_count, -10.0);
  limits.max_position.assign(joint_count, 10.0);
  limits.max_velocity.assign(joint_count, 10.0);
  limits.max_acceleration.assign(joint_count, 100.0);
  moon_jtac_controller::TrajectoryValidationError error;
  return validator.validate(request, joint_names, limits, prepared, error);
}

class PureCoreGoalRunner
{
public:
  explicit PureCoreGoalRunner(const PureCoreGoalOptions & options)
  : options_(options)
  {
  }

  bool setup()
  {
    input_source_.sequence = options_.ft_sequence;
    input_source_.values_finite = options_.ft_values_finite;
    input_source_.raw_valid = options_.wrench_raw_valid;
    input_source_.raw = options_.wrench_raw;
    std::string configuration_error;
    const auto configuration = make_harness_configuration(
      options_.joint_count, options_.enable_admittance, true,
      &configuration_error, options_.controller_defaults);
    if (options_.enable_admittance)
    {
      kinematics_ = std::make_unique<SimpleKinematics>();
      auto parameters = make_admittance_parameters(0.0);
      // 非 1 的滤波系数：确保完整目标实际经过硬件的滤波状态。
      parameters.wrench.filter_coefficient = 0.5;
      adapter_ = std::make_unique<moon_jtac_controller::AdmittanceRuntimeAdapter>(
        parameters, *kinematics_, "ft_link");
      auto counting = std::make_unique<CountingAdmittanceInput>(*adapter_);
      counting_ptr_ = counting.get();
      core_.set_admittance_input(std::move(counting));
    }
    const auto configure_result = core_.configure(configuration);
    if (!configure_result.ok())
    {
      setup_error_ =
        "configure failed: " + configuration_error + " " + configure_result.detail;
      return false;
    }

    std::vector<double> start(options_.joint_count, 0.0);
    if (options_.start_positions.size() == options_.joint_count)
    {
      start = options_.start_positions;
    }
    std::vector<double> zero(options_.joint_count, 0.0);
    feedback_ = moon_jtac_controller::JointFeedbackSample{};
    feedback_.positions = start;
    feedback_.velocities = zero;
    feedback_.positions_available = true;
    feedback_.positions_finite = true;
    feedback_.velocities_available = true;
    feedback_.velocities_finite = true;
    feedback_.has_receive_time = true;
    feedback_.receive_time_ns = 0;
    feedback_.freshness = moon_jtac_controller::FreshnessEvidence::Hardware;
    if (!core_.activate(feedback_).ok())
    {
      setup_error_ = "activate failed";
      return false;
    }

    moon_jtac_controller::TrajectoryRequest request;
    if (!build_harness_trajectory(
        core_.validator_, core_.joint_names_, options_.joint_count, start,
        options_.position_delta, options_.duration, prepared_, request))
    {
      setup_error_ = "trajectory validation failed";
      return false;
    }

    moon_jtac_controller::GoalContext context;
    context.goal_id = 1;
    context.execution_generation = 1;
    context.trajectory_slot = 1;
    context.phase = moon_jtac_controller::GoalPhase::Pending;
    context.prepared_execution_state = static_cast<int32_t>(
      admittance_controller::ExecutionState::Hold);
    context.start_position = start;
    context.start_velocity = zero;
    context.trajectory = prepared_;
    core_.capture_parameter_versions(context);
    moon_jtac_controller::TrajectoryValidationError tolerance_error;
    if (!moon_jtac_controller::build_tolerance_snapshot(
        request, core_.joint_names_, core_.tolerance_defaults_,
        core_.continuous_joints_, context.tolerances, tolerance_error))
    {
      setup_error_ = "tolerance snapshot failed";
      return false;
    }
    slot_ = core_.goal_ledger_.admit(context);
    if (slot_ == moon_jtac_controller::GoalLedger::kInvalidSlot ||
      !core_.goal_ledger_.publish_pending(slot_, 1))
    {
      setup_error_ = "goal admit/publish failed";
      return false;
    }
    pending_goal_ = moon_jtac_controller::PendingGoal{slot_, 1, 1, 1};
    cancel_ = moon_jtac_controller::PendingCancel{slot_, 1, 1, 2};
    return true;
  }

  /// 推进一个控制周期；`collect=false` 时不做测试记录，用于分配/耗时测量。
  moon_jtac_controller::CycleStatus step(bool collect = true)
  {
    moon_jtac_controller::CycleClock clock;
    clock.dt_seconds = options_.dt;
    clock.cycle_index = cycle_index_ + 1;
    clock.scheduled_now_ns = static_cast<int64_t>(
      std::llround(cycle_index_ * options_.dt * 1e9));
    clock.monotonic_receive_ns = clock.scheduled_now_ns;

    cycle_write_attempt_count_ = 0;
    normal_write_rejected_this_cycle_ = false;
    stop_write_rejected_this_cycle_ = false;

    moon_jtac_controller::CycleInput input;
    input.joint_feedback = &feedback_;
    input.pending_goal = consume_pending_ ? nullptr : &pending_goal_;
    input.pending_cancel =
      (cycle_index_ == options_.cancel_cycle) ? &cancel_ : nullptr;
    input.input_source = &input_source_;
    moon_jtac_controller::ExecutionTrace trace;
    input.trace = &trace;
    sampling_hook_ = moon_jtac_controller::CycleSamplingHook{
      [](void * user, const moon_jtac_controller::PreparedTrajectory & trajectory,
        double time, size_t & segment_index, bool & at_trajectory_end) {
        auto * runner = static_cast<PureCoreGoalRunner *>(user);
        if (runner->cycle_index_ == runner->options_.fail_sampling_cycle)
        {
          runner->core_.reference_acceleration_valid_ = false;
          return false;
        }
        return runner->core_.sample_reference(
          trajectory, time, segment_index, at_trajectory_end);
      },
      this};
    input.sampling_hook = sampling_hook_;
    input.write_hook = moon_jtac_controller::CycleWriteHook{
      [](void * user, const std::vector<double> & positions,
        const std::vector<double> & velocities,
        const std::vector<double> & accelerations, double dt,
        bool require_normal_tracking,
        admittance_controller::FaultDetail & detail) {
        auto * runner = static_cast<PureCoreGoalRunner *>(user);
        bool reject = false;
        if (
          require_normal_tracking &&
          runner->cycle_index_ == runner->options_.fail_normal_write_cycle &&
          !runner->normal_write_rejected_this_cycle_)
        {
          reject = true;
          runner->normal_write_rejected_this_cycle_ = true;
        }
        if (
          !require_normal_tracking &&
          runner->cycle_index_ == runner->options_.fail_stop_write_cycle &&
          !runner->stop_write_rejected_this_cycle_)
        {
          reject = true;
          runner->stop_write_rejected_this_cycle_ = true;
        }
        runner->sink_.reject_next = reject;
        const bool accepted = runner->core_.write_via_sink(
          dt, require_normal_tracking, runner->sink_, detail);
        runner->sink_.reject_next = false;
        if (
          runner->cycle_write_attempt_count_ <
          PureCoreCycleRecord::kMaxWriteAttempts)
        {
          auto & attempt =
            runner->cycle_write_attempts_[runner->cycle_write_attempt_count_++];
          attempt.require_normal_tracking = require_normal_tracking;
          attempt.accepted = accepted;
          attempt.joint_count = std::min(
            positions.size(), moon_jtac_controller::kMaxFeedbackJoints);
          std::copy_n(
            positions.begin(), attempt.joint_count, attempt.positions.begin());
          std::copy_n(
            velocities.begin(), attempt.joint_count,
            attempt.velocities.begin());
          std::copy_n(
            accelerations.begin(), attempt.joint_count,
            attempt.accelerations.begin());
        }
        return accepted;
      },
      this};
    // 默认不注册反馈/事件回调：核心必须自行生成周期反馈、最终快照和候选
    // 拒绝事件，纯核心入口不依赖宿主才能产生完整结果。

    const moon_jtac_controller::CycleStatus status =
      core_.update(clock, input, sink_);
    if (core_.current_goal_slot_ != moon_jtac_controller::GoalLedger::kInvalidSlot)
    {
      consume_pending_ = true;
    }
    ++cycle_index_;

    if (collect)
    {
      PureCoreCycleRecord record;
      record.cycle = clock.cycle_index;
      record.state = static_cast<int>(core_.state_machine_.state());
      record.stop_phase = static_cast<int>(core_.state_machine_.phase());
      record.source = trace.output_source;
      record.write_attempted = trace.write_attempted;
      record.write_ok = trace.write_ok;
      record.committed = trace.committed;
      record.committed_after = trace.committed_after;
      record.stop_active = core_.stop_runtime_.active;
      record.stop_id = core_.stop_runtime_.stop_id;
      record.stop_command_complete = core_.stop_runtime_.command_complete;
      record.stop_confirmed = core_.stop_runtime_.confirmed;
      record.result_ready = core_.has_pending_results();
      record.goal_active = core_.goal_ledger_.has_active_goal();
      record.trace_reason = trace.reason;
      record.trace_stop_failure_reason = trace.stop_failure_reason;
      record.correction_position0 = trace.correction_position0;
      record.command_positions = core_.last_commanded_.position;
      record.write_attempt_count = cycle_write_attempt_count_;
      for (size_t i = 0; i < cycle_write_attempt_count_; ++i)
      {
        record.write_attempts[i] = cycle_write_attempts_[i];
      }
      records_.push_back(record);
    }

    feedback_.positions = core_.last_commanded_.position;
    feedback_.velocities = core_.last_commanded_.velocity;
    feedback_.positions_available =
      feedback_.positions.size() == options_.joint_count;
    feedback_.velocities_available =
      feedback_.velocities.size() == options_.joint_count;
    feedback_.positions_finite = feedback_.positions_available;
    feedback_.velocities_finite = feedback_.velocities_available;
    return status;
  }

  bool finished() const
  {
    return core_.has_pending_results() && !core_.goal_ledger_.has_active_goal();
  }

  PureCoreGoalResult result() const
  {
    PureCoreGoalResult result;
    result.setup_ok = setup_error_.empty();
    result.setup_error = setup_error_;
    result.cycles = records_;
    result.result_ready = core_.has_pending_results();
    result.admittance_commits = counting_ptr_ ? counting_ptr_->commits : 0;
    result.admittance_prepares = counting_ptr_ ? counting_ptr_->prepares : 0;
    result.sink_calls = sink_.calls;
    if (slot_ != moon_jtac_controller::GoalLedger::kInvalidSlot)
    {
      const auto * context = core_.goal_ledger_.context(slot_);
      if (context != nullptr)
      {
        result.outcome = context->outcome;
        result.reason = context->original_reason;
        result.stop_failure_reason = context->stop_failure_reason;
      }
    }
    return result;
  }

  /// 在上一目标结果已决定后，从当前实际状态启动一个新目标（恢复验证）。
  bool start_next_goal()
  {
    if (!finished())
    {
      return false;
    }
    ++goal_count_;
    std::vector<double> start = core_.feedback_;
    std::vector<double> start_velocity = core_.actual_velocities_;
    moon_jtac_controller::TrajectoryRequest request;
    if (!build_harness_trajectory(
        core_.validator_, core_.joint_names_, options_.joint_count, start,
        options_.position_delta, options_.duration, prepared_, request))
    {
      setup_error_ = "second trajectory validation failed";
      return false;
    }
    moon_jtac_controller::GoalContext context;
    context.goal_id = goal_count_;
    context.execution_generation = goal_count_;
    context.trajectory_slot = goal_count_;
    context.phase = moon_jtac_controller::GoalPhase::Pending;
    context.prepared_execution_state = static_cast<int32_t>(
      admittance_controller::ExecutionState::Hold);
    context.start_position = start;
    context.start_velocity = start_velocity;
    context.trajectory = prepared_;
    core_.capture_parameter_versions(context);
    moon_jtac_controller::TrajectoryValidationError tolerance_error;
    if (!moon_jtac_controller::build_tolerance_snapshot(
        request, core_.joint_names_, core_.tolerance_defaults_,
        core_.continuous_joints_, context.tolerances, tolerance_error))
    {
      setup_error_ = "second tolerance snapshot failed";
      return false;
    }
    const uint64_t sequence = 2 * goal_count_ - 1;
    slot_ = core_.goal_ledger_.admit(context);
    if (slot_ == moon_jtac_controller::GoalLedger::kInvalidSlot ||
      !core_.goal_ledger_.publish_pending(slot_, sequence))
    {
      setup_error_ = "second goal admit/publish failed";
      return false;
    }
    pending_goal_ = moon_jtac_controller::PendingGoal{
      slot_, goal_count_, goal_count_, sequence};
    cancel_ = moon_jtac_controller::PendingCancel{
      slot_, goal_count_, goal_count_, sequence + 1};
    consume_pending_ = false;
    return true;
  }

  const std::string & setup_error() const { return setup_error_; }
  moon_jtac_controller::JtacCore & core() { return core_; }
  const std::vector<PureCoreCycleRecord> & records() const
  {
    return records_;
  }

private:
  struct CountingSink final : public moon_jtac_controller::CommandSink
  {
    moon_jtac_controller::WriteResult write(
      const admittance_controller::JointCommandView &) noexcept override
    {
      ++calls;
      moon_jtac_controller::WriteResult result;
      if (reject_next)
      {
        reject_next = false;
        result.outcome = moon_jtac_controller::WriteOutcome::Rejected;
        return result;
      }
      result.outcome = moon_jtac_controller::WriteOutcome::Accepted;
      return result;
    }
    int calls = 0;
    bool reject_next = false;
  };

  PureCoreGoalOptions options_;
  std::unique_ptr<SimpleKinematics> kinematics_;
  std::unique_ptr<moon_jtac_controller::AdmittanceRuntimeAdapter> adapter_;
  CountingAdmittanceInput * counting_ptr_ = nullptr;
  moon_jtac_controller::JtacCore core_;
  HarnessInputSource input_source_;
  CountingSink sink_;
  moon_jtac_controller::JointFeedbackSample feedback_;
  moon_jtac_controller::PreparedTrajectory prepared_;
  moon_jtac_controller::PendingGoal pending_goal_;
  moon_jtac_controller::PendingCancel cancel_;
  moon_jtac_controller::CycleSamplingHook sampling_hook_{};
  std::array<PureCoreWriteAttempt, PureCoreCycleRecord::kMaxWriteAttempts>
  cycle_write_attempts_{};
  size_t cycle_write_attempt_count_ = 0;
  bool normal_write_rejected_this_cycle_ = false;
  bool stop_write_rejected_this_cycle_ = false;
  std::vector<PureCoreCycleRecord> records_;
  size_t slot_ = moon_jtac_controller::GoalLedger::kInvalidSlot;
  uint64_t cycle_index_ = 0;
  uint64_t goal_count_ = 1;
  bool consume_pending_ = false;
  std::string setup_error_;
};

}  // namespace jtac_test

#endif  // MOON_JTAC_CONTROLLER__TEST__PURE_CORE_GOAL_HARNESS_HPP_
