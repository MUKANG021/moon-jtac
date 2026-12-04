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

#include "moon_jtac_controller/jtac_core.hpp"

#include <algorithm>
#include <cstring>

#include "admittance_controller/brake_feasibility.hpp"
#include <cmath>
#include <limits>
#include <new>

namespace moon_jtac_controller
{
namespace
{
bool finite_all(const std::vector<double> & values)
{
  return std::all_of(
    values.begin(), values.end(), [](double value) {
      return std::isfinite(value);
    });
}

int check_status_code(admittance_controller::CheckStatus status)
{
  switch (status)
  {
    case admittance_controller::CheckStatus::Pass:
      return 1;
    case admittance_controller::CheckStatus::ConstraintViolation:
      return 2;
    default:
      return 3;
  }
}

admittance_controller::StopReason status_reason(
  admittance_controller::CheckStatus status,
  admittance_controller::StopReason violation_reason)
{
  if (status == admittance_controller::CheckStatus::InputError)
  {
    return admittance_controller::StopReason::InvalidInput;
  }
  if (status == admittance_controller::CheckStatus::NotReady)
  {
    return admittance_controller::StopReason::ToleranceUnavailable;
  }
  return violation_reason;
}

void apply_check_result(
  const ToleranceCheckResult & result,
  admittance_controller::StopReason reason,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  detail.reason = status_reason(result.status, reason);
  detail.status = result.status;
  detail.joint = result.joint;
  detail.value = result.error;
  detail.limit = result.limit;
  detail.constraint = result.component;
}

void fill_trace_check(const ToleranceCheckResult & result, ExecutionTrace & trace)
{
  trace.check_joint = result.joint;
  trace.check_component = static_cast<int32_t>(result.component);
  trace.check_value = result.error;
  trace.check_limit = result.limit;
}

bool resolve_stop_array(
  const std::vector<double> & source, std::vector<double> & target,
  size_t joint_count, double fallback, bool strictly_positive)
{
  if (source.empty())
  {
    target.assign(joint_count, fallback);
    return true;
  }
  if (source.size() != joint_count)
  {
    return false;
  }
  for (const double value : source)
  {
    if (
      !std::isfinite(value) ||
      (strictly_positive ? value <= 0.0 : value < 0.0))
    {
      return false;
    }
  }
  target = source;
  return true;
}

bool resolve_position_bounds(
  const std::vector<double> & position_min,
  const std::vector<double> & position_max, size_t joint_count,
  std::vector<double> & lower, std::vector<double> & upper)
{
  lower.assign(joint_count, -1e12);
  upper.assign(joint_count, 1e12);
  if (position_min.empty() && position_max.empty())
  {
    return true;
  }
  if (position_min.size() != joint_count || position_max.size() != joint_count)
  {
    return false;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    if (
      !std::isfinite(position_min[joint]) ||
      !std::isfinite(position_max[joint]) ||
      position_min[joint] > position_max[joint])
    {
      return false;
    }
    lower[joint] = position_min[joint];
    upper[joint] = position_max[joint];
  }
  return true;
}

void assign_stop_generator_failure(
  admittance_controller::StopGeneratorResult result,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  switch (result)
  {
    case admittance_controller::StopGeneratorResult::NotConfigured:
    case admittance_controller::StopGeneratorResult::HistoryUnavailable:
      detail.reason = admittance_controller::StopReason::StopNotAvailable;
      detail.status = admittance_controller::CheckStatus::NotReady;
      break;
    case admittance_controller::StopGeneratorResult::TargetOutOfBounds:
      detail.reason = admittance_controller::StopReason::BrakeInfeasible;
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      detail.constraint = admittance_controller::ConstraintType::CommandPosition;
      break;
    case admittance_controller::StopGeneratorResult::InvalidInput:
      detail.reason = admittance_controller::StopReason::NumericalFailure;
      detail.status = admittance_controller::CheckStatus::InputError;
      break;
    case admittance_controller::StopGeneratorResult::Ok:
    default:
      detail.reason = admittance_controller::StopReason::None;
      detail.status = admittance_controller::CheckStatus::Pass;
      break;
  }
}

bool ft_sequence_representable(double sequence, uint64_t & sequence_number)
{
  // 转换前检查实际有限性和可表示范围，不能只信任宿主的 values_finite 标志。
  // 上界必须是严格小于 2^64：double(UINT64_MAX) 会舍入成 2^64，把它当作
  // 含等号的上界仍会让 static_cast<uint64_t>(2^64) 触发未定义行为。
  constexpr double kExclusiveUpper = 18446744073709551616.0;  // 2^64
  if (
    !std::isfinite(sequence) || sequence < 0.0 ||
    sequence >= kExclusiveUpper)
  {
    return false;
  }
  sequence_number = static_cast<uint64_t>(sequence);
  return true;
}
}  // namespace

void JtacCore::set_admittance_input(std::unique_ptr<AdmittanceInput> input)
{
  admittance_input_ = std::move(input);
}

bool JtacCore::configured() const
{
  return lifecycle_state_.load(std::memory_order_acquire) !=
         static_cast<uint8_t>(CoreLifecycleState::Unconfigured);
}

bool JtacCore::active() const
{
  return lifecycle_state_.load(std::memory_order_acquire) ==
         static_cast<uint8_t>(CoreLifecycleState::Active);
}

CoreLifecycleState JtacCore::lifecycle_state() const
{
  return static_cast<CoreLifecycleState>(
    lifecycle_state_.load(std::memory_order_acquire));
}

bool JtacCore::all_finite(const std::vector<double> & values) const
{
  return finite_all(values);
}

bool JtacCore::array_matches_joint_count(const std::vector<double> & values) const
{
  return values.empty() || values.size() == joint_names_.size();
}

CoreOperationResult JtacCore::configure(const JtacConfiguration & configuration)
{
  CoreOperationResult result;
  if (has_pending_results())
  {
    result.status = CoreOperationStatus::ResultsPending;
    result.detail =
      "unsent goal results must be delivered before reconfiguration";
    return result;
  }
  if (active())
  {
    result.status = CoreOperationStatus::WrongState;
    result.detail = "configure while active requires deactivate/cleanup first";
    return result;
  }
  // 直接构造 JtacConfiguration 的调用者与参数构建器走同一份最终校验；
  // 结构体注释不能限制外部修改字段。
  ConfigurationError configuration_error;
  if (!validate_jtac_configuration(configuration, configuration_error))
  {
    result.status = CoreOperationStatus::InvalidConfiguration;
    result.detail = configuration_error.field.empty()
      ? configuration_error.reason
      : configuration_error.field + ": " + configuration_error.reason;
    reset_configuration_after_failure();
    return result;
  }
  const size_t joint_count = configuration.joints.size();

  // 重新配置从明确的未配置状态开始，避免上一次配置的半成品状态被沿用。
  lifecycle_state_.store(
    static_cast<uint8_t>(CoreLifecycleState::Unconfigured),
    std::memory_order_release);
  try
  {
    configuration_ = configuration;
    joint_names_ = configuration_.joints;
    const size_t joint_count = joint_names_.size();

    limits_.min_position = configuration_.joint_limits.position_min;
    limits_.max_position = configuration_.joint_limits.position_max;
    limits_.max_velocity = configuration_.joint_limits.max_velocity;
    limits_.max_acceleration = configuration_.joint_limits.max_acceleration;
    limits_.max_points = configuration_.joint_limits.max_points;
    limits_.max_duration = configuration_.joint_limits.max_duration;
    limits_.endpoint_velocity_tolerance =
      configuration_.joint_limits.endpoint_velocity_tolerance;

    start_position_tolerance_ = configuration_.timing.start_position_tolerance;
    start_velocity_tolerance_ = configuration_.timing.start_velocity_tolerance;
    goal_start_lateness_tolerance_ =
      configuration_.timing.goal_start_lateness_tolerance;
    control_period_min_ = configuration_.timing.control_period_min;
    control_period_max_ = configuration_.timing.control_period_max;
    goal_completion_timeout_ = configuration_.timing.goal_completion_timeout;
    tolerance_defaults_ = configuration_.tolerance_defaults;
    continuous_joints_ = build_continuous_joints(configuration_);
    fixed_configuration_ = configuration_.fixed_configuration;
    command_limits_ = build_command_limits(configuration_);

    ft_freshness_max_age_ = configuration_.ft.freshness_max_age;
    force_exit_enabled_ = configuration_.ft.force_exit_enabled;
    force_exit_max_force_ = configuration_.ft.force_exit_max_force;
    force_exit_max_torque_ = configuration_.ft.force_exit_max_torque;

    if (!apply_stop_configuration(configuration_))
    {
      result.status = CoreOperationStatus::StopConfigureFailed;
      result.detail = "stop configuration is invalid or cannot be applied";
      reset_configuration_after_failure();
      return result;
    }

    admittance_enabled_ = configuration_.enable_admittance;
    if (admittance_enabled_)
    {
      if (admittance_input_ == nullptr)
      {
        result.status = CoreOperationStatus::AdmittanceUnavailable;
        result.detail = "admittance enabled but no AdmittanceInput was injected";
        reset_configuration_after_failure();
        return result;
      }
      if (!admittance_input_->configure(joint_count))
      {
        result.status = CoreOperationStatus::AdmittanceConfigureFailed;
        result.detail = "AdmittanceInput::configure failed";
        reset_configuration_after_failure();
        return result;
      }
      admittance_input_->update_parameters();
      const auto admittance_joints = static_cast<Eigen::Index>(joint_count);
      admittance_cycle_input_.current_joint_positions =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_cycle_input_.reference_joint_positions =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_cycle_input_.reference_joint_velocities =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_cycle_input_.reference_joint_accelerations =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_candidate_command_.positions =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_candidate_command_.velocities =
        Eigen::VectorXd::Zero(admittance_joints);
      admittance_candidate_command_.accelerations =
        Eigen::VectorXd::Zero(admittance_joints);
      raw_wrench_frame_ = admittance_input_->raw_wrench_frame();
      compensated_wrench_frame_ = admittance_input_->compensated_wrench_frame();
      admittance_parameter_version_.store(
        admittance_input_->parameter_version(), std::memory_order_release);
    }
    else
    {
      raw_wrench_frame_.clear();
      compensated_wrench_frame_.clear();
      admittance_parameter_version_.store(0, std::memory_order_release);
    }

    allocate_buffers(joint_count);
    reset_configured_runtime();
    // 与旧配置路径一致：配置期整体替换运动/停止参数，版本前移一次。
    parameter_version_.fetch_add(1, std::memory_order_acq_rel);
    stop_parameter_version_.fetch_add(1, std::memory_order_acq_rel);
    lifecycle_state_.store(
      static_cast<uint8_t>(CoreLifecycleState::Configured),
      std::memory_order_release);
  }
  catch (const std::bad_alloc &)
  {
    result.status = CoreOperationStatus::CannotAllocate;
    result.detail = "out of memory while allocating core buffers";
    reset_configuration_after_failure();
  }
  return result;
}

void JtacCore::reset_configuration_after_failure()
{
  // “旧名称、空缓冲”不能混存：失败后统一回到明确的未配置状态。
  lifecycle_state_.store(
    static_cast<uint8_t>(CoreLifecycleState::Unconfigured),
    std::memory_order_release);
  configuration_ = JtacConfiguration{};
  joint_names_.clear();
  admittance_enabled_ = false;
  admittance_parameter_version_.store(0, std::memory_order_release);
  raw_wrench_frame_.clear();
  compensated_wrench_frame_.clear();
  reset_allocated_buffers();
}

bool JtacCore::apply_stop_configuration(const JtacConfiguration & configuration)
{
  const size_t joint_count = joint_names_.size();
  if (configuration.stop.configured && configuration.stop.deceleration.empty())
  {
    return false;
  }
  std::vector<double> deceleration;
  std::vector<double> velocity_tolerance;
  std::vector<double> position_tolerance;
  std::vector<double> following_error;
  std::vector<double> position_margin;
  std::vector<double> lower;
  std::vector<double> upper;
  if (
    !resolve_stop_array(
      configuration.stop.deceleration, deceleration, joint_count, 0.0,
      configuration.stop.configured) ||
    !resolve_stop_array(
      configuration.stop.stopped_velocity_tolerance, velocity_tolerance,
      joint_count, 1e-3, false) ||
    !resolve_stop_array(
      configuration.stop.position_tolerance, position_tolerance, joint_count,
      1e-3, false) ||
    !resolve_stop_array(
      configuration.stop.following_error, following_error, joint_count, 0.1,
      false) ||
    !resolve_stop_array(
      configuration.stop.position_margin, position_margin, joint_count, 0.0,
      false) ||
    !resolve_position_bounds(
      configuration.joint_limits.position_min,
      configuration.joint_limits.position_max, joint_count, lower, upper))
  {
    return false;
  }
  if (
    !std::isfinite(configuration.stop.settle_duration) ||
    configuration.stop.settle_duration < 0.0 ||
    !std::isfinite(configuration.stop.timeout) ||
    configuration.stop.timeout <= 0.0)
  {
    return false;
  }
  if (!stop_generator_.configure(joint_count))
  {
    return false;
  }
  stop_deceleration_ = std::move(deceleration);
  stop_velocity_tolerance_ = std::move(velocity_tolerance);
  stop_position_tolerance_ = std::move(position_tolerance);
  stop_following_error_ = std::move(following_error);
  stop_position_margin_ = std::move(position_margin);
  stop_lower_ = std::move(lower);
  stop_upper_ = std::move(upper);
  stop_settle_duration_ = configuration.stop.settle_duration;
  stop_timeout_ = configuration.stop.timeout;
  stop_configured_ = configuration.stop.configured;
  reset_stop_runtime();
  return true;
}

void JtacCore::allocate_buffers(size_t joint_count)
{
  initial_positions_.assign(joint_count, 0.0);
  initial_velocities_.assign(joint_count, 0.0);
  feedback_.assign(joint_count, 0.0);
  hold_positions_.assign(joint_count, 0.0);
  command_positions_.assign(joint_count, 0.0);
  command_velocities_.assign(joint_count, 0.0);
  command_accelerations_.assign(joint_count, 0.0);
  last_commanded_.position.assign(joint_count, 0.0);
  last_commanded_.velocity.assign(joint_count, 0.0);
  last_commanded_.acceleration.assign(joint_count, 0.0);
  last_commanded_.position_available = true;
  last_commanded_.velocity_available = true;
  last_commanded_.acceleration_available = true;
  admittance_candidate_.position.assign(joint_count, 0.0);
  admittance_candidate_.velocity.assign(joint_count, 0.0);
  admittance_candidate_.acceleration.assign(joint_count, 0.0);
  admittance_candidate_.position_available = true;
  admittance_candidate_.velocity_available = true;
  admittance_candidate_.acceleration_available = true;
  zero_velocity_.assign(joint_count, 0.0);
  zero_acceleration_.assign(joint_count, 0.0);
  last_written_positions_.assign(joint_count, 0.0);
  endpoint_positions_.assign(joint_count, 0.0);
  endpoint_velocities_.assign(joint_count, 0.0);
  previous_feedback_.assign(joint_count, 0.0);
  feedback_velocity_estimate_.assign(joint_count, 0.0);
  actual_velocities_.assign(joint_count, 0.0);
  position_error_buffer_.assign(joint_count, 0.0);
  velocity_error_buffer_.assign(joint_count, 0.0);
  reference_positions_.assign(joint_count, 0.0);
  reference_velocities_.assign(joint_count, 0.0);
  reference_accelerations_.assign(joint_count, 0.0);
  stop_target_position_.assign(joint_count, 0.0);
  stop_endpoint_position_.assign(joint_count, 0.0);
  stop_positions_.assign(joint_count, 0.0);
  stop_velocities_.assign(joint_count, 0.0);
  stop_accelerations_.assign(joint_count, 0.0);
  admittance_controller::ensure_command_history_storage(
    command_history_, joint_count);
  admittance_controller::ensure_command_history_storage(
    candidate_history_, joint_count);
}

void JtacCore::reset_allocated_buffers()
{
  initial_positions_.clear();
  initial_velocities_.clear();
  feedback_.clear();
  hold_positions_.clear();
  command_positions_.clear();
  command_velocities_.clear();
  command_accelerations_.clear();
  last_commanded_ = admittance_controller::JointCommand{};
  admittance_candidate_ = admittance_controller::JointCommand{};
  zero_velocity_.clear();
  zero_acceleration_.clear();
  last_written_positions_.clear();
  endpoint_positions_.clear();
  endpoint_velocities_.clear();
  previous_feedback_.clear();
  feedback_velocity_estimate_.clear();
  actual_velocities_.clear();
  position_error_buffer_.clear();
  velocity_error_buffer_.clear();
  reference_positions_.clear();
  reference_velocities_.clear();
  reference_accelerations_.clear();
  command_limits_.clear();
  stop_deceleration_.clear();
  stop_velocity_tolerance_.clear();
  stop_position_tolerance_.clear();
  stop_following_error_.clear();
  stop_position_margin_.clear();
  stop_lower_.clear();
  stop_upper_.clear();
  stop_target_position_.clear();
  stop_endpoint_position_.clear();
  stop_positions_.clear();
  stop_velocities_.clear();
  stop_accelerations_.clear();
  command_history_ = admittance_controller::CommandHistory{};
  candidate_history_ = admittance_controller::CommandHistory{};
  command_baseline_ready_ = false;
  feedback_velocity_valid_ = false;
  difference_velocity_current_valid_ = false;
  velocity_source_ = VelocitySource::Unavailable;
  reference_acceleration_source_ = ReferenceAccelerationSource::None;
  reference_acceleration_valid_ = false;
  admittance_candidate_prepared_ = false;
  wrench_sample_fresh_ = false;
  ft_freshness_valid_ = false;
  ft_freshness_fresh_ = false;
  stop_configured_ = false;
  stop_generator_.reset();
  next_command_sequence_ = 1;
  written_command_sequence_ = 0;
  written_command_hash_ = 0;
  written_command_position0_ = 0.0;
  cycle_exit_state_ = CycleExitState::None;
  state_machine_.reset();
}

void JtacCore::reset_motion_feedback_channels()
{
  // 接管状态与周期反馈只描述当前运动期；按槽位锁存的 final 反馈不属于这里。
  next_takeover_sequence_ = 1;
  takeover_buffer_.reset();
  takeover_stationary_verified_.store(false, std::memory_order_release);
  next_feedback_sequence_ = 1;
  feedback_buffer_.reset();
  diagnostic_events_.reset();
  latest_feedback_snapshot_ = GoalFeedbackSnapshot{};
  last_feedback_sequence_.store(0, std::memory_order_release);
}

void JtacCore::reset_delivery_feedback_channels()
{
  // 只在确认没有未送达结果后调用；这些槽位可能正被发送线程读取。
  for (auto & snapshot : final_feedback_slots_)
  {
    snapshot = GoalFeedbackSnapshot{};
  }
  for (auto & sequence : final_feedback_sequences_)
  {
    sequence.store(0, std::memory_order_release);
  }
  last_published_final_sequence_.fill(0);
}

void JtacCore::reset_motion_runtime()
{
  // 只清理运动期状态。GoalLedger 与 final 反馈槽位保留，供停用后继续发送
  // 尚未确认送达的结果；这里不重置任何结果状态。
  state_machine_.reset();
  current_goal_slot_ = GoalLedger::kInvalidSlot;
  reserved_goal_slot_ = GoalLedger::kInvalidSlot;
  current_trajectory_slot_ = 0;
  last_consumed_request_ = 0;
  next_cancel_sequence_ = 1;
  last_consumed_cancel_ = 0;
  goal_active_.store(false, std::memory_order_release);
  command_baseline_ready_ = false;
  feedback_velocity_valid_ = false;
  difference_velocity_current_valid_ = false;
  velocity_source_ = VelocitySource::Unavailable;
  reference_acceleration_source_ = ReferenceAccelerationSource::None;
  reference_acceleration_valid_ = false;
  admittance_candidate_prepared_ = false;
  wrench_sample_fresh_ = false;
  ft_freshness_valid_ = false;
  ft_freshness_fresh_ = false;
  current_cycle_time_ns_ = 0;
  current_cycle_index_ = 0;
  next_command_sequence_ = 1;
  written_command_sequence_ = 0;
  written_command_hash_ = 0;
  written_command_position0_ = 0.0;
  cycle_exit_state_ = CycleExitState::None;
  feedback_evidence_ = FreshnessEvidence::Unknown;
  feedback_has_sequence_ = false;
  feedback_sequence_ = 0;
  feedback_has_receive_time_ = false;
  feedback_receive_time_ns_ = 0;
  ft_evidence_ = FreshnessEvidence::Unknown;
  ft_has_sequence_ = false;
  ft_sequence_number_ = 0;
  ft_has_receive_time_ = false;
  ft_receive_time_ns_ = 0;
  reset_motion_feedback_channels();
  reset_stop_runtime();
}

void JtacCore::reset_delivery_runtime()
{
  goal_ledger_.reset();
  reset_delivery_feedback_channels();
}

void JtacCore::reset_configured_runtime()
{
  reset_motion_runtime();
  reset_delivery_runtime();
}

bool JtacCore::has_pending_results() const
{
  return goal_ledger_.has_pending_results();
}

size_t JtacCore::pending_result_count() const
{
  return goal_ledger_.pending_result_count();
}


CoreOperationResult JtacCore::activate(const JointFeedbackSample & initial_feedback)
{
  CoreOperationResult result;
  if (lifecycle_state() != CoreLifecycleState::Configured)
  {
    result.status = CoreOperationStatus::WrongState;
    result.detail = "activate requires a configured, inactive core";
    return result;
  }
  if (has_pending_results())
  {
    result.status = CoreOperationStatus::ResultsPending;
    result.detail = "unsent goal results must be delivered before reactivation";
    return result;
  }
  const size_t joint_count = joint_names_.size();
  if (
    !initial_feedback.positions_available ||
    initial_feedback.positions.size() != joint_count ||
    !finite_all(initial_feedback.positions))
  {
    result.status = CoreOperationStatus::InvalidInput;
    result.detail = "initial joint position feedback is unavailable or invalid";
    return result;
  }
  try
  {
    // 激活前账本不应再有未送达结果；清空交付期通道，建立新的运动基准。
    reset_delivery_runtime();
    initial_positions_ = initial_feedback.positions;
    const bool velocity_valid =
      initial_feedback.velocities_available &&
      initial_feedback.velocities.size() == joint_count &&
      finite_all(initial_feedback.velocities);
    initial_velocities_.assign(
      joint_count,
      0.0);
    if (velocity_valid)
    {
      std::copy(
        initial_feedback.velocities.begin(), initial_feedback.velocities.end(),
        initial_velocities_.begin());
    }

    feedback_ = initial_positions_;
    hold_positions_ = initial_positions_;
    command_positions_ = initial_positions_;
    command_velocities_.assign(joint_count, 0.0);
    command_accelerations_.assign(joint_count, 0.0);
    zero_velocity_.assign(joint_count, 0.0);
    zero_acceleration_.assign(joint_count, 0.0);
    last_written_positions_ = initial_positions_;
    last_commanded_.position = initial_positions_;
    last_commanded_.velocity.assign(joint_count, 0.0);
    last_commanded_.acceleration.assign(joint_count, 0.0);
    last_commanded_.position_available = true;
    last_commanded_.velocity_available = true;
    last_commanded_.acceleration_available = true;
    endpoint_positions_ = initial_positions_;
    endpoint_velocities_.assign(joint_count, 0.0);
    previous_feedback_ = initial_positions_;
    feedback_velocity_estimate_.assign(joint_count, 0.0);
    feedback_velocity_valid_ = false;
    difference_velocity_current_valid_ = false;
    if (velocity_valid)
    {
      actual_velocities_ = initial_velocities_;
      velocity_source_ = VelocitySource::Hardware;
    }
    else
    {
      actual_velocities_.assign(joint_count, 0.0);
      velocity_source_ = VelocitySource::Unavailable;
    }
    position_error_buffer_.assign(joint_count, 0.0);
    velocity_error_buffer_.assign(joint_count, 0.0);
    reference_positions_ = initial_positions_;
    reference_velocities_.assign(joint_count, 0.0);
    reference_accelerations_.assign(joint_count, 0.0);
    reference_acceleration_source_ = ReferenceAccelerationSource::None;
    reference_acceleration_valid_ = false;
    admittance_candidate_prepared_ = false;

    admittance_controller::ensure_command_history_storage(
      command_history_, joint_count);
    admittance_controller::ensure_command_history_storage(
      candidate_history_, joint_count);
    admittance_controller::establish_command_history_baseline(
      command_history_, initial_positions_, joint_count, true);
    command_baseline_ready_ = true;

    stop_target_position_.assign(joint_count, 0.0);
    stop_endpoint_position_.assign(joint_count, 0.0);
    stop_positions_ = initial_positions_;
    stop_velocities_.assign(joint_count, 0.0);
    stop_accelerations_.assign(joint_count, 0.0);
    reset_stop_runtime();
    next_command_sequence_ = 1;
    written_command_sequence_ = 0;
    written_command_hash_ = 0;
    written_command_position0_ = 0.0;
    cycle_exit_state_ = CycleExitState::None;

    current_goal_slot_ = GoalLedger::kInvalidSlot;
    current_trajectory_slot_ = 0;
    reserved_goal_slot_ = GoalLedger::kInvalidSlot;
    last_consumed_request_ = 0;
    next_cancel_sequence_ = 1;
    last_consumed_cancel_ = 0;
    next_feedback_sequence_ = 1;
    feedback_buffer_.reset();
    diagnostic_events_.reset();
    goal_active_.store(false, std::memory_order_release);
    ft_freshness_valid_ = false;
    ft_freshness_fresh_ = false;

    state_machine_.reset();
    admittance_controller::TransitionConditions conditions;
    conditions.baseline_ready = true;
    state_machine_.handle(
      admittance_controller::ExecutionEvent::BaselineEstablished, conditions);
    if (state_machine_.state() != admittance_controller::ExecutionState::Hold)
    {
      state_machine_.reset();
      reset_configured_runtime();
      result.status = CoreOperationStatus::ExecutionNotReady;
      result.detail = "state machine did not reach Hold after baseline";
      return result;
    }
    publish_takeover_state();
    lifecycle_state_.store(
      static_cast<uint8_t>(CoreLifecycleState::Active),
      std::memory_order_release);
  }
  catch (const std::bad_alloc &)
  {
    state_machine_.reset();
    reset_configured_runtime();
    result.status = CoreOperationStatus::CannotAllocate;
    result.detail = "out of memory while activating core buffers";
  }
  return result;
}

CoreOperationResult JtacCore::deactivate()
{
  CoreOperationResult result;
  if (lifecycle_state() == CoreLifecycleState::Unconfigured)
  {
    // 与现有生命周期契约一致：重复停用不报错。
    return result;
  }
  abort_active_goal();
  // 运动输出与运动期状态立即复位；账本和 final 反馈保留给非实时发送通道。
  reset_motion_runtime();
  lifecycle_state_.store(
    static_cast<uint8_t>(CoreLifecycleState::Configured),
    std::memory_order_release);
  return result;
}

CoreOperationResult JtacCore::cleanup()
{
  CoreOperationResult result;
  abort_active_goal();
  reset_motion_runtime();
  if (has_pending_results())
  {
    // 停用后结果仍由非实时通道发送；这里不能清空账本、final 反馈或配置，
    // 也不能把“清理已返回”解释成结果已经送达。
    lifecycle_state_.store(
      static_cast<uint8_t>(CoreLifecycleState::Configured),
      std::memory_order_release);
    result.status = CoreOperationStatus::ResultsPending;
    result.detail = "goal results are still pending delivery";
    return result;
  }
  reset_delivery_runtime();
  reset_allocated_buffers();
  configuration_ = JtacConfiguration{};
  joint_names_.clear();
  limits_ = JointLimits{};
  command_limits_.clear();
  tolerance_defaults_ = ToleranceDefaults{};
  continuous_joints_.clear();
  start_position_tolerance_ = 0.1;
  start_velocity_tolerance_ = 0.1;
  goal_start_lateness_tolerance_ = 0.1;
  control_period_min_ = 0.0;
  control_period_max_ = 0.0;
  goal_completion_timeout_ = 1.0;
  fixed_configuration_ = true;
  admittance_enabled_ = false;
  raw_wrench_frame_.clear();
  compensated_wrench_frame_.clear();
  force_exit_enabled_ = false;
  force_exit_max_force_.fill(0.0);
  force_exit_max_torque_.fill(0.0);
  ft_freshness_max_age_ = 0.5;
  ft_valid_value_ = 0.0;
  ft_age_value_ = -1.0;
  ft_sequence_value_ = -1.0;
  lifecycle_state_.store(
    static_cast<uint8_t>(CoreLifecycleState::Unconfigured),
    std::memory_order_release);
  return result;
}

CoreOperationResult JtacCore::error()
{
  return cleanup();
}

void JtacCore::abort_active_goal()
{
  const size_t slot = goal_ledger_.active_slot();
  if (slot == GoalLedger::kInvalidSlot)
  {
    return;
  }
  goal_ledger_.mark_waiting_stop_result(slot);
  // 停用/切错不能确认硬件已经停止：终态 Aborted，停止失败单独保存。
  goal_ledger_.finish_with_stop_failure(
    slot, admittance_controller::StopReason::None,
    admittance_controller::StopReason::Deactivated);
  if (current_goal_slot_ == slot)
  {
    current_goal_slot_ = GoalLedger::kInvalidSlot;
  }
  goal_active_.store(false, std::memory_order_release);
}

bool JtacCore::ingest_joint_feedback(
  const JointFeedbackSample & sample, double dt)
{
  // 未配置或缓冲尺寸不一致时不得复制：输入入口不能依赖调用顺序。
  const size_t joint_count = joint_names_.size();
  if (
    lifecycle_state() == CoreLifecycleState::Unconfigured || joint_count == 0 ||
    feedback_.size() != joint_count ||
    previous_feedback_.size() != joint_count ||
    feedback_velocity_estimate_.size() != joint_count ||
    actual_velocities_.size() != joint_count)
  {
    return false;
  }
  if (
    !sample.positions_available || sample.positions.size() != joint_count ||
    !finite_all(sample.positions))
  {
    return false;
  }

  std::copy(
    sample.positions.begin(), sample.positions.end(), feedback_.begin());
  feedback_evidence_ = sample.freshness;
  feedback_has_sequence_ = sample.has_sequence;
  feedback_sequence_ = sample.sequence;
  feedback_has_receive_time_ = sample.has_receive_time;
  feedback_receive_time_ns_ = sample.receive_time_ns;

  // 差分速度：首个周期没有上一帧，估计值不可用，不能用补零冒充已测速度。
  const bool have_history = feedback_velocity_valid_;
  difference_velocity_current_valid_ = false;
  if (
    feedback_.size() != joint_count ||
    previous_feedback_.size() != joint_count ||
    feedback_velocity_estimate_.size() != joint_count || dt <= 0.0)
  {
    feedback_velocity_valid_ = false;
  }
  else
  {
    if (have_history)
    {
      for (size_t joint = 0; joint < joint_count; ++joint)
      {
        feedback_velocity_estimate_[joint] =
          (feedback_[joint] - previous_feedback_[joint]) / dt;
      }
      difference_velocity_current_valid_ = true;
    }
    else
    {
      std::fill(
        feedback_velocity_estimate_.begin(),
        feedback_velocity_estimate_.end(), 0.0);
    }
    std::copy(
      feedback_.begin(), feedback_.end(), previous_feedback_.begin());
    feedback_velocity_valid_ = true;
  }

  // 硬件速度优先；不可用或非有限时退回有效差分估计；否则保持不可用。
  velocity_source_ = VelocitySource::Unavailable;
  if (actual_velocities_.size() != joint_count)
  {
    return true;
  }
  if (
    sample.velocities_available &&
    sample.velocities.size() == joint_count &&
    finite_all(sample.velocities))
  {
    std::copy(
      sample.velocities.begin(), sample.velocities.end(),
      actual_velocities_.begin());
    velocity_source_ = VelocitySource::Hardware;
    return true;
  }
  if (
    difference_velocity_current_valid_ &&
    feedback_velocity_estimate_.size() == joint_count)
  {
    std::copy(
      feedback_velocity_estimate_.begin(),
      feedback_velocity_estimate_.end(), actual_velocities_.begin());
    velocity_source_ = VelocitySource::Difference;
  }
  return true;
}

bool JtacCore::ingest_ft_freshness(
  const FtFreshnessEvidence & sample,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  // 未配置时没有有效的 FT 年龄/参数，不能把默认值当成已配置状态。
  if (lifecycle_state() == CoreLifecycleState::Unconfigured)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  // 与旧实现一致：fresh 表示本周期实际尝试读取 FT 元数据，valid 单独表示
  // 本次元数据是否被接受为有效输入。
  ft_freshness_fresh_ = true;
  ft_freshness_valid_ = false;
  ft_valid_value_ = 0.0;
  ft_age_value_ = -1.0;
  ft_sequence_value_ = -1.0;
  ft_evidence_ = sample.freshness;
  ft_has_sequence_ = sample.has_sequence;
  ft_sequence_number_ = sample.sequence_number;
  ft_has_receive_time_ = sample.has_receive_time;
  ft_receive_time_ns_ = sample.receive_time_ns;

  if (
    !sample.valid_present || !sample.age_present || !sample.sequence_present)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = 0.0;
    detail.limit = ft_freshness_max_age_;
    return false;
  }
  // 宿主提供的标志不能替代实际数值检查：复用输入结构时标志可能是陈旧值。
  const bool actual_values_finite =
    std::isfinite(sample.valid) && std::isfinite(sample.age) &&
    std::isfinite(sample.sequence);
  if (!sample.values_finite || !actual_values_finite)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = sample.valid;
    detail.limit = ft_freshness_max_age_;
    return false;
  }
  ft_valid_value_ = sample.valid;
  ft_age_value_ = sample.age;
  ft_sequence_value_ = sample.sequence;
  // valid 非 1 明确表示硬件已判定无效；未知年龄(-1) 也不能当作已验证有效。
  if (ft_valid_value_ < 0.5)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_valid_value_;
    detail.limit = 1.0;
    return false;
  }
  if (ft_age_value_ < 0.0)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_age_value_;
    detail.limit = ft_freshness_max_age_;
    return false;
  }
  if (ft_age_value_ > ft_freshness_max_age_)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_age_value_;
    detail.limit = ft_freshness_max_age_;
    return false;
  }
  if (ft_sequence_value_ < 0.0)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = ft_sequence_value_;
    detail.limit = 0.0;
    return false;
  }
  ft_freshness_valid_ = true;
  return true;
}

bool JtacCore::check_force_exit(
  const AdmittanceWrenchSample & sample,
  admittance_controller::FaultDetail & detail) const
{
  detail = admittance_controller::FaultDetail{};
  if (!force_exit_enabled_)
  {
    return true;
  }
  // 只比较重力补偿、指数滤波后的 base 系控制输入；没有有效补偿值时不
  // 把原始读数当作控制输入，也不跳过退出条件。
  if (!sample.compensated_valid)
  {
    detail.reason = admittance_controller::StopReason::FtInputInvalid;
    detail.status = admittance_controller::CheckStatus::NotReady;
    detail.value = 0.0;
    detail.limit = 0.0;
    return false;
  }
  for (size_t axis = 0; axis < 3; ++axis)
  {
    const double limit = force_exit_max_force_[axis];
    const double value = std::abs(sample.compensated[axis]);
    if (limit > 0.0 && value > limit)
    {
      detail.reason = admittance_controller::StopReason::ForceLimit;
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      detail.component = static_cast<int>(axis);
      detail.value = value;
      detail.limit = limit;
      return false;
    }
  }
  for (size_t axis = 0; axis < 3; ++axis)
  {
    const double limit = force_exit_max_torque_[axis];
    const double value = std::abs(sample.compensated[3 + axis]);
    if (limit > 0.0 && value > limit)
    {
      detail.reason = admittance_controller::StopReason::ForceLimit;
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      detail.component = static_cast<int>(3 + axis);
      detail.value = value;
      detail.limit = limit;
      return false;
    }
  }
  return true;
}

bool JtacCore::sample_reference(
  const PreparedTrajectory & trajectory, double time,
  size_t & segment_index, bool & at_trajectory_end)
{
  const size_t joint_count = joint_names_.size();
  if (
    reference_positions_.size() != joint_count ||
    reference_velocities_.size() != joint_count ||
    reference_accelerations_.size() != joint_count)
  {
    reference_acceleration_valid_ = false;
    return false;
  }
  const bool sampled = sampler_.sample_into(
    trajectory, time, reference_positions_, reference_velocities_,
    reference_accelerations_, segment_index, at_trajectory_end,
    &reference_acceleration_source_);
  reference_acceleration_valid_ =
    sampled && finite_all(reference_positions_) &&
    finite_all(reference_velocities_) && finite_all(reference_accelerations_);
  return sampled;
}

uint64_t JtacCore::command_hash(
  const admittance_controller::JointCommandView & command)
{
  uint64_t hash = 1469598103934665603ULL;
  const auto mix = [&hash](double value) {
      uint64_t bits = 0;
      static_assert(sizeof(bits) == sizeof(value), "double must be 64-bit");
      std::memcpy(&bits, &value, sizeof(bits));
      hash ^= bits;
      hash *= 1099511628211ULL;
    };
  for (size_t i = 0; i < command.position.size; ++i)
  {
    mix(command.position.data[i]);
  }
  for (size_t i = 0; i < command.velocity.size; ++i)
  {
    mix(command.velocity.data[i]);
  }
  for (size_t i = 0; i < command.acceleration.size; ++i)
  {
    mix(command.acceleration.data[i]);
  }
  return hash;
}

bool JtacCore::prepare_normal_candidate(
  double dt, CycleInputSource & input_source, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  admittance_candidate_prepared_ = false;
  const size_t joint_count = joint_names_.size();
  trace.admittance_enabled = admittance_enabled_;
  trace.admittance_candidate_prepared = false;
  trace.reference_acceleration_valid = reference_acceleration_valid_;
  trace.reference_acceleration_source =
    static_cast<uint8_t>(reference_acceleration_source_);

  if (
    reference_positions_.size() != joint_count ||
    reference_velocities_.size() != joint_count ||
    reference_accelerations_.size() != joint_count ||
    command_positions_.size() != joint_count ||
    command_velocities_.size() != joint_count ||
    command_accelerations_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    return false;
  }
  trace.reference_position0 = reference_positions_[0];
  trace.reference_velocity0 = reference_velocities_[0];
  trace.reference_acceleration0 = reference_accelerations_[0];
  admittance_controller::JointCommandView reference_view;
  reference_view.position = {
    reference_positions_.data(), reference_positions_.size()};
  reference_view.velocity = {
    reference_velocities_.data(), reference_velocities_.size()};
  reference_view.acceleration = {
    reference_accelerations_.data(), reference_accelerations_.size()};
  reference_view.position_available = true;
  reference_view.velocity_available = true;
  reference_view.acceleration_available = true;
  trace.reference_hash = command_hash(reference_view);

  if (!admittance_enabled_ || admittance_input_ == nullptr)
  {
    // 导纳关闭：正常候选直接由名义轨迹生成，后面仍走全部最终检查。
    std::copy(
      reference_positions_.begin(), reference_positions_.end(),
      command_positions_.begin());
    std::copy(
      reference_velocities_.begin(), reference_velocities_.end(),
      command_velocities_.begin());
    std::copy(
      reference_accelerations_.begin(), reference_accelerations_.end(),
      command_accelerations_.begin());
    trace.correction_position0 = 0.0;
    trace.correction_velocity0 = 0.0;
    trace.correction_acceleration0 = 0.0;
    return true;
  }

  // FT 有效性是独立输入：必须在读取六维力之前判断。空 ft_sensor_name()
  // 表示测试注入实现没有硬件 FT，不读取元数据。
  if (!admittance_input_->ft_sensor_name().empty())
  {
    FtMetadataView metadata;
    if (!input_source.read_ft_metadata(metadata))
    {
      detail.reason = admittance_controller::StopReason::FtInputInvalid;
      detail.status = admittance_controller::CheckStatus::NotReady;
      trace.check_joint = -1;
      trace.reason = static_cast<int32_t>(detail.reason);
      return false;
    }
    FtFreshnessEvidence sample;
    sample.valid_present = metadata.valid_present;
    sample.age_present = metadata.age_present;
    sample.sequence_present = metadata.sequence_present;
    sample.valid = metadata.valid;
    sample.age = metadata.age_seconds;
    sample.sequence = metadata.sequence;
    sample.values_finite = metadata.values_finite;
    sample.freshness = (
      metadata.valid_present && metadata.age_present &&
      metadata.sequence_present) ?
      FreshnessEvidence::Hardware : FreshnessEvidence::Unknown;
    sample.has_sequence =
      metadata.sequence_present && metadata.values_finite;
    if (sample.has_sequence)
    {
      uint64_t sequence_number = 0;
      if (ft_sequence_representable(metadata.sequence, sequence_number))
      {
        sample.sequence_number = sequence_number;
      }
      else
      {
        // 非有限值或超出 uint64 范围：不能先做转换。按“数值不可用”交给
        // ingest_ft_freshness 的既有拒绝分支，诊断与数值非有限时一致。
        sample.has_sequence = false;
        sample.values_finite = false;
      }
    }
    if (!ingest_ft_freshness(sample, detail))
    {
      trace.check_joint = -1;
      trace.check_component = detail.component;
      trace.check_value = detail.value;
      trace.check_limit = detail.limit;
      trace.reason = static_cast<int32_t>(detail.reason);
      return false;
    }
  }

  if (
    !reference_acceleration_valid_ || feedback_.size() != joint_count ||
    admittance_candidate_.position.size() != joint_count ||
    admittance_candidate_.velocity.size() != joint_count ||
    admittance_candidate_.acceleration.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.check_joint = -1;
    trace.check_component = -1;
    trace.check_value = 0.0;
    trace.check_limit = 0.0;
    admittance_input_->discard_candidate();
    return false;
  }

  WrenchView wrench;
  if (!admittance_input_->ft_sensor_name().empty())
  {
    if (!input_source.read_wrench(wrench))
    {
      detail.reason = admittance_controller::StopReason::InvalidInput;
      detail.status = admittance_controller::CheckStatus::InputError;
      admittance_input_->discard_candidate();
      return false;
    }
    // 读取成功不能证明数据可用：raw_valid 是宿主的独立有效性证据，六个
    // 分量也必须实际有限。有限但 raw_valid=false 的视图可能是无效、陈旧或
    // 占位数据，不能进入导纳计算。空 ft_sensor_name() 表示测试注入实现没有
    // 硬件 FT，不读取六维力，这是保留的明确例外。
    size_t invalid_component = 0;
    bool wrench_valid = wrench.raw_valid;
    for (size_t i = 0; wrench_valid && i < wrench.raw.size(); ++i)
    {
      if (!std::isfinite(wrench.raw[i]))
      {
        invalid_component = i;
        wrench_valid = false;
      }
    }
    if (!wrench_valid)
    {
      detail.reason = admittance_controller::StopReason::InvalidInput;
      detail.status = admittance_controller::CheckStatus::InputError;
      if (wrench.raw_valid)
      {
        detail.component = static_cast<int>(invalid_component);
        detail.value = wrench.raw[invalid_component];
      }
      trace.check_joint = -1;
      trace.check_component = detail.component;
      trace.check_value = detail.value;
      trace.check_limit = detail.limit;
      trace.reason = static_cast<int32_t>(detail.reason);
      admittance_input_->discard_candidate();
      return false;
    }
  }

  admittance_cycle_input_.external_transform_required = false;
  admittance_cycle_input_.external_transform_valid = false;
  admittance_cycle_input_.external_world_transform.setIdentity();
  AdmittanceTransformStatus transform_status;
  if (
    admittance_input_->read_transform_status(transform_status) &&
    transform_status.required)
  {
    // 外部变换的“是否超时”只在这里决定：缓冲层只交付样本和年龄。
    const bool fresh =
      transform_status.available &&
      std::isfinite(transform_status.age_seconds) &&
      std::isfinite(transform_status.timeout_seconds) &&
      transform_status.timeout_seconds > 0.0 &&
      transform_status.age_seconds <= transform_status.timeout_seconds;
    if (!fresh)
    {
      detail.reason = admittance_controller::StopReason::KinematicsFailure;
      detail.status = admittance_controller::CheckStatus::NotReady;
      trace.check_joint = -1;
      trace.check_component = detail.component;
      trace.check_value = detail.value;
      trace.check_limit = detail.limit;
      trace.reason = static_cast<int32_t>(detail.reason);
      // 与旧路径一致：本周期读到了原始力，但没有补偿力或有效变换。
      wrench_sample_ = AdmittanceWrenchSample{};
      for (size_t i = 0; i < 6; ++i)
      {
        wrench_sample_.raw[i] = wrench.raw[i];
      }
      wrench_sample_.raw_valid = true;
      transform_sample_ = AdmittanceTransformSample{};
      transform_sample_.required = true;
      transform_sample_.valid = false;
      wrench_sample_fresh_ = true;
      admittance_input_->discard_candidate();
      return false;
    }
    admittance_cycle_input_.external_transform_required = true;
    admittance_cycle_input_.external_transform_valid = true;
    admittance_cycle_input_.external_world_transform =
      transform_status.transform;
  }

  const auto admittance_joints = static_cast<Eigen::Index>(joint_count);
  admittance_cycle_input_.current_joint_positions =
    Eigen::Map<const Eigen::VectorXd>(
      feedback_.data(), admittance_joints);
  admittance_cycle_input_.reference_joint_positions =
    Eigen::Map<const Eigen::VectorXd>(
      reference_positions_.data(), admittance_joints);
  admittance_cycle_input_.reference_joint_velocities =
    Eigen::Map<const Eigen::VectorXd>(
      reference_velocities_.data(), admittance_joints);
  admittance_cycle_input_.reference_joint_accelerations =
    Eigen::Map<const Eigen::VectorXd>(
      reference_accelerations_.data(), admittance_joints);
  for (size_t i = 0; i < 6; ++i)
  {
    admittance_cycle_input_.measured_wrench[static_cast<Eigen::Index>(i)] =
      wrench.raw[i];
  }

  auto reason = admittance_input_->prepare(
    admittance_cycle_input_, dt, admittance_candidate_command_);
  if (reason == admittance_controller::StopReason::None)
  {
    const auto & command = admittance_candidate_command_;
    if (
      command.positions.size() != admittance_joints ||
      command.velocities.size() != admittance_joints ||
      command.accelerations.size() != admittance_joints)
    {
      admittance_input_->discard_candidate();
      reason = admittance_controller::StopReason::InvalidInput;
    }
    else
    {
      for (size_t i = 0; i < joint_count; ++i)
      {
        const auto idx = static_cast<Eigen::Index>(i);
        admittance_candidate_.position[i] = command.positions[idx];
        admittance_candidate_.velocity[i] = command.velocities[idx];
        admittance_candidate_.acceleration[i] = command.accelerations[idx];
      }
      admittance_candidate_.position_available = true;
      admittance_candidate_.velocity_available = true;
      admittance_candidate_.acceleration_available = true;
    }
  }
  // 本周期确实调用了真实导纳规则：保存原始/补偿后输入和变换状态。
  admittance_input_->last_wrench_sample(wrench_sample_);
  admittance_input_->last_transform(transform_sample_);
  wrench_sample_fresh_ = true;
  if (
    reason == admittance_controller::StopReason::None &&
    !check_force_exit(wrench_sample_, detail))
  {
    trace.check_joint = detail.joint;
    trace.check_component = detail.component;
    trace.check_value = detail.value;
    trace.check_limit = detail.limit;
    trace.reason = static_cast<int32_t>(detail.reason);
    admittance_input_->discard_candidate();
    return false;
  }
  if (reason != admittance_controller::StopReason::None)
  {
    detail = admittance_input_->last_fault_detail();
    if (detail.reason == admittance_controller::StopReason::None)
    {
      detail.reason = reason;
      detail.status = admittance_controller::check_status_for_reason(reason);
    }
    trace.check_joint = detail.joint;
    trace.check_component = detail.component;
    trace.check_value = detail.value;
    trace.check_limit = detail.limit;
    admittance_input_->discard_candidate();
    return false;
  }

  std::copy(
    admittance_candidate_.position.begin(), admittance_candidate_.position.end(),
    command_positions_.begin());
  std::copy(
    admittance_candidate_.velocity.begin(), admittance_candidate_.velocity.end(),
    command_velocities_.begin());
  std::copy(
    admittance_candidate_.acceleration.begin(),
    admittance_candidate_.acceleration.end(), command_accelerations_.begin());

  trace.correction_position0 =
    command_positions_[0] - reference_positions_[0];
  trace.correction_velocity0 =
    command_velocities_[0] - reference_velocities_[0];
  trace.correction_acceleration0 =
    command_accelerations_[0] - reference_accelerations_[0];
  admittance_candidate_prepared_ = true;
  trace.admittance_candidate_prepared = true;
  return true;
}

bool JtacCore::prepare_endpoint_candidate(
  double dt, CycleInputSource & input_source, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  admittance_candidate_prepared_ = false;
  const size_t joint_count = joint_names_.size();
  if (
    endpoint_positions_.size() != joint_count ||
    endpoint_velocities_.size() != joint_count ||
    reference_positions_.size() != joint_count ||
    reference_velocities_.size() != joint_count ||
    reference_accelerations_.size() != joint_count ||
    !finite_all(endpoint_positions_))
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    return false;
  }

  // 不调用 TrajectorySampler：tau 已到 T，名义终点固定，绝不外推。
  // 速度/加速度显式为零并标明来源，避免把“没有采样”伪装成参考导数为零。
  std::copy(
    endpoint_positions_.begin(), endpoint_positions_.end(),
    reference_positions_.begin());
  std::fill(
    reference_velocities_.begin(), reference_velocities_.end(), 0.0);
  std::fill(
    reference_accelerations_.begin(), reference_accelerations_.end(), 0.0);
  reference_acceleration_source_ =
    ReferenceAccelerationSource::HoldConstant;
  reference_acceleration_valid_ = true;
  trace.sampled = false;
  trace.admittance_enabled = admittance_enabled_;
  return prepare_normal_candidate(dt, input_source, trace, detail);
}

bool JtacCore::check_path_tolerance(
  const GoalContext & context, const std::vector<double> & reference_position,
  const std::vector<double> & reference_velocity, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    context.tolerances.path.size() != joint_count ||
    reference_position.size() != joint_count ||
    reference_velocity.size() != joint_count ||
    feedback_.size() != joint_count ||
    position_error_buffer_.size() != joint_count ||
    velocity_error_buffer_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.path_check = 3;
    return false;
  }
  if (!any_tolerance_enabled(context.tolerances.path))
  {
    trace.path_check = 0;
    return true;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    position_error_buffer_[joint] = joint_error(
      feedback_[joint] - reference_position[joint],
      context.tolerances.path[joint].continuous);
    velocity_error_buffer_[joint] =
      actual_velocities_.size() == joint_count ?
      actual_velocities_[joint] - reference_velocity[joint] : 0.0;
  }
  trace.path_error0 = position_error_buffer_[0];
  const bool velocity_available =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count;
  const auto result = check_tolerances(
    context.tolerances.path, position_error_buffer_,
    velocity_available ? &velocity_error_buffer_ : nullptr,
    admittance_controller::ConstraintType::PathPosition,
    admittance_controller::ConstraintType::PathVelocity);
  trace.path_check = check_status_code(result.status);
  if (result.status == admittance_controller::CheckStatus::Pass)
  {
    return true;
  }
  apply_check_result(
    result, admittance_controller::StopReason::PathToleranceViolation, detail);
  fill_trace_check(result, trace);
  return false;
}

bool JtacCore::check_following_protection(
  const GoalContext & context, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    context.tolerances.following.size() != joint_count ||
    last_written_positions_.size() != joint_count ||
    feedback_.size() != joint_count ||
    position_error_buffer_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.following_check = 3;
    return false;
  }
  if (!any_tolerance_enabled(context.tolerances.following))
  {
    trace.following_check = 0;
    return true;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    position_error_buffer_[joint] = joint_error(
      feedback_[joint] - last_written_positions_[joint],
      context.tolerances.following[joint].continuous);
  }
  trace.following_error0 = position_error_buffer_[0];
  const auto result = check_tolerances(
    context.tolerances.following, position_error_buffer_, nullptr,
    admittance_controller::ConstraintType::FollowingPosition,
    admittance_controller::ConstraintType::None);
  trace.following_check = check_status_code(result.status);
  if (result.status == admittance_controller::CheckStatus::Pass)
  {
    return true;
  }
  apply_check_result(
    result, admittance_controller::StopReason::FollowingError, detail);
  fill_trace_check(result, trace);
  return false;
}

bool JtacCore::standard_goal_satisfied(
  const GoalContext & context, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    context.tolerances.goal.size() != joint_count ||
    endpoint_positions_.size() != joint_count ||
    endpoint_velocities_.size() != joint_count ||
    feedback_.size() != joint_count ||
    position_error_buffer_.size() != joint_count ||
    velocity_error_buffer_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.goal_check = 3;
    return false;
  }
  if (!any_tolerance_enabled(context.tolerances.goal))
  {
    trace.goal_check = 0;
    return true;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    position_error_buffer_[joint] = joint_error(
      feedback_[joint] - endpoint_positions_[joint],
      context.tolerances.goal[joint].continuous);
    velocity_error_buffer_[joint] =
      actual_velocities_.size() == joint_count ?
      actual_velocities_[joint] - endpoint_velocities_[joint] : 0.0;
  }
  trace.goal_position_error = 0.0;
  trace.goal_velocity_error = 0.0;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    trace.goal_position_error =
      std::max(trace.goal_position_error, std::abs(position_error_buffer_[joint]));
    trace.goal_velocity_error = std::max(
      trace.goal_velocity_error,
      actual_velocities_.size() == joint_count ?
      std::abs(velocity_error_buffer_[joint]) : 0.0);
  }
  const bool velocity_available =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count;
  const auto result = check_tolerances(
    context.tolerances.goal, position_error_buffer_,
    velocity_available ? &velocity_error_buffer_ : nullptr,
    admittance_controller::ConstraintType::GoalPosition,
    admittance_controller::ConstraintType::GoalVelocity);
  trace.goal_check = check_status_code(result.status);
  if (result.status == admittance_controller::CheckStatus::Pass)
  {
    return true;
  }
  apply_check_result(
    result, admittance_controller::StopReason::GoalToleranceViolation, detail);
  fill_trace_check(result, trace);
  trace.goal_worst_joint = result.joint;
  return false;
}

bool JtacCore::completion_conditions_satisfied(
  const GoalContext & context, ExecutionTrace & trace,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    context.tolerances.completion.size() != joint_count ||
    endpoint_positions_.size() != joint_count ||
    last_written_positions_.size() != joint_count ||
    position_error_buffer_.size() != joint_count ||
    velocity_error_buffer_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    trace.completion_check = 3;
    return false;
  }
  if (!any_tolerance_enabled(context.tolerances.completion))
  {
    trace.completion_check = 0;
    return true;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    position_error_buffer_[joint] = joint_error(
      last_written_positions_[joint] - endpoint_positions_[joint],
      context.tolerances.completion[joint].continuous);
    velocity_error_buffer_[joint] =
      actual_velocities_.size() == joint_count ?
      actual_velocities_[joint] : 0.0;
  }
  const bool velocity_available =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count;
  const auto result = check_tolerances(
    context.tolerances.completion, position_error_buffer_,
    velocity_available ? &velocity_error_buffer_ : nullptr,
    admittance_controller::ConstraintType::CompletionCommandPosition,
    admittance_controller::ConstraintType::CompletionVelocity);
  trace.completion_check = check_status_code(result.status);
  if (result.status == admittance_controller::CheckStatus::Pass)
  {
    return true;
  }
  apply_check_result(
    result, admittance_controller::StopReason::CompletionConditionNotSatisfied,
    detail);
  fill_trace_check(result, trace);
  return false;
}

bool JtacCore::control_period_valid(double dt) const
{
  // dt 是唯一用于导纳积分、命令差分和超时推进的时间；ROS 时间戳不参与积分。
  if (!std::isfinite(dt) || dt <= 0.0)
  {
    return false;
  }
  if (control_period_min_ > 0.0 && dt < control_period_min_)
  {
    return false;
  }
  if (control_period_max_ > 0.0 && dt > control_period_max_)
  {
    return false;
  }
  return true;
}

CycleStatus JtacCore::begin_cycle(
  int64_t time_ns, double dt, ExecutionTrace & trace)
{
  // 实际控制周期 dt 只用于导纳积分、命令差分、轨迹时间推进和超时计时。
  // ROS 时间只用于外部启动时刻判定，绝不参与积分；这里保存一份仅用于
  // 诊断的采样时间戳，随快照交给非实时侧。
  current_cycle_time_ns_ = time_ns;
  // 力/变换诊断只在本周期真正调用导纳规则时有效；停止、保持和故障周期
  // 不沿用上一周期的值。
  wrench_sample_fresh_ = false;
  ft_freshness_fresh_ = false;
  trace.dt = dt;
  trace.execution_state = static_cast<int32_t>(state_machine_.state());
  // 即使本周期在读取反馈前就失败，也让诊断记录带上当前目标身份。
  if (const auto * active = goal_ledger_.context(current_goal_slot_); active != nullptr)
  {
    trace.have_goal = true;
    trace.goal_id = active->goal_id;
    trace.execution_generation = active->execution_generation;
    trace.trajectory_slot = active->trajectory_slot;
    trace.goal_phase = static_cast<int32_t>(active->phase);
    trace.committed_before = active->trajectory_time;
    trace.committed_after = active->trajectory_time;
    trace.frozen = active->trajectory_frozen;
    trace.wait_elapsed = active->wait_elapsed;
  }

  if (!control_period_valid(dt))
  {
    // 第五步异常周期策略：本周期不推进任何时间，也不带着旧轨迹继续。
    // 非有限/非正周期与越界周期都走这里，避免负时间积分和静默跳段。
    trace.kind = TraceKind::PeriodAnomaly;
    trace.reason = static_cast<int32_t>(
      admittance_controller::StopReason::PeriodAnomaly);
    return CycleStatus::InvalidPeriod;
  }
  return CycleStatus::Ok;
}

CycleStatus JtacCore::ingest_cycle_feedback(
  const JointFeedbackSample & feedback, double dt, ExecutionTrace & trace)
{
  if (!ingest_joint_feedback(feedback, dt))
  {
    // 位置反馈失效时不能继续等到“超时”：明确结束为停止未确认，
    // 不尝试用不可信反馈生成新的停止命令。
    trace.kind = TraceKind::Anomaly;
    trace.reason = static_cast<int32_t>(
      admittance_controller::StopReason::FeedbackStale);
    trace.stop_failure_reason = static_cast<int32_t>(
      admittance_controller::StopReason::StopNotAvailable);
    if (current_goal_slot_ != GoalLedger::kInvalidSlot)
    {
      admittance_controller::FaultDetail detail;
      detail.reason = admittance_controller::StopReason::FeedbackStale;
      detail.status = admittance_controller::CheckStatus::NotReady;
      finish_goal_with_stop_failure(
        admittance_controller::StopReason::FeedbackStale,
        admittance_controller::StopReason::StopNotAvailable, detail);
    }
    return CycleStatus::FeedbackUnavailable;
  }
  trace.velocity_source = static_cast<uint8_t>(velocity_source_);
  if (actual_velocities_.size() == joint_names_.size())
  {
    trace.actual_velocity0 = actual_velocities_[0];
  }
  return CycleStatus::Ok;
}

void JtacCore::process_pending_requests(
  const PendingGoal * pending, const PendingCancel * cancel,
  bool exit_requested, double now_seconds, ExecutionTrace & trace)
{
  // 每周期发布一份完整接管状态；目标接收/接管检查只读该快照，
  // 不在非实时回调中直接读写实时数组。
  publish_takeover_state();

  auto state = state_machine_.state();
  if (state == admittance_controller::ExecutionState::Uninitialized)
  {
    hold_positions_ = feedback_;
    admittance_controller::TransitionConditions conditions;
    conditions.baseline_ready = true;
    state_machine_.handle(
      admittance_controller::ExecutionEvent::BaselineEstablished, conditions);
    state = state_machine_.state();
  }

  // 周期边界消费已准备目标。取消请求携带目标身份，必须同时匹配槽位和代次。
  const GoalContext * pending_trace_context = nullptr;
  // 停止并退出开始后，已经在队列中的待接管目标也不能再启动。
  if (
    exit_requested &&
    pending != nullptr && pending->request_sequence != 0 &&
    pending->request_sequence != last_consumed_request_)
  {
    const auto * pending_context = goal_ledger_.context(pending->slot);
    if (
      pending_context != nullptr &&
      goal_ledger_.pending_request_matches(
        pending->slot, pending->goal_id, pending->execution_generation,
        pending->request_sequence))
    {
      goal_ledger_.finish(
        pending->slot, GoalOutcome::Aborted,
        admittance_controller::StopReason::Deactivated);
      goal_active_.store(false);
    }
    last_consumed_request_ = pending->request_sequence;
  }
  bool cancel_available =
    cancel != nullptr && cancel->request_sequence != 0 &&
    cancel->request_sequence != last_consumed_cancel_;
  if (
    pending != nullptr && pending->request_sequence != 0 &&
    pending->request_sequence != last_consumed_request_)
  {
    const auto * pending_context = goal_ledger_.context(pending->slot);
    const bool identity_ok =
      pending_context != nullptr &&
      goal_ledger_.pending_request_matches(
        pending->slot, pending->goal_id, pending->execution_generation,
        pending->request_sequence);
    if (!identity_ok)
    {
      // 陈旧 pending 请求：只消费，不影响槽位当前目标，也不启动。
      last_consumed_request_ = pending->request_sequence;
    }
    else
    {
      pending_trace_context = pending_context;
      bool consume = true;
      bool can_start =
        state == admittance_controller::ExecutionState::Hold &&
        goal_ledger_.is_active(pending->slot);
      admittance_controller::StopReason start_reject_reason =
        admittance_controller::StopReason::StartRejected;

      if (!can_start)
      {
        // 控制器已不在 Hold、槽位失效或目标已结束：立即终结，不无限等待。
        consume = true;
      }
      else if (
        cancel_available && cancel->slot == pending->slot &&
        cancel->goal_id == pending->goal_id &&
        cancel->execution_generation == pending->execution_generation)
      {
        // 尚未启动的目标可以直接取消，不进入执行状态，也不生成运动。
        consume = true;
        can_start = false;
        last_consumed_cancel_ = cancel->request_sequence;
        cancel_available = false;
        goal_ledger_.finish(
          pending->slot, GoalOutcome::Cancelled,
          admittance_controller::StopReason::Cancel);
        trace.kind = TraceKind::Cancel;
        trace.reason = static_cast<int32_t>(
          admittance_controller::StopReason::Cancel);
      }
      else if (pending_context->start_time_ns != 0)
      {
        const double start_s =
          static_cast<double>(pending_context->start_time_ns) / 1e9;
        if (now_seconds + 1e-9 < start_s)
        {
          // 未来时间戳：继续保持，不消费请求。ROS 时间回退时同样继续等待，
          // 不会因时钟跳变产生负的等待时间或错误启动。
          consume = false;
        }
        else if (now_seconds > start_s + goal_start_lateness_tolerance_)
        {
          // 已过期：第一版拒绝，不截去前半段执行。使用标准时间戳语义。
          consume = true;
          can_start = false;
          start_reject_reason =
            admittance_controller::StopReason::OldHeaderTimestamp;
          trace.kind = TraceKind::Abort;
          trace.reason = static_cast<int32_t>(
            admittance_controller::StopReason::OldHeaderTimestamp);
        }
      }

      if (consume && can_start)
      {
        // 接管时复核反馈、保持基准、故障状态/三个参数版本与起点连续性。
        const auto start_check = start_snapshot_matches(*pending_context);
        if (start_check != admittance_controller::StopReason::None)
        {
          can_start = false;
          start_reject_reason = start_check;
        }
        // 新目标开始时按恢复规则建立一致的参考与积分基准：名义参考=保持点，
        // 导纳修正与滤波记忆清零。只写预分配状态，不分配内存。
        if (can_start && admittance_input_ != nullptr)
        {
          can_start = admittance_input_->reset_for_hold(
            pending_context->start_position);
          if (!can_start)
          {
            start_reject_reason =
              admittance_controller::StopReason::ExecutionNotReady;
          }
        }
      }

      if (consume)
      {
        last_consumed_request_ = pending->request_sequence;
        if (can_start && goal_ledger_.start(pending->slot))
        {
          // 新目标从干净的停止诊断状态开始：上一个目标的 stop_confirmed/
          // stop_id 不能延续到本目标，否则新目标的采样会被误报为已确认停止。
          reset_stop_runtime();
          // 命令历史基准与接管时的实际状态对齐：位置取准备/保持点，速度取
          // 已校验的接管速度。这样首段候选的差分加速度不会把“真实起始速度”
          // 误当成从零速度跳变。
          admittance_controller::establish_command_history_baseline(
            command_history_, pending_context->start_position,
            joint_names_.size(), true);
          if (
            pending_context->start_velocity.size() == joint_names_.size() &&
            finite_all(pending_context->start_velocity))
          {
            std::copy(
              pending_context->start_velocity.begin(),
              pending_context->start_velocity.end(),
              command_history_.velocity.begin());
            command_history_.velocity_valid = true;
          }
          current_goal_slot_ = pending->slot;
          current_trajectory_slot_ = pending_context->trajectory_slot;
          admittance_controller::TransitionConditions conditions;
          conditions.reference_synced = true;
          conditions.blocking_fault = false;
          state_machine_.handle(
            admittance_controller::ExecutionEvent::StartRequested, conditions);
          state = state_machine_.state();
          trace.kind = TraceKind::Start;
        }
        else if (goal_ledger_.is_active(pending->slot))
        {
          // 起点复核失败或状态不允许启动：拒绝，不在实时线程重新规划。
          goal_ledger_.finish(
            pending->slot, GoalOutcome::Aborted, start_reject_reason);
          trace.have_goal = true;
          trace.goal_id = pending_context->goal_id;
          trace.execution_generation = pending_context->execution_generation;
          trace.trajectory_slot = pending_context->trajectory_slot;
          trace.kind = TraceKind::Abort;
          trace.reason = static_cast<int32_t>(start_reject_reason);
        }
      }
      if (pending_trace_context != nullptr && goal_ledger_.is_ready(pending->slot) &&
          pending->slot != current_goal_slot_)
      {
        // 取消/过期等在本周期已决定结果：把身份带进诊断记录。
        trace.have_goal = true;
        trace.goal_id = pending_trace_context->goal_id;
        trace.execution_generation = pending_trace_context->execution_generation;
        trace.trajectory_slot = pending_trace_context->trajectory_slot;
        trace.goal_phase = static_cast<int32_t>(pending_trace_context->phase);
        if (trace.kind == TraceKind::Cycle)
        {
          trace.kind = TraceKind::Cancel;
          trace.reason = static_cast<int32_t>(
            admittance_controller::StopReason::Cancel);
        }
      }
    }
  }

  // 本周期诊断身份：优先当前活动目标；等待启动的目标也记录为 Pending。
  GoalContext * goal_context = goal_ledger_.context(current_goal_slot_);
  if (goal_context != nullptr)
  {
    trace.have_goal = true;
    trace.goal_id = goal_context->goal_id;
    trace.execution_generation = goal_context->execution_generation;
    trace.trajectory_slot = goal_context->trajectory_slot;
    trace.goal_phase = static_cast<int32_t>(goal_context->phase);
    trace.committed_before = goal_context->trajectory_time;
    trace.committed_after = goal_context->trajectory_time;
    trace.segment_index = goal_context->segment_index;
    trace.frozen = goal_context->trajectory_frozen;
    trace.wait_elapsed = goal_context->wait_elapsed;
  }
  else if (
    pending_trace_context != nullptr && pending != nullptr &&
    goal_ledger_.is_active(pending->slot))
  {
    // 等待未来启动时刻的目标还没有成为 current，但仍属于本周期诊断上下文。
    trace.have_goal = true;
    trace.goal_id = pending_trace_context->goal_id;
    trace.execution_generation = pending_trace_context->execution_generation;
    trace.trajectory_slot = pending_trace_context->trajectory_slot;
    trace.goal_phase = static_cast<int32_t>(pending_trace_context->phase);
    trace.committed_before = pending_trace_context->trajectory_time;
    trace.committed_after = pending_trace_context->trajectory_time;
  }
}

CycleStatus JtacCore::update(
  const CycleClock & clock, const CycleInput & input, CommandSink & output)
{
  cycle_exit_state_ = CycleExitState::None;
  if (!configured())
  {
    return CycleStatus::NotConfigured;
  }
  ExecutionTrace local_trace;
  ExecutionTrace & trace = input.trace != nullptr ? *input.trace : local_trace;
  trace.cycle = clock.cycle_index;
  current_cycle_index_ = clock.cycle_index;

  const CycleStatus begin_status =
    begin_cycle(clock.scheduled_now_ns, clock.dt_seconds, trace);
  if (begin_status != CycleStatus::Ok)
  {
    return begin_status;
  }
  if (input.joint_feedback == nullptr || input.input_source == nullptr)
  {
    // 输入适配器是可选的按需读取接口，但周期入口必须有一个有效提供者；
    // 缺少它不能静默降级为“没有 FT 输入”。
    trace.kind = TraceKind::Anomaly;
    trace.reason = static_cast<int32_t>(
      admittance_controller::StopReason::InvalidInput);
    return input.joint_feedback == nullptr ?
           CycleStatus::FeedbackUnavailable : CycleStatus::InvalidBuffers;
  }
  const CycleStatus feedback_status = ingest_cycle_feedback(
    *input.joint_feedback, clock.dt_seconds, trace);
  if (feedback_status != CycleStatus::Ok)
  {
    return feedback_status;
  }

  process_pending_requests(
    input.pending_goal, input.pending_cancel, input.exit_requested,
    static_cast<double>(clock.scheduled_now_ns) / 1e9, trace);
  const bool cancel_available =
    input.pending_cancel != nullptr &&
    input.pending_cancel->request_sequence != 0 &&
    input.pending_cancel->request_sequence != last_consumed_cancel_;
  GoalContext * cycle_context =
    goal_ledger_.context(current_goal_slot_);

  CycleScratch scratch;
  const CycleStatus decision_status = select_cycle_output(
    clock.dt_seconds, cancel_available, input.pending_cancel,
    *input.input_source, trace, scratch, input.sampling_hook);
  if (decision_status != CycleStatus::Ok)
  {
    return decision_status;
  }

  struct SinkWriteContext
  {
    JtacCore * core = nullptr;
    CommandSink * sink = nullptr;
  };
  SinkWriteContext sink_context{this, &output};
  CycleWriteHook write_hook = input.write_hook;
  if (write_hook.write_checked_command == nullptr)
  {
    // 宿主未提供写钩子时，核心用同步命令出口完成同一次检查/写入/提交。
    write_hook = CycleWriteHook{
      [](void * user, const std::vector<double> &, const std::vector<double> &,
        const std::vector<double> &, double dt, bool require_normal_tracking,
        admittance_controller::FaultDetail & detail) {
        auto * context = static_cast<SinkWriteContext *>(user);
        return context->core->write_via_sink(
          dt, require_normal_tracking, *context->sink, detail);
      },
      &sink_context};
  }
  const CycleStatus write_status = execute_write_attempts(
    clock.dt_seconds, trace, scratch, write_hook, input.event_hook);
  if (write_status != CycleStatus::Ok)
  {
    return write_status;
  }

  const CycleCompletion completion =
    complete_cycle(clock.dt_seconds, trace, scratch, input.result_hook);
  cycle_exit_state_ = completion.exit_state;
  if (completion.status != CycleStatus::Ok)
  {
    // 失败返回路径保持原有 trace 字段集合。
    trace.command_sequence = written_command_sequence_;
    trace.command_hash = written_command_hash_;
    trace.command_position0 = written_command_position0_;
    return completion.status;
  }

  trace.execution_state = static_cast<int32_t>(state_machine_.state());
  trace.output_source = static_cast<uint8_t>(scratch.source);
  if (cycle_context != nullptr)
  {
    trace.goal_phase = static_cast<int32_t>(cycle_context->phase);
    trace.frozen = cycle_context->trajectory_frozen;
    trace.wait_elapsed = cycle_context->wait_elapsed;
  }
  trace.command_sequence = written_command_sequence_;
  trace.command_hash = written_command_hash_;
  trace.command_position0 = written_command_position0_;
  trace.command_velocity0 =
    last_commanded_.velocity.size() == joint_names_.size() ?
    last_commanded_.velocity[0] : 0.0;
  trace.command_acceleration0 =
    last_commanded_.acceleration.size() == joint_names_.size() ?
    last_commanded_.acceleration[0] : 0.0;
  return completion.status;
}

EndpointWaitLimit JtacCore::endpoint_wait_limit(const GoalContext & context) const
{
  EndpointWaitLimit limit;
  const double action_limit = context.tolerances.action_goal_time_tolerance;
  const double completion_limit = context.tolerances.completion_timeout;
  if (action_limit > 0.0 && (completion_limit <= 0.0 || action_limit <= completion_limit))
  {
    limit.seconds = action_limit;
    limit.reason =
      admittance_controller::StopReason::GoalTimeToleranceViolation;
  }
  else if (completion_limit > 0.0)
  {
    limit.seconds = completion_limit;
    limit.reason =
      admittance_controller::StopReason::GoalCompletionTimeout;
  }
  return limit;
}

CycleStatus JtacCore::select_cycle_output(
  double dt, bool cancel_available, const PendingCancel * cancel,
  CycleInputSource & input_source, ExecutionTrace & trace,
  CycleScratch & scratch, CycleSamplingHook sampling_hook)
{
  const size_t joint_count = joint_names_.size();
  const ParameterVersions cycle_parameter_versions = current_parameter_versions();
  GoalContext * goal_context = goal_ledger_.context(current_goal_slot_);
  auto state = state_machine_.state();
  scratch = CycleScratch{};

  // 所有退出路径（取消、路径/跟随超限、数值失败、参数变化、正常完成）都必须经过
  // 同一套多周期停止。第一个原因决定任务结果；已经处于 Stopping 时不覆盖它。
  // 停止能力不可用时状态机进入 Fault，结果只能按“停止未确认”结案。
  const auto request_stop = [&](
    GoalOutcome outcome, admittance_controller::StopReason task_reason,
    const admittance_controller::FaultDetail * task_detail, TraceKind kind) {
      admittance_controller::FaultDetail failure_detail;
      if (!start_controlled_stop(outcome, task_reason, task_detail, failure_detail))
      {
        scratch.pending_outcome = GoalOutcome::Aborted;
        scratch.pending_reason = task_reason;
        scratch.pending_stop_failure = true;
        scratch.pending_stop_failure_reason = failure_detail.reason;
        scratch.pending_stop_failure_detail = failure_detail;
        scratch.stop_trace_kind = kind;
        trace.stop_failure_reason = static_cast<int32_t>(failure_detail.reason);
        scratch.stop_requested = true;
        state = state_machine_.state();
        return;
      }
      scratch.stop_requested = true;
      scratch.pending_outcome = outcome;
      scratch.pending_reason = task_reason;
      scratch.stop_trace_kind = kind;
      stop_runtime_.trace_kind = kind;
      state = state_machine_.state();
    };

  // 1) 取消请求按目标身份匹配。旧目标的取消只消费，不影响当前新目标。
  bool cancel_matched_active = false;
  if (cancel_available)
  {
    if (
      goal_context != nullptr && cancel->slot == current_goal_slot_ &&
      cancel->goal_id == goal_context->goal_id &&
      cancel->execution_generation == goal_context->execution_generation)
    {
      cancel_matched_active = true;
    }
    last_consumed_cancel_ = cancel->request_sequence;
    cancel_available = false;
  }

  // 2) 等待监测、冻结与取消/超时。取消请求优先于完成等待超时。
  if (goal_context != nullptr)
  {
    if (state != admittance_controller::ExecutionState::Running)
    {
      goal_context->freeze_trajectory();
      trace.frozen = true;
    }
    if (
      goal_context->phase == GoalPhase::EndpointWait ||
      goal_context->phase == GoalPhase::WaitingStopResult)
    {
      goal_context->advance_wait(dt);
      trace.wait_elapsed = goal_context->wait_elapsed;
    }
    if (cancel_matched_active)
    {
      if (state == admittance_controller::ExecutionState::Running)
      {
        // 取消不是“写一次保持位置”：进入与超限/失败相同的多周期停止闭环，
        // 反馈确认停止前不产生正常取消结果。
        request_stop(
          GoalOutcome::Cancelled, admittance_controller::StopReason::Cancel,
          nullptr, TraceKind::Cancel);
      }
      else if (state == admittance_controller::ExecutionState::Stopping)
      {
        // 已经在停止：第一次停止原因优先，后续取消不覆盖任务结果。
        if (stop_runtime_.outcome == GoalOutcome::None)
        {
          stop_runtime_.outcome = GoalOutcome::Cancelled;
          stop_runtime_.task_reason = admittance_controller::StopReason::Cancel;
        }
      }
    }
  }

  // 3) 参数版本变化：只在没有取消/停止请求时触发新的停止。
  if (!scratch.stop_requested && goal_context != nullptr)
  {
    if (goal_context->trajectory_slot != current_trajectory_slot_)
    {
      trace.kind = TraceKind::Anomaly;
      trace.reason = static_cast<int32_t>(
        admittance_controller::StopReason::ExecutionNotReady);
      return CycleStatus::InternalStateMismatch;
    }
    const ParameterVersions goal_versions{
      goal_context->parameter_version,
      goal_context->admittance_parameter_version,
      goal_context->stop_parameter_version};
    if (
      state == admittance_controller::ExecutionState::Running &&
      goal_context->phase == GoalPhase::Executing &&
      !parameter_versions_match(goal_versions, cycle_parameter_versions))
    {
      // 参数应用只允许发生在目标接收前；执行中出现版本变化说明有路径绕过了
      // 参数边界，必须停止而不是继续混用新旧配置。
      request_stop(
        GoalOutcome::Aborted,
        admittance_controller::StopReason::ParameterChanged, nullptr,
        TraceKind::Abort);
    }
  }

  // 3) 按 ExecutionState 选择唯一来源。
  if (
    !scratch.stop_requested && state == admittance_controller::ExecutionState::Running &&
    goal_context != nullptr && goal_context->phase == GoalPhase::Executing &&
    !goal_context->trajectory_frozen)
  {
    // Running：从同一 tau 采样 q_ref/v_ref/a_ref，再生成正常/导纳候选。
    const double candidate_time = goal_context->candidate_trajectory_time(dt);
    scratch.first_sample = !goal_context->trajectory_started;
    bool at_trajectory_end = false;
    size_t segment_index = 0;
    if (sampling_hook.sample_reference != nullptr)
    {
      // 宿主注入的测试采样入口：与内部采样器语义相同，只写参考缓冲。
      static_cast<void>(sampling_hook.sample_reference(
        sampling_hook.user, goal_context->trajectory, candidate_time,
        segment_index, at_trajectory_end));
    }
    else
    {
      sample_reference(
        goal_context->trajectory, candidate_time, segment_index,
        at_trajectory_end);
    }
    trace.sampled = true;
    trace.nominal_source = 1;
    trace.sampled_time = candidate_time;
    trace.first_sample = scratch.first_sample;
    trace.segment_index = segment_index;
    trace.admittance_enabled = admittance_enabled_;
    trace.reference_acceleration_valid = reference_acceleration_valid_;
    trace.reference_acceleration_source =
      static_cast<uint8_t>(reference_acceleration_source_);
    if (reference_positions_.size() == joint_count)
    {
      trace.reference_position0 = reference_positions_[0];
      trace.reference_velocity0 = reference_velocities_[0];
      trace.reference_acceleration0 = reference_accelerations_[0];
    }

    if (!reference_acceleration_valid_)
    {
      request_stop(
        GoalOutcome::Aborted,
        admittance_controller::StopReason::NumericalFailure, nullptr,
        TraceKind::Abort);
    }
    else
    {
      // 路径容差与实际反馈比较，对象是本周期名义参考，不是导纳后的候选。
      // 跟随保护比较已写命令，两者都在生成正常候选之前检查。
      admittance_controller::FaultDetail path_detail;
      admittance_controller::FaultDetail following_detail;
      const bool path_ok = check_path_tolerance(
        *goal_context, reference_positions_, reference_velocities_, trace,
        path_detail);
      const bool following_ok = check_following_protection(
        *goal_context, trace, following_detail);
      if (!path_ok || !following_ok)
      {
        scratch.detail = path_ok ? following_detail : path_detail;
        request_stop(
          GoalOutcome::Aborted, scratch.detail.reason, &scratch.detail,
          TraceKind::Abort);
        trace.check_joint = scratch.detail.joint;
        trace.check_component = static_cast<int32_t>(scratch.detail.constraint);
        trace.check_value = scratch.detail.value;
        trace.check_limit = scratch.detail.limit;
        trace.reason = static_cast<int32_t>(scratch.detail.reason);
      }
      else if (!prepare_normal_candidate(dt, input_source, trace, scratch.detail))
      {
        request_stop(
          GoalOutcome::Aborted, scratch.detail.reason, &scratch.detail,
          TraceKind::Abort);
      }
      else
      {
        scratch.progress_time = candidate_time;
        scratch.progress_segment = segment_index;
        scratch.source = OutputSource::Trajectory;
        scratch.require_normal_tracking = true;
        scratch.commit_trajectory_progress = true;
        scratch.endpoint_reach = at_trajectory_end;
      }
    }
  }
  else if (
    !scratch.stop_requested && state == admittance_controller::ExecutionState::Running &&
    goal_context != nullptr && goal_context->phase == GoalPhase::EndpointWait &&
    !goal_context->trajectory_frozen)
  {
    // 末端等待：tau 固定在 T，不外推轨迹；名义终点固定，导纳修正仍参与
    // 正常候选和最终检查。名义终点仍继续执行路径容差检查；目标容差与
    // 项目收尾条件分别检查，只有全部满足才请求停止。
    if (
      endpoint_positions_.size() != joint_count ||
      endpoint_velocities_.size() != joint_count ||
      zero_velocity_.size() != joint_count)
    {
      trace.kind = TraceKind::Anomaly;
      trace.reason = static_cast<int32_t>(
        admittance_controller::StopReason::InvalidInput);
      return CycleStatus::InvalidBuffers;
    }
    trace.sampled = false;
    trace.nominal_source = 2;
    trace.sampled_time = goal_context->trajectory_time;
    trace.segment_index = goal_context->segment_index;

    admittance_controller::FaultDetail path_detail;
    admittance_controller::FaultDetail following_detail;
    admittance_controller::FaultDetail goal_detail;
    admittance_controller::FaultDetail completion_detail;
    const bool path_ok = check_path_tolerance(
      *goal_context, endpoint_positions_, zero_velocity_, trace, path_detail);
    bool following_ok = false;
    if (path_ok)
    {
      following_ok = check_following_protection(
        *goal_context, trace, following_detail);
    }

    if (!path_ok || !following_ok)
    {
      scratch.detail = path_ok ? following_detail : path_detail;
      request_stop(
        GoalOutcome::Aborted, scratch.detail.reason, &scratch.detail,
        TraceKind::Abort);
      scratch.pending_detail = scratch.detail;
      scratch.pending_detail_valid = true;
      trace.check_joint = scratch.detail.joint;
      trace.check_component = static_cast<int32_t>(scratch.detail.constraint);
      trace.check_value = scratch.detail.value;
      trace.check_limit = scratch.detail.limit;
      trace.reason = static_cast<int32_t>(scratch.detail.reason);
    }
    else
    {
      const bool goal_ok = standard_goal_satisfied(
        *goal_context, trace, goal_detail);
      const bool completion_ok = completion_conditions_satisfied(
        *goal_context, trace, completion_detail);
      if (goal_ok && completion_ok)
      {
        // 正常完成同样必须经过停止闭环：停止曲线完成且反馈确认后才返回成功。
        request_stop(
          GoalOutcome::Succeeded,
          admittance_controller::StopReason::None, nullptr,
          TraceKind::Complete);
      }
      else
      {
        // 未到位或尚未静止：在允许时限内继续末端控制。目标时间容差与
        // 控制器级完成超时分别记录，不能混成一个计时器。
        const auto wait_limit = endpoint_wait_limit(*goal_context);
        if (
          wait_limit.seconds > 0.0 &&
          goal_context->wait_elapsed > wait_limit.seconds)
        {
          scratch.detail = goal_ok ? completion_detail : goal_detail;
          const auto task_reason = goal_ok
            ? admittance_controller::StopReason::CompletionConditionNotSatisfied
            : wait_limit.reason;
          request_stop(
            GoalOutcome::Aborted, task_reason, &scratch.detail,
            TraceKind::Timeout);
          scratch.pending_detail = scratch.detail;
          scratch.pending_detail_valid = true;
          trace.check_joint = scratch.detail.joint;
          trace.check_component = static_cast<int32_t>(scratch.detail.constraint);
          trace.check_value = scratch.detail.value;
          trace.check_limit = scratch.detail.limit;
          trace.reason = static_cast<int32_t>(task_reason);
        }
        else if (!prepare_endpoint_candidate(dt, input_source, trace, scratch.detail))
        {
          request_stop(
            GoalOutcome::Aborted, scratch.detail.reason, &scratch.detail,
            TraceKind::Abort);
          scratch.pending_detail = scratch.detail;
          scratch.pending_detail_valid = true;
        }
        else
        {
          scratch.progress_time = goal_context->trajectory_time;
          scratch.progress_segment = goal_context->segment_index;
          scratch.source = OutputSource::Trajectory;
          scratch.require_normal_tracking = true;
          scratch.commit_trajectory_progress = false;
          scratch.endpoint_reach = false;
        }
      }
    }
  }

  // 没有正常轨迹来源时，按执行状态选择停止/保持/故障策略。
  if (scratch.source == OutputSource::None)
  {
    if (state == admittance_controller::ExecutionState::Fault)
    {
      // 故障状态优先于取消请求：取消不能把故障伪装成正常取消完成。
      scratch.source = OutputSource::Fault;
      if (goal_context != nullptr)
      {
        scratch.finish_after_write = true;
        if (!scratch.pending_stop_failure)
        {
          scratch.pending_outcome = GoalOutcome::Aborted;
          scratch.pending_reason =
            admittance_controller::StopReason::ExecutionNotReady;
          scratch.stop_trace_kind = TraceKind::Abort;
        }
      }
    }
    else if (state == admittance_controller::ExecutionState::Stopping)
    {
      // 停止可以跨多个控制周期：没有新请求时仍必须继续生成减速/保持命令，
      // 不能退回 Hold，也不能把状态事件当作已经停止。
      scratch.source = OutputSource::Stopping;
    }
    else
    {
      scratch.source = OutputSource::Hold;
    }
  }
  return CycleStatus::Ok;
}

CycleStatus JtacCore::execute_write_attempts(
  double dt, ExecutionTrace & trace, CycleScratch & scratch,
  CycleWriteHook write_hook, CycleEventHook event_hook)
{
  const size_t joint_count = joint_names_.size();
  const auto write = [&](
    bool require_normal_tracking, admittance_controller::FaultDetail & detail) {
      if (write_hook.write_checked_command == nullptr)
      {
        detail.reason = admittance_controller::StopReason::WriteFailure;
        detail.status = admittance_controller::CheckStatus::ExecutionError;
        return false;
      }
      return write_hook.write_checked_command(
        write_hook.user, command_positions_, command_velocities_,
        command_accelerations_, dt, require_normal_tracking, detail);
    };

  // 停止生成或停止命令写入失败：记录停止失败原因并进入 Fault。
  // 原始任务原因（取消/超限/完成等）与停止失败原因分开保存。
  const auto enter_fault_for_stop = [&](
    admittance_controller::StopReason stop_reason,
    const admittance_controller::FaultDetail & stop_detail,
    admittance_controller::StopReason task_reason) {
      scratch.pending_stop_failure = true;
      scratch.pending_stop_failure_reason = stop_reason;
      scratch.pending_stop_failure_detail = stop_detail;
      scratch.pending_outcome = GoalOutcome::Aborted;
      scratch.pending_reason = task_reason;
      stop_runtime_.active = false;
      stop_candidate_ready_ = false;
      admittance_controller::TransitionConditions conditions;
      conditions.stop_capable = false;
      conditions.reference_synced = false;
      conditions.blocking_fault = true;
      state_machine_.handle(
        admittance_controller::ExecutionEvent::StopFailed, conditions);
      scratch.source = OutputSource::Fault;
      // 实时线程不直接打印日志：把停止失败写入本周期诊断事件，由非实时
      // 侧消费 trace 后统一输出。这样实时路径不触碰日志/分配/锁。
      trace.kind = scratch.stop_trace_kind;
      trace.reason = static_cast<int32_t>(task_reason);
      trace.stop_failure_reason = static_cast<int32_t>(stop_reason);
      trace.stop_failure_joint = stop_detail.joint;
      trace.stop_failure_value = stop_detail.value;
      trace.stop_failure_limit = stop_detail.limit;
    };

  const auto record_written_command = [&]() {
      // 只记录实际被接受的命令；写入失败不推进诊断身份。
      ++written_command_sequence_;
      written_command_position0_ =
        last_commanded_.position.empty() ?
        0.0 : last_commanded_.position.front();
      written_command_hash_ = command_hash(command_view());
    };

  scratch.write_ok = false;

  // 4a) 正常轨迹来源：先尝试写入正常候选。
  if (scratch.source == OutputSource::Trajectory)
  {
    trace.write_attempted = true;
    scratch.write_ok = write(scratch.require_normal_tracking, scratch.detail);
    if (scratch.write_ok)
    {
      record_written_command();
    }
    trace.candidate_write_attempted = true;
    trace.candidate_write_ok = scratch.write_ok;
    if (!scratch.write_ok)
    {
      // 正常候选被拒绝或写入失败：丢弃未提交的轨迹/导纳候选，并在同周期
      // 发起受控停止，立即生成第一段减速命令（速度来自最后成功写入的历史）。
      const bool rejected_candidate_valid = admittance_candidate_prepared_;
      if (admittance_candidate_prepared_ && admittance_input_ != nullptr)
      {
        admittance_input_->discard_candidate();
        admittance_candidate_prepared_ = false;
      }
      scratch.endpoint_reach = false;
      scratch.commit_trajectory_progress = false;
      scratch.pending_outcome = GoalOutcome::Aborted;
      scratch.pending_reason = scratch.detail.reason;
      scratch.pending_detail = scratch.detail;
      scratch.pending_detail_valid = true;
      scratch.stop_trace_kind = TraceKind::Abort;
      trace.kind = TraceKind::Abort;
      trace.reason = static_cast<int32_t>(scratch.detail.reason);
      trace.check_joint = scratch.detail.joint;
      trace.check_component = static_cast<int32_t>(scratch.detail.constraint);
      trace.check_value = scratch.detail.value;
      trace.check_limit = scratch.detail.limit;
      admittance_controller::FaultDetail stop_start_detail;
      if (start_controlled_stop(
            GoalOutcome::Aborted, scratch.detail.reason, &scratch.detail,
            stop_start_detail))
      {
        scratch.source = OutputSource::Stopping;
        scratch.require_normal_tracking = false;
        scratch.stop_requested = true;
        stop_runtime_.trace_kind = TraceKind::Abort;
      }
      else
      {
        enter_fault_for_stop(
          stop_start_detail.reason, stop_start_detail, scratch.detail.reason);
      }
      // 候选已算出但未被接受：立即提交一条独立事件，保留候选、最后已写命令、
      // 提交状态与拒绝原因。不能等最终快照，否则会被停止周期覆盖。事件由
      // 核心生成并入队；宿主回调只补充附加信息。
      if (const auto * context = goal_ledger_.context(current_goal_slot_);
        context != nullptr)
      {
        publish_cycle_feedback(
          current_goal_slot_, *context, false, rejected_candidate_valid, false,
          trace, DiagnosticEventKind::CandidateRejected, &scratch.detail,
          event_hook);
      }
    }
  }

  // 4b) 停止来源：每周期生成一段减速/终点保持命令，只有写入成功才提交停止状态。
  if (scratch.source == OutputSource::Stopping)
  {
    // 跨周期停止的退出类别保存在 StopRuntime；本周期生成/写入失败时，
    // 诊断事件也必须沿用最初的停止原因，不能退回默认类别。
    scratch.stop_trace_kind = stop_runtime_.trace_kind;
    admittance_controller::FaultDetail stop_detail;
    if (!prepare_stop_candidate(dt, stop_detail))
    {
      enter_fault_for_stop(
        stop_detail.reason, stop_detail, stop_runtime_.task_reason);
    }
    else
    {
      std::copy(
        stop_positions_.begin(), stop_positions_.end(),
        command_positions_.begin());
      std::copy(
        stop_velocities_.begin(), stop_velocities_.end(),
        command_velocities_.begin());
      std::copy(
        stop_accelerations_.begin(), stop_accelerations_.end(),
        command_accelerations_.begin());
      scratch.require_normal_tracking = false;
      trace.write_attempted = true;
      scratch.write_ok = write(false, stop_detail);
      if (scratch.write_ok)
      {
        record_written_command();
      }
      if (scratch.write_ok)
      {
        if (!commit_stop_candidate())
        {
          admittance_controller::FaultDetail internal_failure;
          internal_failure.reason =
            admittance_controller::StopReason::StopNotAvailable;
          internal_failure.status =
            admittance_controller::CheckStatus::ExecutionError;
          enter_fault_for_stop(
            internal_failure.reason, internal_failure,
            stop_runtime_.task_reason);
        }
      }
      else
      {
        enter_fault_for_stop(
          stop_detail.reason, stop_detail, stop_runtime_.task_reason);
      }
    }
  }

  // 4c) 保持/故障来源：写保持命令。故障时以“最近一次成功写入”为保持点，
  // 不用较早的保持基准，避免停止失败后命令位置回跳。
  if (scratch.source == OutputSource::Hold || scratch.source == OutputSource::Fault)
  {
    const std::vector<double> & base =
      scratch.source == OutputSource::Fault ?
      last_written_positions_ : hold_positions_;
    if (base.size() != joint_count)
    {
      trace.kind = TraceKind::Anomaly;
      trace.reason = static_cast<int32_t>(
        admittance_controller::StopReason::InvalidInput);
      return CycleStatus::InvalidBuffers;
    }
    std::copy(base.begin(), base.end(), command_positions_.begin());
    std::fill(command_velocities_.begin(), command_velocities_.end(), 0.0);
    std::fill(
      command_accelerations_.begin(), command_accelerations_.end(), 0.0);
    scratch.require_normal_tracking = false;
    trace.write_attempted = true;
    scratch.write_ok = write(false, scratch.detail);
    if (scratch.write_ok)
    {
      record_written_command();
    }
  }
  return CycleStatus::Ok;
}

CycleCompletion JtacCore::complete_cycle(
  double dt, ExecutionTrace & trace, CycleScratch & scratch,
  CycleResultHook result_hook)
{
  const size_t joint_count = joint_names_.size();
  GoalContext * goal_context = goal_ledger_.context(current_goal_slot_);
  CycleCompletion completion;
  const auto capture = [&](
    size_t slot, const GoalContext & context, bool final,
    bool admittance_candidate_valid, bool admittance_candidate_committed,
    DiagnosticEventKind event_kind) {
      publish_cycle_feedback(
        slot, context, final, admittance_candidate_valid,
        admittance_candidate_committed, trace, event_kind, nullptr,
        result_hook);
    };

  if (!scratch.write_ok)
  {
    // 停止命令也未能写入：不提交运动状态，但必须给出“停止未确认”的故障结果，
    // 不能静默丢弃，也不能伪装成正常取消完成。原始任务原因与停止失败分开保存。
    completion.status = CycleStatus::CommandWriteFailed;
    const size_t failing_slot = current_goal_slot_;
    if (failing_slot != GoalLedger::kInvalidSlot)
    {
      if (finish_goal_with_stop_failure(
          scratch.pending_reason, scratch.detail.reason, scratch.detail))
      {
        completion.exit_state = CycleExitState::Fault;
      }
    }
    trace.write_ok = false;
    trace.kind = TraceKind::Anomaly;
    trace.reason = static_cast<int32_t>(scratch.pending_reason);
    trace.stop_failure_reason = static_cast<int32_t>(scratch.detail.reason);
    trace.stop_failure_joint = scratch.detail.joint;
    trace.stop_failure_value = scratch.detail.value;
    trace.stop_failure_limit = scratch.detail.limit;
    trace.output_source = static_cast<uint8_t>(scratch.source);
    trace.execution_state = static_cast<int32_t>(state_machine_.state());
    if (goal_context != nullptr)
    {
      trace.goal_phase = static_cast<int32_t>(goal_context->phase);
    }
    if (goal_context != nullptr && failing_slot != GoalLedger::kInvalidSlot)
    {
      capture(
        failing_slot, *goal_context, true, false, false,
        DiagnosticEventKind::Result);
    }
    return completion;
  }
  trace.write_ok = true;

  // 6) 写入成功后才提交所选来源的状态；然后才产生结果事件。
  if (scratch.source == OutputSource::Trajectory && !scratch.endpoint_reach)
  {
    // 正常路径成功：末端等待周期只提交导纳候选，不推进 tau。
    if (scratch.commit_trajectory_progress)
    {
      goal_context->commit_trajectory_time(
        scratch.progress_time, scratch.progress_segment);
      trace.committed = true;
      trace.committed_after = scratch.progress_time;
      trace.segment_index = scratch.progress_segment;
      if (trace.first_sample)
      {
        trace.kind = TraceKind::FirstCommit;
      }
    }
    const bool had_admittance_candidate = admittance_candidate_prepared_;
    bool candidate_committed = false;
    if (admittance_candidate_prepared_ && admittance_input_ != nullptr)
    {
      candidate_committed = admittance_input_->commit_candidate();
      admittance_candidate_prepared_ = false;
    }
    capture(
      current_goal_slot_, *goal_context, false, had_admittance_candidate,
      candidate_committed, DiagnosticEventKind::None);
  }
  else if (scratch.source == OutputSource::Trajectory && scratch.endpoint_reach)
  {
    // tau 到达 T：提交末点进度并把名义终点固定下来，进入末端等待。
    // 此时不产生成功结果；成功必须等实际反馈到位并停止确认之后。
    goal_context->commit_trajectory_time(
      scratch.progress_time, scratch.progress_segment);
    const bool had_admittance_candidate = admittance_candidate_prepared_;
    bool candidate_committed = false;
    if (admittance_candidate_prepared_ && admittance_input_ != nullptr)
    {
      candidate_committed = admittance_input_->commit_candidate();
      admittance_candidate_prepared_ = false;
    }
    if (
      reference_positions_.size() == joint_count &&
      reference_velocities_.size() == joint_count &&
      endpoint_positions_.size() == joint_count &&
      endpoint_velocities_.size() == joint_count)
    {
      std::copy(
        reference_positions_.begin(), reference_positions_.end(),
        endpoint_positions_.begin());
      std::copy(
        reference_velocities_.begin(), reference_velocities_.end(),
        endpoint_velocities_.begin());
    }
    goal_context->mark_endpoint_wait();
    trace.committed = true;
    trace.committed_after = scratch.progress_time;
    trace.segment_index = scratch.progress_segment;
    trace.kind = TraceKind::End;
    capture(
      current_goal_slot_, *goal_context, false, had_admittance_candidate,
      candidate_committed, DiagnosticEventKind::None);
  }
  else if (scratch.source == OutputSource::Stopping)
  {
    // 停止可以跨多个周期：退出类别随 StopRuntime 保存，不能依赖请求周期的局部值。
    // 停止命令已成功写入并提交了停止状态；这里推进停止阶段并尝试反馈确认。
    admittance_controller::TransitionConditions stop_conditions;
    stop_conditions.stop_capable = true;
    stop_conditions.reference_synced = true;
    stop_conditions.blocking_fault = false;
    state_machine_.handle(
      admittance_controller::ExecutionEvent::StopCommandReady, stop_conditions);
    if (stop_runtime_.command_complete)
    {
      state_machine_.handle(
        admittance_controller::ExecutionEvent::StopProfileComplete,
        stop_conditions);
    }

    admittance_controller::FaultDetail confirm_detail;
    const bool confirmed = stop_runtime_.command_complete
      ? confirm_stop_feedback(dt, confirm_detail)
      : false;
    if (confirmed)
    {
      // 停止成功：按触发停止的任务结果结案。正常完成还要用实际反馈再核对
      // 一次目标与收尾条件，避免“停止成功但没到位”被报告为成功。
      GoalOutcome final_outcome = stop_runtime_.outcome;
      admittance_controller::StopReason final_reason = stop_runtime_.task_reason;
      admittance_controller::FaultDetail final_detail =
        stop_runtime_.task_detail;
      bool final_detail_valid = stop_runtime_.task_detail_valid;
      if (final_outcome == GoalOutcome::Succeeded && goal_context != nullptr)
      {
        admittance_controller::FaultDetail post_goal_detail;
        admittance_controller::FaultDetail post_completion_detail;
        const bool goal_ok = standard_goal_satisfied(
          *goal_context, trace, post_goal_detail);
        const bool completion_ok = goal_ok
          ? completion_conditions_satisfied(
              *goal_context, trace, post_completion_detail)
          : false;
        if (!goal_ok || !completion_ok)
        {
          final_detail = goal_ok ? post_completion_detail : post_goal_detail;
          final_detail_valid = true;
          final_outcome = GoalOutcome::Aborted;
          final_reason = final_detail.reason;
          scratch.stop_trace_kind = TraceKind::Abort;
          trace.check_joint = final_detail.joint;
          trace.check_component = static_cast<int32_t>(final_detail.constraint);
          trace.check_value = final_detail.value;
          trace.check_limit = final_detail.limit;
        }
      }
      if (!establish_hold_baseline() && final_outcome == GoalOutcome::Succeeded)
      {
        final_outcome = GoalOutcome::Aborted;
        final_reason = admittance_controller::StopReason::ExecutionNotReady;
        final_detail = admittance_controller::FaultDetail{};
        final_detail.reason = final_reason;
        final_detail_valid = false;
        scratch.stop_trace_kind = TraceKind::Abort;
      }

      // 先决定结果，再采集 final 事件：这样快照同时携带原始原因与停止失败
      // 原因，而状态机仍处于 Stopping，stop_phase 不会丢掉停止阶段。
      const size_t finishing_slot = current_goal_slot_;
      if (finishing_slot != GoalLedger::kInvalidSlot)
      {
        finish_goal(
          final_outcome, final_reason,
          final_detail_valid ? &final_detail : nullptr);
      }
      if (goal_context != nullptr && finishing_slot != GoalLedger::kInvalidSlot)
      {
        capture(
          finishing_slot, *goal_context, true, false, false,
          DiagnosticEventKind::Result);
      }
      stop_conditions.stop_confirmed = true;
      state_machine_.handle(
        admittance_controller::ExecutionEvent::StopConfirmed, stop_conditions);
      stop_runtime_.active = false;
      completion.exit_state = CycleExitState::Stopped;
      trace.kind = scratch.stop_trace_kind;
      trace.reason = static_cast<int32_t>(final_reason);
    }
    else
    {
      // 反馈尚未确认：继续输出停止终点保持命令并累计整个停止过程的时间。
      // 超时表示停止未被确认，必须进入 Fault 并给出“停止未确认”结果。
      if (scratch.stop_requested)
      {
        trace.kind = scratch.stop_trace_kind;
        trace.reason = static_cast<int32_t>(stop_runtime_.task_reason);
      }
      stop_runtime_.elapsed += dt;
      if (stop_runtime_.elapsed > stop_timeout_)
      {
        admittance_controller::FaultDetail timeout_detail = confirm_detail;
        if (timeout_detail.reason == admittance_controller::StopReason::None)
        {
          timeout_detail.reason =
            admittance_controller::StopReason::StopConfirmationTimeout;
          timeout_detail.status = admittance_controller::CheckStatus::NotReady;
          timeout_detail.value = stop_runtime_.elapsed;
          timeout_detail.limit = stop_timeout_;
        }
        const auto task_reason = stop_runtime_.task_reason;
        const size_t failing_slot = current_goal_slot_;
        if (goal_context != nullptr)
        {
          // 先过渡到 Fault，再决定结果并采集 final 事件，stop_phase 记录 fault。
          admittance_controller::TransitionConditions fault_conditions;
          fault_conditions.stop_capable = false;
          fault_conditions.reference_synced = false;
          fault_conditions.blocking_fault = true;
          state_machine_.handle(
            admittance_controller::ExecutionEvent::StopFailed, fault_conditions);
        }
        stop_runtime_.active = false;
        if (failing_slot != GoalLedger::kInvalidSlot)
        {
          if (finish_goal_with_stop_failure(
              task_reason, timeout_detail.reason, timeout_detail))
          {
            completion.exit_state = CycleExitState::Fault;
          }
        }
        if (goal_context != nullptr && failing_slot != GoalLedger::kInvalidSlot)
        {
          capture(
            failing_slot, *goal_context, true, false, false,
            DiagnosticEventKind::Result);
        }
        trace.kind = TraceKind::Timeout;
        trace.reason = static_cast<int32_t>(task_reason);
        trace.stop_failure_reason = static_cast<int32_t>(timeout_detail.reason);
      }
    }
  }
  else if (scratch.source == OutputSource::Fault)
  {
    // 故障策略为保持；状态已经是 Fault，保持命令写入成功后才产生结果。
    const size_t failing_slot = current_goal_slot_;
    bool result_decided_here = false;
    if (failing_slot != GoalLedger::kInvalidSlot)
    {
      if (scratch.pending_stop_failure)
      {
        // 停止不可用/生成失败/写入失败：任务原因与停止失败分开保存。
        if (finish_goal_with_stop_failure(
            scratch.pending_reason, scratch.pending_stop_failure_reason,
            scratch.pending_stop_failure_detail))
        {
          completion.exit_state = CycleExitState::Fault;
        }
        result_decided_here = true;
      }
      else if (scratch.finish_after_write)
      {
        finish_goal(
          scratch.pending_outcome, scratch.pending_reason,
          scratch.pending_detail_valid ? &scratch.pending_detail : nullptr);
        result_decided_here = true;
      }
    }
    if (result_decided_here)
    {
      trace.kind = scratch.stop_trace_kind;
      trace.reason = static_cast<int32_t>(scratch.pending_reason);
      if (scratch.pending_stop_failure)
      {
        trace.stop_failure_reason =
          static_cast<int32_t>(scratch.pending_stop_failure_reason);
        trace.stop_failure_joint = scratch.pending_stop_failure_detail.joint;
        trace.stop_failure_value = scratch.pending_stop_failure_detail.value;
        trace.stop_failure_limit = scratch.pending_stop_failure_detail.limit;
      }
    }
    if (goal_context != nullptr && failing_slot != GoalLedger::kInvalidSlot)
    {
      // 结果原因已经写入上下文后再采集 final 事件，避免只看到状态而看不到
      // “为什么停止/为什么故障”。
      capture(
        failing_slot, *goal_context, true, false, false,
        result_decided_here ? DiagnosticEventKind::Result
        : DiagnosticEventKind::Final);
    }
  }
  // Hold：只写保持命令；不提交轨迹、导纳或目标结果。
  return completion;
}

void JtacCore::publish_cycle_feedback(
  size_t slot, const GoalContext & context, bool final,
  bool admittance_candidate_valid, bool admittance_candidate_committed,
  const ExecutionTrace & trace, DiagnosticEventKind event_kind,
  const admittance_controller::FaultDetail * candidate_rejection,
  CycleFeedbackHook hook)
{
  FeedbackSnapshotInput input;
  input.slot = slot;
  input.context = &context;
  input.final = final;
  input.admittance_candidate_valid = admittance_candidate_valid;
  input.admittance_candidate_committed = admittance_candidate_committed;
  input.trace = &trace;
  input.event_kind = event_kind;
  input.candidate_rejection = candidate_rejection;
  input.cycle_sequence = current_cycle_index_;
  input.written_command_sequence = written_command_sequence_;
  input.written_command_hash = written_command_hash_;

  GoalFeedbackSnapshot snapshot;
  if (!fill_feedback_snapshot(snapshot, input))
  {
    return;
  }
  // 核心负责数值、身份、事件类型与锁存；宿主回调只补字符串/耗时等附加
  // 信息或观察，不得再次发布。
  if (hook.enrich_feedback != nullptr)
  {
    hook.enrich_feedback(hook.user, snapshot);
  }
  publish_feedback_snapshot(snapshot);
}

admittance_controller::StopReason JtacCore::start_snapshot_matches(
  const GoalContext & context) const
{
  const size_t joint_count = joint_names_.size();
  if (
    context.start_position.size() != joint_count ||
    feedback_.size() != joint_count ||
    hold_positions_.size() != joint_count)
  {
    return admittance_controller::StopReason::StartRejected;
  }
  if (
    context.prepared_execution_state !=
    static_cast<int32_t>(admittance_controller::ExecutionState::Hold))
  {
    return admittance_controller::StopReason::ExecutionNotReady;
  }
  const ParameterVersions goal_versions{
    context.parameter_version, context.admittance_parameter_version,
    context.stop_parameter_version};
  if (!parameter_versions_match(goal_versions, current_parameter_versions()))
  {
    return admittance_controller::StopReason::ParameterChanged;
  }
  // 接管速度必须来自实际反馈；速度不可用或与准备时快照不一致时，
  // 不能按静止起点启动。start_velocity 为空表示旧的零速度快照。
  if (
    velocity_source_ == VelocitySource::Unavailable ||
    actual_velocities_.size() != joint_count)
  {
    return admittance_controller::StopReason::StartRejected;
  }
  const bool has_start_velocity = context.start_velocity.size() == joint_count;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    const double expected_velocity =
      has_start_velocity ? context.start_velocity[joint] : 0.0;
    if (
      !std::isfinite(actual_velocities_[joint]) ||
      std::abs(actual_velocities_[joint] - expected_velocity) >
      start_velocity_tolerance_ ||
      std::abs(feedback_[joint] - context.start_position[joint]) >
      start_position_tolerance_ ||
      std::abs(hold_positions_[joint] - context.start_position[joint]) >
      start_position_tolerance_)
    {
      return admittance_controller::StopReason::StartRejected;
    }
  }
  return admittance_controller::StopReason::None;
}

bool JtacCore::make_start_state(
  TrajectoryStartState & start, StartStateCheck & check)
{
  check = StartStateCheck{};
  const size_t joint_count = joint_names_.size();
  if (joint_count == 0 || joint_count > kMaxFeedbackJoints)
  {
    // 配置入口已拒绝超容量机器人；这里再防止内部状态异常时读越界快照。
    check.rejection = StartStateRejection::NoSnapshot;
    return false;
  }
  if (hold_positions_.size() != joint_count)
  {
    check.rejection = StartStateRejection::NoSnapshot;
    return false;
  }
  TakeoverStateSnapshot takeover;
  if (!read_takeover_state(takeover))
  {
    // 还没有任何完整反馈快照：不能把“未知”当作零速度静止起点。
    check.rejection = StartStateRejection::NoSnapshot;
    return false;
  }
  if (
    takeover.joint_count != joint_count || !takeover.position_valid ||
    !takeover.velocity_valid)
  {
    // 速度不可用或快照不完整：不能建立静止命令基准。
    check.rejection = StartStateRejection::IncompleteSnapshot;
    return false;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    if (
      !std::isfinite(takeover.position[joint]) ||
      !std::isfinite(takeover.velocity[joint]))
    {
      check.rejection = StartStateRejection::NonFinite;
      check.joint = joint;
      return false;
    }
    if (std::abs(takeover.velocity[joint]) > start_velocity_tolerance_)
    {
      check.rejection = StartStateRejection::VelocityExceeded;
      check.joint = joint;
      check.value = takeover.velocity[joint];
      check.limit = start_velocity_tolerance_;
      return false;
    }
    if (
      std::abs(takeover.position[joint] - hold_positions_[joint]) >
      start_position_tolerance_)
    {
      check.rejection = StartStateRejection::PositionOffset;
      check.joint = joint;
      check.value = takeover.position[joint] - hold_positions_[joint];
      check.limit = start_position_tolerance_;
      return false;
    }
  }
  // 起点位置使用控制器保持点；实际反馈已在上面的容差内复核。
  // 起点速度使用实际速度，validator 会继续检查轨迹首点速度与该速度一致。
  start.position = hold_positions_;
  start.velocity.assign(
    takeover.velocity.begin(), takeover.velocity.begin() +
      static_cast<std::ptrdiff_t>(joint_count));
  start.acceleration.assign(joint_count, 0.0);
  start.position_tolerance = start_position_tolerance_;
  start.velocity_tolerance = start_velocity_tolerance_;
  return true;
}

bool JtacCore::establish_hold_baseline()
{
  const size_t joint_count = joint_names_.size();
  if (
    hold_positions_.size() != joint_count ||
    last_written_positions_.size() != joint_count)
  {
    return false;
  }
  // 保持基准取最后实际写入的命令，而不是未提交的候选或理想终点。
  std::copy(
    last_written_positions_.begin(), last_written_positions_.end(),
    hold_positions_.begin());
  if (
    admittance_input_ != nullptr &&
    !admittance_input_->reset_for_hold(hold_positions_))
  {
    return false;
  }
  return true;
}

admittance_controller::JointCommandView JtacCore::command_view() const noexcept
{
  admittance_controller::JointCommandView view;
  view.position = {command_positions_.data(), command_positions_.size()};
  view.velocity = {command_velocities_.data(), command_velocities_.size()};
  view.acceleration = {
    command_accelerations_.data(), command_accelerations_.size()};
  view.position_available = !command_positions_.empty();
  view.velocity_available = !command_velocities_.empty();
  view.acceleration_available = !command_accelerations_.empty();
  return view;
}

bool JtacCore::prepare_checked_command(
  double dt, bool require_normal_tracking,
  admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    command_positions_.size() != joint_count ||
    command_velocities_.size() != joint_count ||
    command_accelerations_.size() != joint_count ||
    last_commanded_.position.size() != joint_count ||
    last_commanded_.velocity.size() != joint_count ||
    last_commanded_.acceleration.size() != joint_count ||
    command_limits_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    return false;
  }

  // 候选历史是独立缓冲区；检查通过前不得覆盖正式历史。
  admittance_controller::MutableJointCommandView command;
  command.position = {command_positions_.data(), command_positions_.size()};
  command.velocity = {command_velocities_.data(), command_velocities_.size()};
  command.acceleration = {
    command_accelerations_.data(), command_accelerations_.size()};
  command.position_available = true;
  command.velocity_available = true;
  command.acceleration_available = true;
  admittance_controller::compute_candidate_command_history(
    command, command_history_, command_limits_, joint_count, dt,
    candidate_history_);

  // 正常跟踪候选还必须满足“从该候选状态出发仍能在停止边界前停住”。
  // 停止/保持候选不重复做该检查：它们本身就是停止策略的输出。
  if (require_normal_tracking && stop_configured_)
  {
    admittance_controller::BrakeFeasibilityInput brake_input;
    brake_input.num_joints = joint_count;
    brake_input.position = &candidate_history_.position;
    brake_input.velocity = &candidate_history_.velocity;
    brake_input.lower = &stop_lower_;
    brake_input.upper = &stop_upper_;
    brake_input.deceleration = &stop_deceleration_;
    brake_input.position_margin = &stop_position_margin_;
    brake_input.following_error = &stop_following_error_;
    brake_input.acceleration_limit = &limits_.max_acceleration;
    brake_input.acceleration_limit_enabled =
      limits_.max_acceleration.size() == joint_count;
    brake_input.velocity_step_limit = nullptr;
    brake_input.velocity_step_limit_enabled = false;
    brake_input.settle_duration = stop_settle_duration_;
    brake_input.timeout = stop_timeout_;
    brake_input.dt = dt;
    if (!admittance_controller::check_brake_feasibility(brake_input, detail))
    {
      return false;
    }
  }

  admittance_controller::FinalCommandCheckContext context;
  context.num_joints = joint_count;
  context.dt = dt;
  context.limits = &command_limits_;
  context.last_commanded = admittance_controller::view(last_commanded_);
  context.history = &command_history_;
  context.candidate_history = &candidate_history_;
  context.command_baseline_valid = command_baseline_ready_;
  context.normal_tracking_allowed =
    state_machine_.state() == admittance_controller::ExecutionState::Running;
  context.require_normal_tracking = require_normal_tracking;
  context.reference_acceleration_available = true;
  context.command_acceleration_trustworthy = true;
  detail = admittance_controller::check_final_command(
    admittance_controller::view(command), context);
  return detail.reason == admittance_controller::StopReason::None;
}

bool JtacCore::commit_written_command()
{
  const size_t joint_count = joint_names_.size();
  if (
    command_positions_.size() != joint_count ||
    command_velocities_.size() != joint_count ||
    command_accelerations_.size() != joint_count ||
    last_commanded_.position.size() != joint_count ||
    last_commanded_.velocity.size() != joint_count ||
    last_commanded_.acceleration.size() != joint_count ||
    last_written_positions_.size() != joint_count ||
    candidate_history_.position.size() != joint_count)
  {
    return false;
  }
  admittance_controller::copy_command_history(
    command_history_, candidate_history_, joint_count);
  std::copy(
    command_positions_.begin(), command_positions_.end(),
    last_commanded_.position.begin());
  std::copy(
    command_velocities_.begin(), command_velocities_.end(),
    last_commanded_.velocity.begin());
  std::copy(
    command_accelerations_.begin(), command_accelerations_.end(),
    last_commanded_.acceleration.begin());
  last_commanded_.position_available = true;
  last_commanded_.velocity_available = true;
  last_commanded_.acceleration_available = true;
  // last_written_positions_ 的成功更新归核心：只在出口接受并提交后发生。
  std::copy(
    command_positions_.begin(), command_positions_.end(),
    last_written_positions_.begin());
  return true;
}

bool JtacCore::write_via_sink(
  double dt, bool require_normal_tracking, CommandSink & output,
  admittance_controller::FaultDetail & detail)
{
  // 候选历史、制动可行性与最终命令检查全部由核心完成；拒绝时不调用出口。
  if (!prepare_checked_command(dt, require_normal_tracking, detail))
  {
    return false;
  }
  const WriteResult result = output.write(command_view());
  if (!result.accepted())
  {
    // 保持原有外部失败原因 WriteFailure；更细的派发原因由出口结果提供。
    detail.reason = admittance_controller::StopReason::WriteFailure;
    detail.status = admittance_controller::CheckStatus::ExecutionError;
    detail.joint = result.joint;
    detail.component = result.component;
    detail.value = result.value;
    detail.limit = result.limit;
    return false;
  }
  if (!commit_written_command())
  {
    // 命令已经写出但提交阶段失败：不能宣称未写出，也不能部分提交。
    detail.reason = admittance_controller::StopReason::ExecutionNotReady;
    detail.status = admittance_controller::CheckStatus::ExecutionError;
    return false;
  }
  return true;
}

bool JtacCore::takeover_state_stationary() const
{
  const size_t joint_count = joint_names_.size();
  if (
    velocity_source_ == VelocitySource::Unavailable ||
    actual_velocities_.size() != joint_count ||
    feedback_.size() != joint_count ||
    hold_positions_.size() != joint_count || joint_count > kMaxFeedbackJoints)
  {
    return false;
  }
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    if (
      !std::isfinite(actual_velocities_[joint]) ||
      !std::isfinite(feedback_[joint]) ||
      !std::isfinite(hold_positions_[joint]))
    {
      return false;
    }
    if (std::abs(actual_velocities_[joint]) > start_velocity_tolerance_)
    {
      return false;
    }
    if (
      std::abs(feedback_[joint] - hold_positions_[joint]) >
      start_position_tolerance_)
    {
      return false;
    }
  }
  return true;
}

bool JtacCore::fill_feedback_snapshot(
  GoalFeedbackSnapshot & snapshot, const FeedbackSnapshotInput & input)
{
  if (input.context == nullptr)
  {
    return false;
  }
  const GoalContext & context = *input.context;
  const size_t joint_count = joint_names_.size();
  if (
    input.slot == GoalLedger::kInvalidSlot ||
    joint_count > kMaxFeedbackJoints ||
    feedback_.size() != joint_count ||
    reference_positions_.size() != joint_count ||
    reference_velocities_.size() != joint_count ||
    command_positions_.size() != joint_count ||
    command_velocities_.size() != joint_count ||
    command_accelerations_.size() != joint_count)
  {
    return false;
  }

  // 只在核心栈上组装；写缓冲后消费者拿到完整副本，不分配、不发布。
  snapshot = GoalFeedbackSnapshot{};
  snapshot.sequence = next_feedback_sequence_++;
  snapshot.slot = input.slot;
  snapshot.goal_id = context.goal_id;
  snapshot.execution_generation = context.execution_generation;
  snapshot.trajectory_time = context.trajectory_time;
  snapshot.segment_index = context.segment_index;
  snapshot.joint_count = joint_count;
  snapshot.goal_phase = static_cast<uint8_t>(context.phase);
  snapshot.execution_state = static_cast<uint8_t>(state_machine_.state());
  snapshot.final = input.final;
  snapshot.event = input.event_kind != DiagnosticEventKind::None;
  snapshot.event_kind = static_cast<uint8_t>(input.event_kind);
  snapshot.outcome = static_cast<uint8_t>(context.outcome);
  snapshot.diagnostic_event_drops = diagnostic_events_.dropped();
  snapshot.cycle_sequence = input.cycle_sequence;
  snapshot.control_time_ns = current_cycle_time_ns_;
  snapshot.cycle_compute_ns = input.cycle_compute_ns;
  snapshot.cycle_compute_max_ns = input.cycle_compute_max_ns;
  snapshot.cycle_overrun_count = input.cycle_overrun_count;
  snapshot.measured_cycle_count = input.measured_cycle_count;
  snapshot.written_command_sequence = input.written_command_sequence;
  snapshot.written_command_hash = input.written_command_hash;
  snapshot.goal_uuid = context.uuid;
  snapshot.fixed_configuration = fixed_configuration_;
  snapshot.admittance_enabled = admittance_enabled_;
  snapshot.admittance_inputs_evaluated = wrench_sample_fresh_;
  snapshot.velocity_source = static_cast<uint8_t>(velocity_source_);
  snapshot.reference_acceleration_source =
    static_cast<uint8_t>(reference_acceleration_source_);
  snapshot.reference_acceleration_valid = reference_acceleration_valid_;
  snapshot.stop_phase =
    state_machine_.state() == admittance_controller::ExecutionState::Stopping ?
    1 :
    (state_machine_.state() == admittance_controller::ExecutionState::Fault ? 2 : 0);
  snapshot.velocity_valid =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count;
  const bool candidate_available =
    admittance_candidate_.position.size() == joint_count &&
    admittance_candidate_.velocity.size() == joint_count &&
    admittance_candidate_.acceleration.size() == joint_count;
  snapshot.admittance_offset_valid =
    admittance_enabled_ && input.admittance_candidate_valid &&
    admittance_candidate_.position.size() == joint_count &&
    admittance_candidate_.velocity.size() == joint_count;
  snapshot.admittance_candidate_valid =
    input.admittance_candidate_valid && candidate_available;
  snapshot.admittance_candidate_committed =
    snapshot.admittance_candidate_valid && input.admittance_candidate_committed;
  snapshot.candidate_commit_result = static_cast<uint8_t>(
    snapshot.admittance_candidate_valid ?
    (snapshot.admittance_candidate_committed ?
    CandidateCommitResult::Committed : CandidateCommitResult::Rejected) :
    CandidateCommitResult::NotApplicable);
  if (
    input.candidate_rejection != nullptr &&
    input.candidate_rejection->reason != admittance_controller::StopReason::None)
  {
    snapshot.candidate_rejected = true;
    const auto & rejection = *input.candidate_rejection;
    snapshot.candidate_rejection.reason = static_cast<int32_t>(rejection.reason);
    snapshot.candidate_rejection.status = static_cast<int32_t>(rejection.status);
    snapshot.candidate_rejection.constraint =
      static_cast<int32_t>(rejection.constraint);
    snapshot.candidate_rejection.joint = rejection.joint;
    snapshot.candidate_rejection.component = rejection.component;
    snapshot.candidate_rejection.value = rejection.value;
    snapshot.candidate_rejection.limit = rejection.limit;
    snapshot.candidate_rejection.allowed_lower = rejection.allowed_lower;
    snapshot.candidate_rejection.allowed_upper = rejection.allowed_upper;
    snapshot.candidate_rejection.required_space = rejection.required_space;
    snapshot.candidate_rejection.remaining_space = rejection.remaining_space;
  }
  const bool use_written_command =
    input.written_command_sequence != 0 &&
    last_commanded_.position.size() == joint_count &&
    last_commanded_.velocity.size() == joint_count &&
    last_commanded_.acceleration.size() == joint_count;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    snapshot.desired_position[joint] = reference_positions_[joint];
    snapshot.desired_velocity[joint] = reference_velocities_[joint];
    snapshot.actual_position[joint] = feedback_[joint];
    snapshot.error[joint] = feedback_[joint] - reference_positions_[joint];
    if (snapshot.velocity_valid)
    {
      snapshot.actual_velocity[joint] = actual_velocities_[joint];
      snapshot.error_velocity[joint] =
        actual_velocities_[joint] - reference_velocities_[joint];
    }
    snapshot.command_position[joint] = use_written_command ?
      last_commanded_.position[joint] : command_positions_[joint];
    snapshot.command_velocity[joint] = use_written_command ?
      last_commanded_.velocity[joint] : command_velocities_[joint];
    snapshot.command_acceleration[joint] = use_written_command ?
      last_commanded_.acceleration[joint] : command_accelerations_[joint];
    if (snapshot.admittance_candidate_valid)
    {
      snapshot.candidate_position[joint] =
        admittance_candidate_.position[joint];
      snapshot.candidate_velocity[joint] =
        admittance_candidate_.velocity[joint];
      snapshot.candidate_acceleration[joint] =
        admittance_candidate_.acceleration[joint];
    }
    if (snapshot.admittance_offset_valid)
    {
      snapshot.offset_position[joint] =
        admittance_candidate_.position[joint] - reference_positions_[joint];
      snapshot.offset_velocity[joint] =
        admittance_candidate_.velocity[joint] - reference_velocities_[joint];
    }
  }

  if (input.trace != nullptr)
  {
    snapshot.path_check = input.trace->path_check;
    snapshot.goal_check = input.trace->goal_check;
    snapshot.following_check = input.trace->following_check;
    snapshot.completion_check = input.trace->completion_check;
    snapshot.worst_joint = input.trace->check_joint;
    snapshot.trigger.reason = input.trace->reason;
    snapshot.trigger.constraint = input.trace->check_component;
    snapshot.trigger.joint = input.trace->check_joint;
    snapshot.trigger.value = input.trace->check_value;
    snapshot.trigger.limit = input.trace->check_limit;
  }
  const auto assign_trigger_detail = [&snapshot](
    const admittance_controller::FaultDetail & detail_value) {
      snapshot.trigger.reason = static_cast<int32_t>(detail_value.reason);
      snapshot.trigger.status = static_cast<int32_t>(detail_value.status);
      snapshot.trigger.constraint = static_cast<int32_t>(detail_value.constraint);
      snapshot.trigger.joint = detail_value.joint;
      snapshot.trigger.component = detail_value.component;
      snapshot.trigger.value = detail_value.value;
      snapshot.trigger.limit = detail_value.limit;
      snapshot.trigger.allowed_lower = detail_value.allowed_lower;
      snapshot.trigger.allowed_upper = detail_value.allowed_upper;
      snapshot.trigger.required_space = detail_value.required_space;
      snapshot.trigger.remaining_space = detail_value.remaining_space;
    };
  if (context.result_detail.reason != admittance_controller::StopReason::None)
  {
    assign_trigger_detail(context.result_detail);
  }
  else if (
    stop_runtime_.task_detail_valid &&
    stop_runtime_.task_detail.reason != admittance_controller::StopReason::None)
  {
    assign_trigger_detail(stop_runtime_.task_detail);
  }
  else if (snapshot.candidate_rejected)
  {
    assign_trigger_detail(*input.candidate_rejection);
  }
  if (!snapshot.candidate_rejected && input.candidate_rejection != nullptr)
  {
    snapshot.candidate_rejection.joint = input.candidate_rejection->joint;
  }
  snapshot.original_reason = static_cast<int32_t>(context.original_reason);
  snapshot.stop_requested = stop_runtime_.stop_id != 0;
  snapshot.stop_confirmed = stop_runtime_.confirmed;
  snapshot.stop_unconfirmed = context.stop_unconfirmed;
  snapshot.stop_failure.reason =
    static_cast<int32_t>(context.stop_failure_reason);
  snapshot.stop_failure.status =
    static_cast<int32_t>(context.stop_failure_detail.status);
  snapshot.stop_failure.constraint =
    static_cast<int32_t>(context.stop_failure_detail.constraint);
  snapshot.stop_failure.joint = context.stop_failure_detail.joint;
  snapshot.stop_failure.component = context.stop_failure_detail.component;
  snapshot.stop_failure.value = context.stop_failure_detail.value;
  snapshot.stop_failure.limit = context.stop_failure_detail.limit;
  snapshot.stop_failure.allowed_lower = context.stop_failure_detail.allowed_lower;
  snapshot.stop_failure.allowed_upper = context.stop_failure_detail.allowed_upper;
  snapshot.stop_failure.required_space =
    context.stop_failure_detail.required_space;
  snapshot.stop_failure.remaining_space =
    context.stop_failure_detail.remaining_space;
  snapshot.goal_motion_parameter_version = context.parameter_version;
  snapshot.goal_admittance_parameter_version =
    context.admittance_parameter_version;
  snapshot.goal_stop_parameter_version = context.stop_parameter_version;
  snapshot.active_motion_parameter_version =
    parameter_version_.load(std::memory_order_acquire);
  snapshot.active_admittance_parameter_version =
    admittance_parameter_version_.load(std::memory_order_acquire);
  snapshot.active_stop_parameter_version =
    stop_parameter_version_.load(std::memory_order_acquire);
  if (wrench_sample_fresh_)
  {
    snapshot.raw_wrench_valid = wrench_sample_.raw_valid;
    snapshot.compensated_wrench_valid = wrench_sample_.compensated_valid;
    snapshot.raw_wrench = wrench_sample_.raw;
    snapshot.compensated_wrench = wrench_sample_.compensated;
    snapshot.external_transform_required = transform_sample_.required;
    snapshot.external_transform_valid = transform_sample_.valid;
  }
  if (ft_freshness_fresh_)
  {
    snapshot.ft_freshness_available = true;
    snapshot.ft_freshness_valid = ft_freshness_valid_;
    snapshot.ft_valid_value = ft_valid_value_;
    snapshot.ft_age = ft_age_value_;
    snapshot.ft_sequence = ft_sequence_value_;
  }

  const auto & tolerances = context.tolerances;
  if (
    tolerances.path.size() == joint_count &&
    tolerances.goal.size() == joint_count &&
    tolerances.following.size() == joint_count &&
    tolerances.completion.size() == joint_count)
  {
    snapshot.goal_tolerances_available = true;
    snapshot.action_goal_time_tolerance = tolerances.action_goal_time_tolerance;
    snapshot.effective_completion_timeout = tolerances.completion_timeout;
    for (size_t joint = 0; joint < joint_count; ++joint)
    {
      const auto & path = tolerances.path[joint];
      const auto & goal_state = tolerances.goal[joint];
      const auto & following = tolerances.following[joint];
      const auto & completion = tolerances.completion[joint];
      snapshot.path_position_tolerance[joint] = path.position.value;
      snapshot.path_position_tolerance_source[joint] =
        static_cast<uint8_t>(path.position.source);
      snapshot.goal_position_tolerance[joint] = goal_state.position.value;
      snapshot.goal_position_tolerance_source[joint] =
        static_cast<uint8_t>(goal_state.position.source);
      snapshot.goal_velocity_tolerance[joint] = goal_state.velocity.value;
      snapshot.goal_velocity_tolerance_source[joint] =
        static_cast<uint8_t>(goal_state.velocity.source);
      snapshot.following_position_tolerance[joint] = following.position.value;
      snapshot.following_position_tolerance_source[joint] =
        static_cast<uint8_t>(following.position.source);
      snapshot.completion_position_tolerance[joint] = completion.position.value;
      snapshot.completion_position_tolerance_source[joint] =
        static_cast<uint8_t>(completion.position.source);
      snapshot.completion_velocity_tolerance[joint] = completion.velocity.value;
      snapshot.completion_velocity_tolerance_source[joint] =
        static_cast<uint8_t>(completion.velocity.source);
      if (path.position.source == ToleranceSource::Action)
      {
        ++snapshot.path_action_override_count;
      }
      if (
        goal_state.position.source == ToleranceSource::Action ||
        goal_state.velocity.source == ToleranceSource::Action)
      {
        ++snapshot.goal_action_override_count;
      }
    }
  }
  return true;
}

void JtacCore::publish_feedback_snapshot(const GoalFeedbackSnapshot & snapshot)
{
  if (snapshot.event)
  {
    diagnostic_events_.push(snapshot);
  }
  feedback_buffer_.write(snapshot);
  if (snapshot.final)
  {
    latch_final_feedback(snapshot.slot, snapshot);
  }
}

void JtacCore::latch_final_feedback(
  size_t slot, const GoalFeedbackSnapshot & snapshot)
{
  if (slot >= GoalLedger::kSlotCount)
  {
    return;
  }
  final_feedback_slots_[slot] = snapshot;
  final_feedback_sequences_[slot].store(
    snapshot.sequence, std::memory_order_release);
}

void JtacCore::publish_takeover_state()
{
  const size_t joint_count = joint_names_.size();
  TakeoverStateSnapshot snapshot;
  snapshot.sequence = next_takeover_sequence_++;
  if (joint_count > kMaxFeedbackJoints)
  {
    // 配置入口已拒绝超容量机器人；内部异常时绝不能向固定容量数组复制。
    // 发布显式无效快照，读取端会因关节数/有效位不符而拒绝接管。
    snapshot.joint_count = 0;
    takeover_stationary_verified_.store(false, std::memory_order_release);
    takeover_buffer_.write(snapshot);
    return;
  }
  snapshot.joint_count = joint_count;
  snapshot.position_valid =
    feedback_.size() == joint_count && finite_all(feedback_);
  snapshot.velocity_valid =
    velocity_source_ != VelocitySource::Unavailable &&
    actual_velocities_.size() == joint_count &&
    finite_all(actual_velocities_);
  if (snapshot.position_valid)
  {
    std::copy(
      feedback_.begin(), feedback_.end(), snapshot.position.begin());
  }
  if (snapshot.velocity_valid)
  {
    std::copy(
      actual_velocities_.begin(), actual_velocities_.end(),
      snapshot.velocity.begin());
  }
  takeover_stationary_verified_.store(
    takeover_state_stationary(), std::memory_order_release);
  takeover_buffer_.write(snapshot);
}

bool JtacCore::read_takeover_state(TakeoverStateSnapshot & snapshot)
{
  snapshot = takeover_buffer_.read();
  return snapshot.sequence != 0;
}

void JtacCore::reset_stop_runtime()
{
  stop_runtime_ = StopRuntime{};
  stop_candidate_ready_ = false;
  stop_candidate_complete_ = false;
  stop_candidate_state_ = admittance_controller::StopState{};
  stop_state_ = admittance_controller::StopState{};
  stop_generator_.reset();
}

void JtacCore::finish_goal(
  GoalOutcome outcome, admittance_controller::StopReason reason,
  const admittance_controller::FaultDetail * detail)
{
  if (current_goal_slot_ == GoalLedger::kInvalidSlot)
  {
    return;
  }
  // finish 把槽位从 Active 变为 ResultReady：运动输出权立即释放，旧结果
  // 继续占用自己的槽位等待非实时发送。新目标不必等网络结果即可入账。
  auto * context = goal_ledger_.context(current_goal_slot_);
  if (context != nullptr && detail != nullptr)
  {
    context->result_detail = *detail;
  }
  goal_ledger_.finish(current_goal_slot_, outcome, reason);
  current_goal_slot_ = GoalLedger::kInvalidSlot;
  goal_active_.store(false);
}

bool JtacCore::finish_goal_with_stop_failure(
  admittance_controller::StopReason task_reason,
  admittance_controller::StopReason stop_reason,
  const admittance_controller::FaultDetail & stop_detail)
{
  if (current_goal_slot_ == GoalLedger::kInvalidSlot)
  {
    return false;
  }
  auto * context = goal_ledger_.context(current_goal_slot_);
  if (context != nullptr)
  {
    context->stop_failure_detail = stop_detail;
  }
  goal_ledger_.finish_with_stop_failure(
    current_goal_slot_, task_reason, stop_reason);
  current_goal_slot_ = GoalLedger::kInvalidSlot;
  goal_active_.store(false);
  return true;
}

void JtacCore::return_to_hold()
{
  admittance_controller::TransitionConditions conditions;
  conditions.stop_capable = true;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  state_machine_.handle(
    admittance_controller::ExecutionEvent::StopRequested, conditions);
  state_machine_.handle(
    admittance_controller::ExecutionEvent::StopCommandReady, conditions);
  state_machine_.handle(
    admittance_controller::ExecutionEvent::StopProfileComplete, conditions);
  conditions.stop_confirmed = true;
  state_machine_.handle(
    admittance_controller::ExecutionEvent::StopConfirmed, conditions);
}

bool JtacCore::apply_stop_parameters(const StopParameterInput & input)
{
  const size_t joint_count = joint_names_.size();
  if (joint_count == 0 || input.position_min.size() != input.position_max.size())
  {
    return false;
  }
  std::vector<double> deceleration;
  std::vector<double> velocity_tolerance;
  std::vector<double> position_tolerance;
  std::vector<double> following_error;
  std::vector<double> position_margin;
  std::vector<double> lower;
  std::vector<double> upper;
  if (
    !resolve_stop_array(
      input.deceleration, deceleration, joint_count, 0.0, true) ||
    !resolve_stop_array(
      input.stopped_velocity_tolerance, velocity_tolerance, joint_count, 1e-3,
      false) ||
    !resolve_stop_array(
      input.position_tolerance, position_tolerance, joint_count, 1e-3,
      false) ||
    !resolve_stop_array(
      input.following_error, following_error, joint_count, 0.1, false) ||
    !resolve_stop_array(
      input.position_margin, position_margin, joint_count, 0.0, false) ||
    !resolve_position_bounds(
      input.position_min, input.position_max, joint_count, lower, upper) ||
    !std::isfinite(input.settle_duration) || input.settle_duration < 0.0 ||
    !std::isfinite(input.timeout) || input.timeout <= 0.0)
  {
    return false;
  }
  if (!stop_generator_.configure(joint_count))
  {
    return false;
  }
  // 全部校验通过后再整体替换，失败时保留调用前的停止快照。
  stop_deceleration_ = std::move(deceleration);
  stop_velocity_tolerance_ = std::move(velocity_tolerance);
  stop_position_tolerance_ = std::move(position_tolerance);
  stop_following_error_ = std::move(following_error);
  stop_position_margin_ = std::move(position_margin);
  stop_lower_ = std::move(lower);
  stop_upper_ = std::move(upper);
  stop_settle_duration_ = input.settle_duration;
  stop_timeout_ = input.timeout;
  stop_configured_ = !input.deceleration.empty();
  reset_stop_runtime();
  return true;
}

bool JtacCore::stop_capability_available(
  admittance_controller::FaultDetail & detail) const
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  if (
    !stop_configured_ || stop_deceleration_.size() != joint_count ||
    stop_position_margin_.size() != joint_count ||
    stop_lower_.size() != joint_count || stop_upper_.size() != joint_count ||
    stop_velocity_tolerance_.size() != joint_count ||
    stop_position_tolerance_.size() != joint_count ||
    stop_following_error_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  // 停止只能从“最近一次成功写入”的命令历史衔接；速度历史必须由位置差分得到，
  // 不能用 last_commanded_ 中可能不一致的字段替代。
  if (
    !command_baseline_ready_ || !command_history_.valid ||
    !command_history_.velocity_valid ||
    command_history_.position.size() != joint_count ||
    command_history_.velocity.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  if (stop_generator_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  return true;
}

bool JtacCore::start_controlled_stop(
  GoalOutcome outcome, admittance_controller::StopReason task_reason,
  const admittance_controller::FaultDetail * task_detail,
  admittance_controller::FaultDetail & failure_detail)
{
  failure_detail = admittance_controller::FaultDetail{};
  if (state_machine_.state() != admittance_controller::ExecutionState::Running)
  {
    failure_detail.reason = admittance_controller::StopReason::ExecutionNotReady;
    failure_detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }

  admittance_controller::FaultDetail capability_detail;
  const bool capable = stop_capability_available(capability_detail);
  admittance_controller::TransitionConditions conditions;
  conditions.stop_capable = capable;
  conditions.reference_synced = true;
  conditions.blocking_fault = false;
  const auto transition = state_machine_.handle(
    admittance_controller::ExecutionEvent::StopRequested, conditions);
  if (!capable || transition.next_state != admittance_controller::ExecutionState::Stopping)
  {
    // 不能把“没有停止能力”伪装成正常取消：状态机进入 Fault，由调用方结案。
    failure_detail = capability_detail;
    if (failure_detail.reason == admittance_controller::StopReason::None)
    {
      failure_detail.reason = admittance_controller::StopReason::StopNotAvailable;
      failure_detail.status = admittance_controller::CheckStatus::NotReady;
    }
    return false;
  }

  // 本次停止的正式状态从零开始；停止原因只由首次请求决定，后续取消不覆盖。
  reset_stop_runtime();
  stop_runtime_.active = true;
  stop_runtime_.stop_id = next_stop_id_++;
  stop_runtime_.outcome = outcome;
  stop_runtime_.task_reason = task_reason;
  if (task_detail != nullptr)
  {
    stop_runtime_.task_detail = *task_detail;
    stop_runtime_.task_detail_valid = true;
  }
  if (auto * context = goal_ledger_.context(current_goal_slot_); context != nullptr)
  {
    context->freeze_trajectory();
    context->mark_waiting_stop_result();
  }
  return true;
}

bool JtacCore::start_stop_profile(admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  if (!stop_capability_available(detail))
  {
    return false;
  }
  const size_t joint_count = joint_names_.size();
  admittance_controller::StopGeneratorInput input;
  input.num_joints = joint_count;
  input.position = command_history_.position.data();
  input.velocity = command_history_.velocity.data();
  input.lower = stop_lower_.data();
  input.upper = stop_upper_.data();
  input.deceleration = stop_deceleration_.data();
  input.position_margin = stop_position_margin_.data();
  input.acceleration_limit =
    limits_.max_acceleration.size() == joint_count
    ? limits_.max_acceleration.data()
    : nullptr;
  input.history_valid = command_history_.valid;
  input.velocity_valid = command_history_.velocity_valid;

  const auto result = stop_generator_.start(input);
  if (result != admittance_controller::StopGeneratorResult::Ok)
  {
    assign_stop_generator_failure(result, detail);
    return false;
  }
  stop_state_ = stop_generator_.initial_state(stop_runtime_.stop_id);
  stop_runtime_.command_complete = stop_state_.complete;
  stop_runtime_.endpoint_valid = false;
  stop_runtime_.feedback_settled = false;
  stop_runtime_.confirm_count = 0;
  stop_runtime_.settle_elapsed = 0.0;
  // 初始速度为零时停止曲线已经在起点完成：终点就是最后一条已写命令。
  if (stop_state_.complete)
  {
    stop_runtime_.endpoint_valid = true;
    stop_runtime_.command_complete = true;
    std::copy(
      command_history_.position.begin(), command_history_.position.end(),
      stop_endpoint_position_.begin());
  }
  return true;
}

bool JtacCore::prepare_stop_candidate(
  double dt, admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  stop_candidate_ready_ = false;
  stop_candidate_complete_ = false;
  if (!stop_runtime_.active)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }
  const size_t joint_count = joint_names_.size();
  if (
    stop_positions_.size() != joint_count ||
    stop_velocities_.size() != joint_count ||
    stop_accelerations_.size() != joint_count ||
    stop_target_position_.size() != joint_count)
  {
    detail.reason = admittance_controller::StopReason::StopNotAvailable;
    detail.status = admittance_controller::CheckStatus::NotReady;
    return false;
  }

  admittance_controller::StopState step_state;
  if (state_machine_.phase() == admittance_controller::StopPhase::Requested)
  {
    // 第一次停止只建立停止计划并推进一个周期；尚未写入，不提交正式状态。
    if (!start_stop_profile(detail))
    {
      return false;
    }
    step_state = stop_state_;
  }
  else
  {
    if (
      !stop_state_.active || stop_state_.stop_id != stop_runtime_.stop_id)
    {
      detail.reason = admittance_controller::StopReason::StopNotAvailable;
      detail.status = admittance_controller::CheckStatus::NotReady;
      return false;
    }
    step_state = stop_state_;
  }

  admittance_controller::StopGeneratorInput input;
  input.num_joints = joint_count;
  input.position = command_history_.position.data();
  input.velocity = command_history_.velocity.data();
  input.lower = stop_lower_.data();
  input.upper = stop_upper_.data();
  input.deceleration = stop_deceleration_.data();
  input.position_margin = stop_position_margin_.data();
  input.acceleration_limit =
    limits_.max_acceleration.size() == joint_count
    ? limits_.max_acceleration.data()
    : nullptr;
  input.history_valid = command_history_.valid;
  input.velocity_valid = command_history_.velocity_valid;

  admittance_controller::StopGeneratorOutput output;
  output.position = stop_positions_.data();
  output.velocity = stop_velocities_.data();
  output.acceleration = stop_accelerations_.data();
  output.target_position = stop_target_position_.data();
  const auto result = stop_generator_.step(step_state, input, dt, output);
  if (result != admittance_controller::StopGeneratorResult::Ok)
  {
    assign_stop_generator_failure(result, detail);
    return false;
  }
  stop_candidate_state_ = output.next_state;
  stop_candidate_complete_ = output.profile_complete;
  stop_candidate_ready_ = true;
  return true;
}

bool JtacCore::commit_stop_candidate()
{
  if (!stop_candidate_ready_)
  {
    return false;
  }
  stop_state_ = stop_candidate_state_;
  if (stop_candidate_complete_ && !stop_runtime_.command_complete)
  {
    // 只有停止曲线最后一条命令已经成功写入，才锁存终点并开始反馈确认。
    stop_runtime_.command_complete = true;
    stop_runtime_.endpoint_valid = true;
    std::copy(
      last_written_positions_.begin(), last_written_positions_.end(),
      stop_endpoint_position_.begin());
    stop_runtime_.feedback_settled = false;
    stop_runtime_.confirm_count = 0;
    stop_runtime_.settle_elapsed = 0.0;
  }
  stop_candidate_ready_ = false;
  return true;
}

bool JtacCore::confirm_stop_feedback(
  double dt, admittance_controller::FaultDetail & detail)
{
  detail = admittance_controller::FaultDetail{};
  const size_t joint_count = joint_names_.size();
  const auto reset_settle = [this]() {
      if (
        stop_runtime_.settle_elapsed > 0.0 ||
        stop_runtime_.confirm_count > 0)
      {
        ++stop_runtime_.settle_reset_count;
      }
      stop_runtime_.confirm_count = 0;
      stop_runtime_.settle_elapsed = 0.0;
    };

  // 命令侧完成只是反馈确认的前置条件，绝不能直接令停止确认成立。
  if (!stop_runtime_.command_complete || !stop_runtime_.endpoint_valid)
  {
    stop_runtime_.feedback_settled = false;
    reset_settle();
    return false;
  }
  if (
    feedback_.size() != joint_count ||
    actual_velocities_.size() != joint_count ||
    last_written_positions_.size() != joint_count ||
    stop_endpoint_position_.size() != joint_count ||
    velocity_source_ == VelocitySource::Unavailable)
  {
    // 没有可用的速度/位置反馈就没有停止证据；缺速度时不能用零替代。
    stop_runtime_.feedback_settled = false;
    reset_settle();
    detail.reason = admittance_controller::StopReason::InvalidInput;
    detail.status = admittance_controller::CheckStatus::InputError;
    return false;
  }

  bool satisfied = true;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    if (
      !std::isfinite(feedback_[joint]) ||
      !std::isfinite(actual_velocities_[joint]) ||
      !std::isfinite(stop_endpoint_position_[joint]) ||
      !std::isfinite(last_written_positions_[joint]))
    {
      detail.reason = admittance_controller::StopReason::InvalidInput;
      detail.status = admittance_controller::CheckStatus::InputError;
      detail.joint = static_cast<int>(joint);
      satisfied = false;
      break;
    }
    const double speed = std::abs(actual_velocities_[joint]);
    const double endpoint_error =
      std::abs(feedback_[joint] - stop_endpoint_position_[joint]);
    const double following_error =
      std::abs(feedback_[joint] - last_written_positions_[joint]);
    if (speed > stop_velocity_tolerance_[joint])
    {
      detail.reason = admittance_controller::StopReason::StopConfirmationTimeout;
      detail.status = admittance_controller::CheckStatus::NotReady;
      detail.joint = static_cast<int>(joint);
      detail.value = speed;
      detail.limit = stop_velocity_tolerance_[joint];
      satisfied = false;
      break;
    }
    if (endpoint_error > stop_position_tolerance_[joint])
    {
      detail.reason = admittance_controller::StopReason::StopConfirmationTimeout;
      detail.status = admittance_controller::CheckStatus::NotReady;
      detail.joint = static_cast<int>(joint);
      detail.value = endpoint_error;
      detail.limit = stop_position_tolerance_[joint];
      satisfied = false;
      break;
    }
    if (following_error > stop_following_error_[joint])
    {
      detail.reason = admittance_controller::StopReason::StopFollowingError;
      detail.status = admittance_controller::CheckStatus::ConstraintViolation;
      detail.joint = static_cast<int>(joint);
      detail.value = following_error;
      detail.limit = stop_following_error_[joint];
      satisfied = false;
      break;
    }
  }

  stop_runtime_.feedback_settled = satisfied;
  if (satisfied)
  {
    ++stop_runtime_.confirm_count;
    stop_runtime_.settle_elapsed += dt;
  }
  else
  {
    reset_settle();
  }

  if (
    satisfied &&
    stop_runtime_.settle_elapsed + 1e-12 >= stop_settle_duration_)
  {
    stop_runtime_.confirmed = true;
    detail = admittance_controller::FaultDetail{};
    return true;
  }
  return false;
}

void JtacCore::capture_parameter_versions(GoalContext & context) const
{
  context.parameter_version =
    parameter_version_.load(std::memory_order_acquire);
  context.admittance_parameter_version =
    admittance_parameter_version_.load(std::memory_order_acquire);
  context.stop_parameter_version =
    stop_parameter_version_.load(std::memory_order_acquire);
}

ParameterVersions JtacCore::current_parameter_versions() const
{
  return ParameterVersions{
    parameter_version_.load(std::memory_order_acquire),
    admittance_parameter_version_.load(std::memory_order_acquire),
    stop_parameter_version_.load(std::memory_order_acquire)};
}

}  // namespace moon_jtac_controller
