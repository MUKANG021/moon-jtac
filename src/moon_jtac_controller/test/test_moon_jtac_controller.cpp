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

#include <gmock/gmock.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <numeric>
#include <string>
#include <thread>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "jtac_replay_recorder.hpp"
#include "pure_core_goal_harness.hpp"
#include "scripted_command_sink.hpp"
#include "moon_jtac_controller/moon_jtac_controller.hpp"
#include "moon_jtac_controller/ros_conversions.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"
#include "rcutils/logging.h"

namespace
{
std::atomic<size_t> g_allocations{0};
// 只统计测试主线程（也就是直接调用 update() 的线程）的分配。
// ROS/DDS 后台线程的偶发分配不属于实时控制路径，不能污染实时性断言。
thread_local bool g_count_allocations = false;
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

/// 统计所有实际输出的日志消息；用于证明实时周期只提交诊断事件、
/// 不直接调用 ROS 日志。
std::atomic<int> g_log_messages{0};
void counting_log_output(
  const rcutils_log_location_t * /*location*/, int /*severity*/,
  const char * /*name*/, rcutils_time_point_value_t /*timestamp*/,
  const char * /*format*/, va_list * /*args*/)
{
  g_log_messages.fetch_add(1, std::memory_order_relaxed);
}
}  // namespace

void * operator new(std::size_t size)
{
  if (g_count_allocations)
  {
    g_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  if (void * pointer = std::malloc(size == 0 ? 1 : size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void operator delete(void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete(void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

void * operator new[](std::size_t size)
{
  if (g_count_allocations)
  {
    g_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  if (void * pointer = std::malloc(size == 0 ? 1 : size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void operator delete[](void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete[](void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

namespace
{
/// 测试注入的导纳实现：记录控制器传入的参考/当前状态/测量力，
/// 并按固定修正生成候选。真实导纳公式由 admittance_controller 的测试覆盖。
class FakeAdmittanceInput : public moon_jtac_controller::AdmittanceInput
{
public:
  bool configure(size_t /*num_joints*/) override
  {
    ++configure_count;
    // 与 AdmittanceRule::configure 一致：重新配置清空运行期状态，但保留
    // 参数版本。用计数模拟“旧积分/候选不得跨 configure 恢复”。
    prepare_count = 0;
    commit_count = 0;
    discard_count = 0;
    reset_count = 0;
    last_hold.clear();
    return true;
  }

  void update_parameters() override
  {
    ++update_parameters_count;
    ++parameter_version_value;
  }

  uint64_t parameter_version() const override { return parameter_version_value; }

  const std::string & ft_sensor_name() const override
  {
    static const std::string empty;
    return empty;
  }

  bool reset_for_hold(const std::vector<double> & hold_reference) override
  {
    ++reset_count;
    last_hold = hold_reference;
    return true;
  }

  admittance_controller::StopReason prepare(
    const moon_jtac_controller::AdmittanceCycleInput & input, double /*dt*/,
    moon_jtac_controller::AdmittanceCandidateCommand & candidate) override
  {
    ++prepare_count;
    const auto copy_to_point =
      [](const Eigen::VectorXd & positions, const Eigen::VectorXd & velocities,
         const Eigen::VectorXd & accelerations) {
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions.assign(positions.data(), positions.data() + positions.size());
        point.velocities.assign(velocities.data(), velocities.data() + velocities.size());
        point.accelerations.assign(
          accelerations.data(), accelerations.data() + accelerations.size());
        return point;
      };
    last_current = copy_to_point(
      input.current_joint_positions, input.current_joint_positions,
      input.current_joint_positions);
    last_reference = copy_to_point(
      input.reference_joint_positions, input.reference_joint_velocities,
      input.reference_joint_accelerations);
    last_wrench = geometry_msgs::msg::Wrench{};
    last_wrench.force.x = input.measured_wrench[0];
    last_wrench.force.y = input.measured_wrench[1];
    last_wrench.force.z = input.measured_wrench[2];
    last_wrench.torque.x = input.measured_wrench[3];
    last_wrench.torque.y = input.measured_wrench[4];
    last_wrench.torque.z = input.measured_wrench[5];
    if (!wrench_valid || !transform_valid)
    {
      // 真实 AdmittanceRule 在力输入或外部变换不可用时拒绝准备；测试注入
      // 用同一原因表达，并由快照中的 valid 标志记录具体是哪一路失效。
      detail.reason = admittance_controller::StopReason::FtInputInvalid;
      detail.status = admittance_controller::CheckStatus::NotReady;
      return detail.reason;
    }
    if (fail_prepare)
    {
      detail.reason = admittance_controller::StopReason::NumericalFailure;
      detail.status = admittance_controller::CheckStatus::InputError;
      return detail.reason;
    }
    if (
      candidate.positions.size() != input.reference_joint_positions.size() ||
      candidate.velocities.size() != input.reference_joint_velocities.size() ||
      candidate.accelerations.size() != input.reference_joint_accelerations.size())
    {
      detail.reason = admittance_controller::StopReason::InvalidInput;
      detail.status = admittance_controller::CheckStatus::InputError;
      return detail.reason;
    }
    candidate.positions = input.reference_joint_positions;
    candidate.velocities = input.reference_joint_velocities;
    candidate.accelerations = input.reference_joint_accelerations;
    if (candidate.positions.size() > 0)
    {
      candidate.positions[0] += correction_position;
      candidate.velocities[0] += correction_velocity;
      candidate.accelerations[0] += correction_acceleration;
    }
    return admittance_controller::StopReason::None;
  }

  bool commit_candidate() override
  {
    ++commit_count;
    return true;
  }

  void discard_candidate() override { ++discard_count; }

  const admittance_controller::FaultDetail & last_fault_detail() const override
  {
    return detail;
  }

  void last_wrench_sample(
    moon_jtac_controller::AdmittanceWrenchSample & sample) const override
  {
    sample = moon_jtac_controller::AdmittanceWrenchSample{};
    sample.raw_valid = wrench_valid;
    sample.compensated_valid = wrench_valid;
    sample.raw = {last_wrench.force.x, last_wrench.force.y, last_wrench.force.z,
      last_wrench.torque.x, last_wrench.torque.y, last_wrench.torque.z};
    sample.compensated = sample.raw;
  }

  void last_transform(
    moon_jtac_controller::AdmittanceTransformSample & sample) const override
  {
    sample = moon_jtac_controller::AdmittanceTransformSample{};
    sample.required = true;
    sample.valid = transform_valid;
  }

  const std::string & raw_wrench_frame() const override
  {
    static const std::string frame = "fake_ft_link";
    return frame;
  }

  const std::string & compensated_wrench_frame() const override
  {
    static const std::string frame = "fake_base_link";
    return frame;
  }

  int configure_count = 0;
  int update_parameters_count = 0;
  int reset_count = 0;
  uint64_t parameter_version_value = 0;
  int prepare_count = 0;
  int commit_count = 0;
  int discard_count = 0;
  bool fail_prepare = false;
  bool wrench_valid = true;
  bool transform_valid = true;
  double correction_position = 0.001;
  double correction_velocity = 0.002;
  double correction_acceleration = 0.003;
  std::vector<double> last_hold;
  trajectory_msgs::msg::JointTrajectoryPoint last_reference;
  trajectory_msgs::msg::JointTrajectoryPoint last_current;
  geometry_msgs::msg::Wrench last_wrench;
  admittance_controller::FaultDetail detail;
};

std::shared_ptr<FollowJointTrajectory::Goal> make_valid_goal()
{
  auto goal = std::make_shared<FollowJointTrajectory::Goal>();
  goal->trajectory.joint_names = {"joint1", "joint2"};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {0.1, 0.2};
  point.velocities = {0.0, 0.0};
  point.time_from_start.sec = 0;
  goal->trajectory.points.push_back(point);
  point.positions = {0.5, 0.6};
  // 第一版在接收阶段拒绝非零末端速度；合法目标必须以接近零的速度结束。
  point.velocities = {0.0, 0.0};
  point.time_from_start.sec = 2;
  goal->trajectory.points.push_back(point);
  return goal;
}

class TestableMoonJtacController : public moon_jtac_controller::MoonJtacController
{
public:
  using PendingGoal = moon_jtac_controller::PendingGoal;
  using PendingCancel = moon_jtac_controller::PendingCancel;

  void use_scripted_command_sink(bool enabled)
  {
    use_scripted_sink = enabled;
    if (enabled)
    {
      scripted_sink_.set_fallback(MoonJtacController::command_sink());
    }
    else
    {
      scripted_sink_.clear();
    }
  }

  jtac_test::ScriptedCommandSink & scripted_sink_for_test()
  {
    return scripted_sink_;
  }

  moon_jtac_controller::CommandSink & ros_command_sink_for_test()
  {
    return MoonJtacController::command_sink();
  }

  bool use_fake_admittance = false;
  FakeAdmittanceInput * fake_admittance = nullptr;

  admittance_controller::ExecutionState state() const
  {
    return core_.state_machine_.state();
  }

  admittance_controller::StopPhase stop_phase() const
  {
    return core_.state_machine_.phase();
  }

  bool stop_configured() const { return core_.stop_configured_; }

  double stop_settle_duration() const { return core_.stop_settle_duration_; }

  const std::vector<double> & stop_deceleration() const
  {
    return core_.stop_deceleration_;
  }

  const moon_jtac_controller::StopRuntime & stop_runtime() const
  {
    return core_.stop_runtime_;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_for_test() const
  {
    return get_node();
  }

  bool deactivate_for_test()
  {
    return on_deactivate(rclcpp_lifecycle::State()) ==
           controller_interface::CallbackReturn::SUCCESS;
  }

  bool activate_for_test()
  {
    return on_activate(rclcpp_lifecycle::State()) ==
           controller_interface::CallbackReturn::SUCCESS;
  }

  const std::vector<double> & hold_positions() const { return core_.hold_positions_; }

  /// 绕过 Action 服务器，直接向目标账本注入一个已准备目标并启动；
  /// 仅用于验证实时路径，所有准备和分配都在调用前完成。
  bool inject_running_goal(
    double command_upper_limit = std::numeric_limits<double>::infinity(),
    double duration = 2.0, double position_delta = 0.4,
    double end_velocity = 0.0, bool with_midpoint = false,
    double command_velocity_limit = std::numeric_limits<double>::infinity())
  {
    const auto set_time = [](trajectory_msgs::msg::JointTrajectoryPoint & target,
                             double seconds) {
        const int64_t ns = static_cast<int64_t>(std::llround(seconds * 1e9));
        target.time_from_start.sec = static_cast<int32_t>(ns / 1000000000LL);
        target.time_from_start.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
      };
    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.joint_names = joint_names_;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.1, 0.2};
    point.velocities = {0.0, 0.0};
    set_time(point, 0.0);
    trajectory.points.push_back(point);
    if (with_midpoint)
    {
      // 增加一个内部路点，用于验证段切换不会重置导纳积分。
      point.positions = {
        0.1 + 0.5 * position_delta, 0.2 + 0.5 * position_delta};
      point.velocities = {0.0, 0.0};
      set_time(point, 0.5 * duration);
      trajectory.points.push_back(point);
    }
    point.positions = {0.1 + position_delta, 0.2 + position_delta};
    point.velocities = {end_velocity, end_velocity};
    set_time(point, duration);
    trajectory.points.push_back(point);

    moon_jtac_controller::PreparedTrajectory prepared;
    moon_jtac_controller::TrajectoryValidationError error;
    moon_jtac_controller::TrajectoryRequest request;
    moon_jtac_controller::ConversionError conversion_error;
    static_cast<void>(moon_jtac_controller::trajectory_request_from_ros(
        trajectory, 0, request, conversion_error));
    if (!core_.validator_.validate(request, joint_names_, core_.limits_, prepared, error))
    {
      return false;
    }
    moon_jtac_controller::GoalContext context;
    context.goal_id = 1;
    context.execution_generation = 1;
    context.trajectory_slot = 1;
    context.phase = moon_jtac_controller::GoalPhase::Pending;
    context.trajectory = std::move(prepared);
    capture_parameter_versions(context);
    if (!moon_jtac_controller::build_tolerance_snapshot(
          request, joint_names_, core_.tolerance_defaults_, core_.continuous_joints_,
          context.tolerances, error))
    {
      return false;
    }
    const size_t slot = core_.goal_ledger_.admit(context);
    if (slot == moon_jtac_controller::GoalLedger::kInvalidSlot)
    {
      return false;
    }
    core_.current_goal_slot_ = slot;
    core_.current_trajectory_slot_ = 1;
    // 测试注入绕过 6.8 的首点前过渡：把命令基准同步到轨迹首点，模拟已完成的起点衔接。
    const std::vector<double> start_positions = {0.1, 0.2};
    core_.last_written_positions_ = start_positions;
    core_.hold_positions_ = start_positions;
    core_.last_commanded_.position = start_positions;
    core_.last_commanded_.velocity.assign(joint_names_.size(), 0.0);
    core_.last_commanded_.acceleration.assign(joint_names_.size(), 0.0);
    core_.last_commanded_.position_available = true;
    core_.last_commanded_.velocity_available = true;
    core_.last_commanded_.acceleration_available = true;
    admittance_controller::establish_command_history_baseline(
      core_.command_history_, start_positions, joint_names_.size(), true);
    if (std::isfinite(command_upper_limit))
    {
      // 命令上限与停止边界必须来自同一份约束；否则制动可行性会按更宽的
      // 停止边界通过，随后最终命令检查才拒绝，停止也会越过同一上限。
      core_.command_limits_[0].runtime_upper = command_upper_limit;
      if (core_.stop_upper_.size() == joint_names_.size())
      {
        core_.stop_upper_[0] = command_upper_limit;
      }
    }
    if (std::isfinite(command_velocity_limit))
    {
      // 速度上限只影响最终命令检查，不妨碍制动可行性（位置边界仍然充足）。
      core_.command_limits_[0].velocity_check_enabled = true;
      core_.command_limits_[0].velocity_limited = true;
      core_.command_limits_[0].max_velocity = command_velocity_limit;
    }
    if (
      core_.admittance_input_ != nullptr &&
      !core_.admittance_input_->reset_for_hold(start_positions))
    {
      return false;
    }
    if (!core_.goal_ledger_.start(slot))
    {
      return false;
    }
    admittance_controller::TransitionConditions conditions;
    conditions.reference_synced = true;
    conditions.blocking_fault = false;
    core_.state_machine_.handle(
      admittance_controller::ExecutionEvent::StartRequested, conditions);
    core_.goal_active_.store(true);
    return core_.state_machine_.state() == admittance_controller::ExecutionState::Running;
  }

  bool inject_pending_goal(
    int64_t start_time_ns, const std::vector<double> & start_position)
  {
    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.joint_names = joint_names_;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.1, 0.2};
    point.velocities = {0.0, 0.0};
    point.time_from_start.sec = 0;
    trajectory.points.push_back(point);
    point.positions = {0.5, 0.6};
    point.velocities = {0.0, 0.0};
    point.time_from_start.sec = 2;
    trajectory.points.push_back(point);

    moon_jtac_controller::TrajectoryStartState start;
    start.position = start_position;
    start.velocity.assign(joint_names_.size(), 0.0);
    start.acceleration.assign(joint_names_.size(), 0.0);
    start.position_tolerance = core_.start_position_tolerance_;
    start.velocity_tolerance = core_.start_velocity_tolerance_;

    moon_jtac_controller::PreparedTrajectory prepared;
    moon_jtac_controller::TrajectoryValidationError error;
    moon_jtac_controller::TrajectoryRequest request;
    moon_jtac_controller::ConversionError conversion_error;
    static_cast<void>(moon_jtac_controller::trajectory_request_from_ros(
        trajectory, 0, request, conversion_error));
    if (!core_.validator_.validate(
          request, joint_names_, core_.limits_, prepared, error, &start))
    {
      return false;
    }
    moon_jtac_controller::GoalContext context;
    context.goal_id = 1;
    context.execution_generation = 1;
    context.trajectory_slot = 1;
    context.phase = moon_jtac_controller::GoalPhase::Pending;
    context.trajectory = std::move(prepared);
    capture_parameter_versions(context);
    context.start_time_ns = start_time_ns;
    context.start_position = start.position;
    context.start_velocity = start.velocity;
    context.prepared_execution_state =
      static_cast<int32_t>(core_.state_machine_.state());
    if (!moon_jtac_controller::build_tolerance_snapshot(
          request, joint_names_, core_.tolerance_defaults_, core_.continuous_joints_,
          context.tolerances, error))
    {
      return false;
    }
    const size_t slot = core_.goal_ledger_.admit(context);
    if (slot == moon_jtac_controller::GoalLedger::kInvalidSlot)
    {
      return false;
    }
    goal_handles_[slot].reset();
    PendingGoal pending;
    pending.slot = slot;
    pending.goal_id = context.goal_id;
    pending.execution_generation = context.execution_generation;
    pending.request_sequence = core_.next_request_sequence_++;
    if (!core_.goal_ledger_.publish_pending(slot, pending.request_sequence))
    {
      return false;
    }
    core_.goal_active_.store(true);
    pending_goal_.writeFromNonRT(pending);
    return true;
  }

  size_t ready_result_count() const
  {
    size_t count = 0;
    for (size_t slot = 0; slot < moon_jtac_controller::GoalLedger::kSlotCount; ++slot)
    {
      if (core_.goal_ledger_.is_ready(slot))
      {
        ++count;
      }
    }
    return count;
  }

  moon_jtac_controller::AdmittanceInput * admittance_input_for_test()
  {
    return core_.admittance_input_.get();
  }

  size_t pending_result_count_for_test() const
  {
    return core_.goal_ledger_.pending_result_count();
  }

  /// 测试注入目标没有真实 Action handle；模拟发送成功后释放结果槽位，
  /// 使生命周期测试可以继续重新激活/配置。
  void acknowledge_pending_results_for_test()
  {
    moon_jtac_controller::GoalLedger::ResultReceipt receipt;
    while (core_.goal_ledger_.take_ready(receipt))
    {
      const size_t slot = receipt.slot;
      goal_handles_[slot].reset();
      core_.final_feedback_slots_[slot] = moon_jtac_controller::GoalFeedbackSnapshot{};
      core_.final_feedback_sequences_[slot].store(0, std::memory_order_release);
      core_.last_published_final_sequence_[slot] = 0;
      if (!core_.goal_ledger_.acknowledge_result(receipt))
      {
        break;
      }
    }
    core_.goal_active_.store(false, std::memory_order_release);
  }

  bool goal_handle_present_for_test(size_t slot) const
  {
    return slot < goal_handles_.size() && goal_handles_[slot] != nullptr;
  }

  std::shared_ptr<GoalHandle> take_goal_handle_for_test(size_t slot)
  {
    if (slot >= goal_handles_.size())
    {
      return nullptr;
    }
    auto handle = goal_handles_[slot];
    goal_handles_[slot].reset();
    return handle;
  }

  void restore_goal_handle_for_test(
    size_t slot, const std::shared_ptr<GoalHandle> & handle)
  {
    if (slot < goal_handles_.size())
    {
      goal_handles_[slot] = handle;
    }
  }

  bool cleanup_pending_for_test() const { return cleanup_pending_; }
  bool completion_timer_alive_for_test() const { return completion_timer_ != nullptr; }
  bool action_server_alive_for_test() const { return action_server_ != nullptr; }
  bool configured_for_test() const { return core_.configured(); }
  uint64_t lifecycle_generation_for_test() const { return lifecycle_generation_; }
  void run_completion_tick_for_test(uint64_t generation)
  {
    completion_timer_tick(generation);
  }
  size_t active_slot_for_test() const { return core_.goal_ledger_.active_slot(); }
  void finish_pending_cleanup_for_test()
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    finish_pending_cleanup_locked();
  }
  void handle_accepted_for_test(const std::shared_ptr<GoalHandle> & handle)
  {
    handle_accepted(handle);
  }
  size_t goal_slot_for_uuid_for_test(const rclcpp_action::GoalUUID & uuid) const
  {
    return core_.goal_ledger_.find_by_uuid(uuid);
  }

  rclcpp_action::GoalResponse goal_response_for_test(
    std::shared_ptr<const FollowJointTrajectory::Goal> goal)
  {
    return handle_goal(rclcpp_action::GoalUUID{}, std::move(goal));
  }

  bool goal_active_for_test() const { return core_.goal_active_.load(); }

  double active_trajectory_time() const
  {
    const size_t slot = core_.goal_ledger_.active_slot();
    const auto * context = core_.goal_ledger_.context(slot);
    return context == nullptr ? 0.0 : context->trajectory_time;
  }

  size_t active_segment_index() const
  {
    const size_t slot = core_.goal_ledger_.active_slot();
    const auto * context = core_.goal_ledger_.context(slot);
    return context == nullptr ? 0 : context->segment_index;
  }

  void bump_parameter_version_for_test()
  {
    core_.parameter_version_.fetch_add(1, std::memory_order_release);
  }

  void bump_admittance_parameter_version_for_test()
  {
    core_.admittance_parameter_version_.fetch_add(1, std::memory_order_release);
  }

  void bump_stop_parameter_version_for_test()
  {
    core_.stop_parameter_version_.fetch_add(1, std::memory_order_release);
  }

  uint64_t motion_parameter_version_for_test() const
  {
    return core_.parameter_version_.load(std::memory_order_acquire);
  }

  uint64_t admittance_parameter_version_for_test() const
  {
    return core_.admittance_parameter_version_.load(std::memory_order_acquire);
  }

  uint64_t stop_parameter_version_for_test() const
  {
    return core_.stop_parameter_version_.load(std::memory_order_acquire);
  }

  uint64_t last_consumed_request_for_test() const { return core_.last_consumed_request_; }

  uint64_t next_request_sequence_for_test() const { return core_.next_request_sequence_; }

  uint64_t last_consumed_cancel_for_test() const { return core_.last_consumed_cancel_; }

  uint64_t next_cancel_sequence_for_test() const { return core_.next_cancel_sequence_; }

  bool current_goal_start_time_for_test(int64_t & start_time_ns) const
  {
    const auto * context = core_.goal_ledger_.context(core_.goal_ledger_.active_slot());
    if (context == nullptr)
    {
      return false;
    }
    start_time_ns = context->start_time_ns;
    return true;
  }

  bool pending_goal_for_test(
    uint64_t & goal_id, uint64_t & request_sequence, int64_t & start_time_ns) const
  {
    const PendingGoal * pending = pending_goal_.readFromNonRT();
    if (pending == nullptr)
    {
      return false;
    }
    const auto * context = core_.goal_ledger_.context(pending->slot);
    if (context == nullptr)
    {
      return false;
    }
    goal_id = pending->goal_id;
    request_sequence = pending->request_sequence;
    start_time_ns = context->start_time_ns;
    return true;
  }

  void begin_replay_capture()
  {
    replay_capture_ = true;
    replay_write_count_ = 0;
    replay_check_count_ = 0;
  }

  /// 9.1 观察：本周期实际使用的名义参考、候选、最后接受命令与正式历史。
  /// nominal_source 来自本周期 trace，避免用周期结束后的目标阶段倒推。
  jtac_replay::JointObservation replay_joint_observation_for_test(
    uint8_t nominal_source) const
  {
    jtac_replay::JointObservation observation;
    const size_t joint_count = joint_names_.size();
    observation.joint_count =
      std::min(joint_count, jtac_replay::kMaxJoints);
    observation.nominal_source = nominal_source;
    if (
      nominal_source == 2 && core_.endpoint_positions_.size() == joint_count &&
      core_.endpoint_velocities_.size() == joint_count &&
      core_.zero_velocity_.size() == joint_count)
    {
      observation.nominal_valid = true;
      std::copy_n(
        core_.endpoint_positions_.begin(), observation.joint_count,
        observation.nominal_position.begin());
      std::copy_n(
        core_.endpoint_velocities_.begin(), observation.joint_count,
        observation.nominal_velocity.begin());
      std::copy_n(
        core_.zero_velocity_.begin(), observation.joint_count,
        observation.nominal_acceleration.begin());
    }
    else if (
      nominal_source == 1 &&
      core_.reference_positions_.size() == joint_count &&
      core_.reference_velocities_.size() == joint_count &&
      core_.reference_accelerations_.size() == joint_count)
    {
      observation.nominal_valid = true;
      std::copy_n(
        core_.reference_positions_.begin(), observation.joint_count,
        observation.nominal_position.begin());
      std::copy_n(
        core_.reference_velocities_.begin(), observation.joint_count,
        observation.nominal_velocity.begin());
      std::copy_n(
        core_.reference_accelerations_.begin(), observation.joint_count,
        observation.nominal_acceleration.begin());
    }
    if (
      core_.admittance_candidate_prepared_ &&
      core_.admittance_candidate_.position.size() == joint_count &&
      core_.admittance_candidate_.velocity.size() == joint_count &&
      core_.admittance_candidate_.acceleration.size() == joint_count)
    {
      observation.candidate_valid = true;
      std::copy_n(
        core_.admittance_candidate_.position.begin(), observation.joint_count,
        observation.candidate_position.begin());
      std::copy_n(
        core_.admittance_candidate_.velocity.begin(), observation.joint_count,
        observation.candidate_velocity.begin());
      std::copy_n(
        core_.admittance_candidate_.acceleration.begin(), observation.joint_count,
        observation.candidate_acceleration.begin());
    }
    if (
      core_.last_commanded_.position.size() == joint_count &&
      core_.last_commanded_.velocity.size() == joint_count &&
      core_.last_commanded_.acceleration.size() == joint_count)
    {
      observation.command_valid = true;
      std::copy_n(
        core_.last_commanded_.position.begin(), observation.joint_count,
        observation.command_position.begin());
      std::copy_n(
        core_.last_commanded_.velocity.begin(), observation.joint_count,
        observation.command_velocity.begin());
      std::copy_n(
        core_.last_commanded_.acceleration.begin(), observation.joint_count,
        observation.command_acceleration.begin());
    }
    if (
      core_.command_history_.position.size() == joint_count &&
      core_.command_history_.velocity.size() == joint_count)
    {
      observation.history_valid = core_.command_history_.valid;
      observation.history_velocity_valid =
        core_.command_history_.velocity_valid;
      std::copy_n(
        core_.command_history_.position.begin(), observation.joint_count,
        observation.history_position.begin());
      std::copy_n(
        core_.command_history_.velocity.begin(), observation.joint_count,
        observation.history_velocity.begin());
    }
    return observation;
  }

  bool replay_filter_committed_for_test() const
  {
    return core_.wrench_sample_fresh_ &&
           core_.wrench_sample_.compensated_valid;
  }

  bool replay_candidate_prepared_for_test() const
  {
    return core_.admittance_candidate_prepared_;
  }

  const admittance_controller::CommandHistory & command_history_for_test() const
  {
    return core_.command_history_;
  }

  const admittance_controller::JointCommand & last_commanded_for_test() const
  {
    return core_.last_commanded_;
  }

  rclcpp::QoS parameter_status_qos_for_test() const
  {
    return parameter_status_publisher_->get_actual_qos();
  }

  rclcpp::QoS diagnostic_status_qos_for_test() const
  {
    return diagnostic_status_publisher_->get_actual_qos();
  }

  rclcpp::QoS configuration_status_qos_for_test() const
  {
    return configuration_status_publisher_->get_actual_qos();
  }

  rclcpp::QoS exit_status_qos_for_test() const
  {
    return exit_status_publisher_->get_actual_qos();
  }

  bool current_goal_identity_for_test(
    uint64_t & goal_id, uint64_t & execution_generation,
    uint64_t & request_sequence) const
  {
    const auto * context =
      core_.goal_ledger_.context(core_.current_goal_slot_);
    if (context == nullptr)
    {
      return false;
    }
    goal_id = context->goal_id;
    execution_generation = context->execution_generation;
    request_sequence = context->pending_request_sequence;
    return true;
  }

  size_t replay_write_attempts_for_test(
    jtac_replay::WriteAttempt * output, size_t capacity) const
  {
    const size_t count = std::min(replay_write_count_, capacity);
    for (size_t i = 0; i < count; ++i)
    {
      output[i] = replay_write_attempts_[i];
    }
    return count;
  }

  size_t replay_check_attempts_for_test(
    jtac_replay::CheckAttempt * output, size_t capacity) const
  {
    const size_t count = std::min(replay_check_count_, capacity);
    for (size_t i = 0; i < count; ++i)
    {
      output[i] = replay_check_attempts_[i];
    }
    return count;
  }

  size_t drain_traces_for_test(
    moon_jtac_controller::ExecutionTrace * output, size_t capacity)
  {
    size_t count = 0;
    moon_jtac_controller::ExecutionTrace trace;
    while (count < capacity && trace_buffer_.pop(trace))
    {
      output[count++] = trace;
    }
    return count;
  }

  void repush_traces_for_test(
    const moon_jtac_controller::ExecutionTrace * traces, size_t count)
  {
    for (size_t i = 0; i < count; ++i)
    {
      trace_buffer_.push(traces[i]);
    }
  }

  bool trace_logging_enabled_for_test() const
  {
    return trace_logging_enabled_.load(std::memory_order_acquire);
  }

  double feedback_rate_for_test() const { return feedback_rate_hz_; }

  double diagnostic_rate_for_test() const { return diagnostic_rate_hz_; }

  std_srvs::srv::Trigger::Response::SharedPtr request_stop_and_exit_for_test()
  {
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    handle_stop_and_exit_request(request, response);
    return response;
  }

  static constexpr uint8_t kExitStopping =
    static_cast<uint8_t>(ExitPhase::Stopping);
  static constexpr uint8_t kExitStopped =
    static_cast<uint8_t>(ExitPhase::Stopped);
  static constexpr uint8_t kExitFault =
    static_cast<uint8_t>(ExitPhase::Fault);

  uint8_t exit_phase_for_test() const
  {
    return exit_phase_.load(std::memory_order_acquire);
  }

  bool exit_stop_confirmed_for_test() const
  {
    return exit_stop_confirmed_.load(std::memory_order_acquire);
  }

  void update_exit_state_for_test()
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    update_exit_state_locked();
  }

  const std::string & configuration_name_for_test() const
  {
    return configuration_name_;
  }

  const std::string & configuration_source_for_test() const
  {
    return configuration_source_;
  }

  const std::string & configuration_session_id_for_test() const
  {
    return configuration_session_id_;
  }

  const std::string & configuration_parameter_digest_for_test() const
  {
    return configuration_parameter_digest_;
  }

  std::string configuration_identity_json_for_test() const
  {
    moon_jtac_controller::ConfigurationRecord record;
    record.name = configuration_name_;
    record.source = configuration_source_;
    record.source_digest = configuration_source_digest_;
    record.session_id = configuration_session_id_;
    record.controller = get_node()->get_name();
    record.code_version = configuration_code_version_;
    record.parameter_digest = configuration_parameter_digest_;
    record.fixed_configuration = core_.fixed_configuration_;
    return moon_jtac_controller::configuration_identity_json(record);
  }

  const std::vector<std::pair<std::string, std::string>> &
  configuration_default_tolerances_for_test() const
  {
    return configuration_default_tolerances_;
  }

  bool has_pending_parameter_update_for_test() const
  {
    return pending_motion_parameter_update_.load(std::memory_order_acquire) ||
           pending_stop_parameter_update_.load(std::memory_order_acquire);
  }

  bool apply_pending_parameters_for_test()
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    return apply_admittance_parameters_locked();
  }

  void apply_parameters_if_idle_for_test()
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    apply_parameters_if_idle_locked();
  }

  rcl_interfaces::msg::SetParametersResult set_parameters_for_test(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    return on_parameter_set(parameters);
  }

  void set_runtime_update_flag_for_test(bool value)
  {
    const std::string name =
      "admittance_controller.enable_parameter_update_without_reactivation";
    if (!get_node()->has_parameter(name))
    {
      get_node()->declare_parameter(name, value);
    }
    else
    {
      get_node()->set_parameter(rclcpp::Parameter(name, value));
    }
  }

  /// 按当前活动目标身份排入取消请求；match_identity=false 用于模拟旧目标取消。
  void enqueue_cancel_for_test(bool match_identity = true)
  {
    const size_t slot = core_.goal_ledger_.active_slot();
    auto * context = core_.goal_ledger_.context(slot);
    if (context == nullptr)
    {
      return;
    }
    PendingCancel cancel;
    cancel.slot = slot;
    cancel.goal_id = match_identity ? context->goal_id : context->goal_id + 1000;
    cancel.execution_generation = context->execution_generation;
    cancel.request_sequence = core_.next_cancel_sequence_++;
    pending_cancel_.writeFromNonRT(cancel);
  }

  void release_reserved_goal_for_test()
  {
    const size_t slot = core_.reserved_goal_slot_;
    if (slot != moon_jtac_controller::GoalLedger::kInvalidSlot)
    {
      const auto * context = core_.goal_ledger_.context(slot);
      if (
        context != nullptr &&
        !core_.goal_ledger_.cancel_reservation(
          slot, context->goal_id, context->execution_generation))
      {
        ADD_FAILURE() << "撤销预留失败：槽位 " << slot << " 身份不符或结果已决定";
      }
      core_.reserved_goal_slot_ = moon_jtac_controller::GoalLedger::kInvalidSlot;
      core_.goal_active_.store(false);
    }
  }

  /// 模拟陈旧 pending 请求：槽位不变，但身份与当前上下文不匹配。
  void corrupt_pending_identity_for_test()
  {
    const PendingGoal * pending = pending_goal_.readFromNonRT();
    if (pending == nullptr)
    {
      return;
    }
    PendingGoal stale = *pending;
    stale.goal_id += 1000;
    stale.request_sequence = core_.next_request_sequence_++;
    pending_goal_.writeFromNonRT(stale);
  }

  void deliver_goal_results_for_test() { deliver_goal_results(); }

  /// 在写命令的精确时刻读取账本访问计数：此时 update() 正在使用
  /// 已接管/待接管目标的上下文，未登记的槽位会读到 0。
  struct SlotGuardObservation
  {
    bool valid = false;
    size_t current_slot = moon_jtac_controller::GoalLedger::kInvalidSlot;
    uint32_t current_access = 0;
    size_t pending_slot = moon_jtac_controller::GoalLedger::kInvalidSlot;
    uint32_t pending_access = 0;
  };

  const SlotGuardObservation & write_point_guard_observation() const
  {
    return write_point_guard_observation_;
  }

  /// 清空停止候选缓冲，使下一周期停止生成失败（模拟生成器内部失败）。
  void clear_stop_candidate_buffers_for_test() { core_.stop_positions_.clear(); }

  void publish_traces_for_test()
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    publish_traces_locked();
  }

  bool pop_trace_for_test(moon_jtac_controller::ExecutionTrace & trace)
  {
    return trace_buffer_.pop(trace);
  }

  void clear_traces_for_test()
  {
    moon_jtac_controller::ExecutionTrace trace;
    while (trace_buffer_.pop(trace))
    {
    }
  }

  /// 取出并丢弃全部 trace，返回最新一条（本周期）；不会让队列继续增长。
  bool latest_trace_for_test(moon_jtac_controller::ExecutionTrace & trace)
  {
    moon_jtac_controller::ExecutionTrace current;
    bool found = false;
    while (trace_buffer_.pop(current))
    {
      trace = current;
      found = true;
    }
    return found;
  }

  moon_jtac_controller::GoalContext * active_context_for_test()
  {
    return core_.goal_ledger_.context(core_.goal_ledger_.active_slot());
  }

  uint32_t slot_access_count_for_test(size_t slot) const
  {
    return core_.goal_ledger_.rt_access_count(slot);
  }

  moon_jtac_controller::GoalContext * ready_context_for_test()
  {
    for (size_t slot = 0; slot < moon_jtac_controller::GoalLedger::kSlotCount; ++slot)
    {
      if (core_.goal_ledger_.is_ready(slot))
      {
        return core_.goal_ledger_.context(slot);
      }
    }
    return nullptr;
  }

  bool has_active_goal_for_test() const { return core_.goal_ledger_.has_active_goal(); }

  bool force_endpoint_wait_for_test()
  {
    auto * context = active_context_for_test();
    if (context == nullptr)
    {
      return false;
    }
    context->mark_endpoint_wait();
    return true;
  }

  bool set_active_goal_tolerances_for_test(
    std::vector<control_msgs::msg::JointTolerance> goal_tolerance,
    double goal_time_tolerance)
  {
    auto * context = active_context_for_test();
    if (context == nullptr)
    {
      return false;
    }
    moon_jtac_controller::TrajectoryRequest request;
    request.path_tolerance = context->path_tolerance;
    request.goal_tolerance.reserve(goal_tolerance.size());
    for (const auto & tolerance : goal_tolerance)
    {
      request.goal_tolerance.push_back(
        moon_jtac_controller::joint_tolerance_from_ros(tolerance));
    }
    static_cast<void>(moon_jtac_controller::make_trajectory_time_from_nanoseconds(
      static_cast<int64_t>(std::llround(goal_time_tolerance * 1e9)),
      moon_jtac_controller::TrajectoryTimeKind::Duration,
      request.goal_time_tolerance));
    moon_jtac_controller::TrajectoryToleranceSnapshot snapshot;
    moon_jtac_controller::TrajectoryValidationError error;
    if (!moon_jtac_controller::build_tolerance_snapshot(
          request, joint_names_, core_.tolerance_defaults_, core_.continuous_joints_, snapshot, error))
    {
      return false;
    }
    context->goal_tolerance = request.goal_tolerance;
    context->tolerances = std::move(snapshot);
    return true;
  }

  bool standard_goal_for_test(
    const moon_jtac_controller::GoalContext & context,
    moon_jtac_controller::ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail)
  {
    return core_.standard_goal_satisfied(context, trace, detail);
  }

  bool completion_for_test(
    const moon_jtac_controller::GoalContext & context,
    moon_jtac_controller::ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail)
  {
    return core_.completion_conditions_satisfied(context, trace, detail);
  }

  bool following_for_test(
    const moon_jtac_controller::GoalContext & context,
    moon_jtac_controller::ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail)
  {
    return core_.check_following_protection(context, trace, detail);
  }

  bool path_for_test(
    const moon_jtac_controller::GoalContext & context,
    const std::vector<double> & reference_position,
    const std::vector<double> & reference_velocity,
    moon_jtac_controller::ExecutionTrace & trace,
    admittance_controller::FaultDetail & detail)
  {
    return core_.check_path_tolerance(
      context, reference_position, reference_velocity, trace, detail);
  }

  void set_endpoint_for_test(
    std::vector<double> positions, std::vector<double> velocities)
  {
    core_.endpoint_positions_ = std::move(positions);
    core_.endpoint_velocities_ = std::move(velocities);
  }

  void set_feedback_positions_for_test(std::vector<double> positions)
  {
    core_.feedback_ = std::move(positions);
  }

  void set_actual_velocity_for_test(
    std::vector<double> velocity,
    moon_jtac_controller::VelocitySource source =
      moon_jtac_controller::VelocitySource::Hardware)
  {
    core_.actual_velocities_ = std::move(velocity);
    core_.velocity_source_ = source;
  }

  void set_last_written_for_test(std::vector<double> positions)
  {
    core_.last_written_positions_ = std::move(positions);
  }

  /// 同时收紧停止边界和最终命令位置边界，用于构造“位置仍在范围内，
  /// 但已无法在边界前停止”的场景。
  void set_stop_bounds_for_test(
    std::vector<double> lower, std::vector<double> upper)
  {
    core_.stop_lower_ = lower;
    core_.stop_upper_ = upper;
    for (size_t joint = 0;
      joint < core_.command_limits_.size() && joint < lower.size() && joint < upper.size();
      ++joint)
    {
      core_.command_limits_[joint].position_check_enabled = true;
      core_.command_limits_[joint].position_limited = true;
      core_.command_limits_[joint].runtime_lower = lower[joint];
      core_.command_limits_[joint].runtime_upper = upper[joint];
    }
  }

  moon_jtac_controller::GoalFeedbackSnapshot feedback_snapshot_for_test()
  {
    const auto snapshot = core_.feedback_buffer_.read();
    if (snapshot.sequence >= feedback_test_cache_.sequence)
    {
      feedback_test_cache_ = snapshot;
    }
    return feedback_test_cache_;
  }

  bool feedback_for_test(
    std::vector<double> & desired, std::vector<double> & actual,
    std::vector<double> & error)
  {
    const auto snapshot = feedback_snapshot_for_test();
    if (snapshot.joint_count == 0)
    {
      return false;
    }
    desired.assign(
      snapshot.desired_position.begin(),
      snapshot.desired_position.begin() +
        static_cast<std::ptrdiff_t>(snapshot.joint_count));
    actual.assign(
      snapshot.actual_position.begin(),
      snapshot.actual_position.begin() +
        static_cast<std::ptrdiff_t>(snapshot.joint_count));
    error.assign(
      snapshot.error.begin(),
      snapshot.error.begin() +
        static_cast<std::ptrdiff_t>(snapshot.joint_count));
    return true;
  }

  /// 短时轨迹会带来较大的插值加速度；只放宽接收阶段的加速度上限，
  /// 便于在少量周期内验证末端等待，而不改变运行时命令检查。
  void relax_trajectory_acceleration_for_test(double limit)
  {
    // 短时轨迹的插值加速度同时出现在接收阶段和最终命令字段中；
    // 测试若只放宽其中一处，另一处仍会拒绝同一轨迹。只允许放宽，
    // 不得把先前为了假导纳阶跃设置的更宽上限降回来。
    double effective = limit;
    for (const auto & command_limit : core_.command_limits_)
    {
      if (command_limit.acceleration_check_enabled)
      {
        effective = std::max(effective, command_limit.max_acceleration);
      }
    }
    core_.limits_.max_acceleration.assign(joint_names_.size(), effective);
    for (auto & command_limit : core_.command_limits_)
    {
      command_limit.acceleration_check_enabled = true;
      command_limit.acceleration_limited = true;
      command_limit.max_acceleration =
        std::max(command_limit.max_acceleration, effective);
    }
  }

  /// 同时放宽最终命令加速度检查：用于注入恒定导纳修正的假实现，
  /// 避免常数位置/速度阶跃触发与测试目标无关的加速度拒绝。
  void relax_command_acceleration_for_test(double limit)
  {
    core_.limits_.max_acceleration.assign(joint_names_.size(), limit);
    for (auto & command_limit : core_.command_limits_)
    {
      command_limit.acceleration_check_enabled = true;
      command_limit.acceleration_limited = true;
      command_limit.max_acceleration = limit;
    }
  }

  bool force_hold_for_test()
  {
    core_.return_to_hold();
    return core_.state_machine_.state() == admittance_controller::ExecutionState::Hold;
  }

  bool force_fault_for_test()
  {
    admittance_controller::TransitionConditions conditions;
    conditions.stop_capable = false;
    conditions.blocking_fault = true;
    core_.state_machine_.handle(
      admittance_controller::ExecutionEvent::ComputationFailure, conditions);
    return core_.state_machine_.state() == admittance_controller::ExecutionState::Fault;
  }

  /// 测试强制清理当前活动槽位：未决定结果时撤销预留；已决定结果时按领取
  /// 凭据确认回收，避免测试绕过账本的身份校验。
  void release_active_goal_for_test()
  {
    const size_t slot = core_.goal_ledger_.active_slot();
    if (slot != moon_jtac_controller::GoalLedger::kInvalidSlot)
    {
      goal_handles_[slot].reset();
      const auto * context = core_.goal_ledger_.context(slot);
      if (context != nullptr && context->result_decided())
      {
        moon_jtac_controller::GoalLedger::ResultReceipt receipt;
        while (core_.goal_ledger_.take_ready(receipt))
        {
          if (receipt.slot == slot)
          {
            EXPECT_TRUE(core_.goal_ledger_.acknowledge_result(receipt));
            break;
          }
          EXPECT_TRUE(core_.goal_ledger_.requeue(receipt));
        }
        core_.final_feedback_slots_[slot] = moon_jtac_controller::GoalFeedbackSnapshot{};
        core_.final_feedback_sequences_[slot].store(0, std::memory_order_release);
        core_.last_published_final_sequence_[slot] = 0;
      }
      else if (context != nullptr)
      {
        EXPECT_TRUE(
          core_.goal_ledger_.cancel_reservation(
            slot, context->goal_id, context->execution_generation));
      }
    }
    core_.current_goal_slot_ = moon_jtac_controller::GoalLedger::kInvalidSlot;
    core_.current_trajectory_slot_ = 0;
    core_.goal_active_.store(false);
  }

public:
  struct RecordedWriteAttempt
  {
    bool require_normal_tracking = false;
    bool accepted = false;
    size_t joint_count = 0;
    std::array<double, moon_jtac_controller::kMaxFeedbackJoints> positions{};
    std::array<double, moon_jtac_controller::kMaxFeedbackJoints> velocities{};
    std::array<double, moon_jtac_controller::kMaxFeedbackJoints>
    accelerations{};
  };
  static constexpr size_t kMaxRecordedWriteAttempts = 4;

  bool fail_sampling = false;
  int fail_write_calls = 0;
  bool use_scripted_sink = false;
  jtac_test::ScriptedCommandSink scripted_sink_;
  bool record_write_attempts_ = false;
  std::array<RecordedWriteAttempt, kMaxRecordedWriteAttempts>
  recorded_write_attempts_{};
  size_t recorded_write_attempt_count_ = 0;
  bool replay_capture_ = false;
  std::array<jtac_replay::WriteAttempt, jtac_replay::kMaxWrites>
  replay_write_attempts_{};
  size_t replay_write_count_ = 0;
  std::array<jtac_replay::CheckAttempt, jtac_replay::kMaxChecks>
  replay_check_attempts_{};
  size_t replay_check_count_ = 0;
  moon_jtac_controller::GoalFeedbackSnapshot feedback_test_cache_;
  SlotGuardObservation write_point_guard_observation_;

  bool takeover_verified_for_test() const
  {
    return core_.takeover_stationary_verified_.load(std::memory_order_acquire);
  }

  uint64_t final_feedback_sequence_for_test(size_t slot) const
  {
    return slot < core_.final_feedback_sequences_.size()
      ? core_.final_feedback_sequences_[slot].load(std::memory_order_acquire)
      : 0u;
  }

  moon_jtac_controller::GoalFeedbackSnapshot final_feedback_for_test(size_t slot) const
  {
    return slot < core_.final_feedback_slots_.size()
      ? core_.final_feedback_slots_[slot]
      : moon_jtac_controller::GoalFeedbackSnapshot{};
  }

  void begin_write_attempt_cycle_for_test()
  {
    recorded_write_attempt_count_ = 0;
  }

  bool pop_diagnostic_event_for_test(
    moon_jtac_controller::GoalFeedbackSnapshot & snapshot)
  {
    return core_.diagnostic_events_.pop(snapshot);
  }

  uint64_t diagnostic_event_drops_for_test() const
  {
    return core_.diagnostic_events_.dropped();
  }

  uint64_t diagnostic_events_pending_for_test() const
  {
    return core_.diagnostic_events_.pending();
  }

  moon_jtac_controller::GoalFeedbackSnapshot raw_feedback_snapshot_for_test()
  {
    return core_.feedback_buffer_.read();
  }

  void publish_diagnostic_for_test()
  {
    std::lock_guard<std::mutex> lock(non_realtime_mutex_);
    publish_diagnostic_status_locked();
  }

  bool read_takeover_for_test(
    moon_jtac_controller::TakeoverStateSnapshot & snapshot)
  {
    return core_.read_takeover_state(snapshot);
  }

protected:
  std::unique_ptr<moon_jtac_controller::AdmittanceInput> create_admittance_input() override
  {
    if (!use_fake_admittance)
    {
      return moon_jtac_controller::MoonJtacController::create_admittance_input();
    }
    auto fake = std::make_unique<FakeAdmittanceInput>();
    fake_admittance = fake.get();
    return fake;
  }

  bool sample_reference(
    const moon_jtac_controller::PreparedTrajectory & trajectory, double time,
    size_t & segment_index, bool & at_trajectory_end) override
  {
    if (fail_sampling)
    {
      // 注入采样失败时必须同时让参考有效性失效，避免沿用上一周期状态。
      core_.reference_acceleration_valid_ = false;
      return false;
    }
    return moon_jtac_controller::MoonJtacController::sample_reference(
      trajectory, time, segment_index, at_trajectory_end);
  }

  bool write_checked_command(
    const std::vector<double> & positions, const std::vector<double> & velocities,
    const std::vector<double> & accelerations, double dt,
    bool require_normal_tracking,
    admittance_controller::FaultDetail & detail) override
  {
    // 记录纯检查与接口写入的完整尝试序列。捕获只在本测试子类开启时发生，
    // 仍由生产实现完成检查/写入；这里不改变结果，也不分配内存。
    const size_t index = replay_capture_ ? replay_check_count_ : 0;
    const size_t writes_before = replay_write_count_;
    const uint64_t sink_calls_before = command_sink_calls_;
    const bool accepted = moon_jtac_controller::MoonJtacController::write_checked_command(
      positions, velocities, accelerations, dt, require_normal_tracking, detail);
    if (
      record_write_attempts_ &&
      recorded_write_attempt_count_ < kMaxRecordedWriteAttempts)
    {
      auto & attempt =
        recorded_write_attempts_[recorded_write_attempt_count_++];
      attempt.require_normal_tracking = require_normal_tracking;
      attempt.accepted = accepted;
      attempt.joint_count = std::min(
        positions.size(), moon_jtac_controller::kMaxFeedbackJoints);
      std::copy_n(
        positions.begin(), attempt.joint_count, attempt.positions.begin());
      std::copy_n(
        velocities.begin(), attempt.joint_count, attempt.velocities.begin());
      std::copy_n(
        accelerations.begin(), attempt.joint_count,
        attempt.accelerations.begin());
    }
    if (replay_capture_ && index < replay_check_attempts_.size())
    {
      auto & attempt = replay_check_attempts_[index];
      attempt.index = index;
      attempt.require_normal_tracking = require_normal_tracking;
      attempt.joint_count = std::min(positions.size(), jtac_replay::kMaxJoints);
      std::copy_n(
        positions.begin(), attempt.joint_count, attempt.positions.begin());
      std::copy_n(
        velocities.begin(), attempt.joint_count, attempt.velocities.begin());
      std::copy_n(
        accelerations.begin(), attempt.joint_count,
        attempt.accelerations.begin());
      attempt.accepted = accepted;
      attempt.sink_called = command_sink_calls_ > sink_calls_before;
      if (attempt.sink_called)
      {
        attempt.sink_outcome =
          static_cast<uint8_t>(last_sink_result_.outcome);
        attempt.sink_reason =
          static_cast<int32_t>(last_sink_result_.reason);
      }
      attempt.interface_called = replay_write_count_ > writes_before;
      attempt.interface_accepted =
        attempt.interface_called &&
        replay_write_attempts_[replay_write_count_ - 1].ok;
      attempt.reason = static_cast<int32_t>(detail.reason);
      attempt.status = static_cast<int32_t>(detail.status);
      attempt.constraint = static_cast<int32_t>(detail.constraint);
      attempt.joint = detail.joint;
      attempt.component = detail.component;
      attempt.value = detail.value;
      attempt.limit = detail.limit;
      attempt.allowed_lower = detail.allowed_lower;
      attempt.allowed_upper = detail.allowed_upper;
      attempt.required_space = detail.required_space;
      attempt.remaining_space = detail.remaining_space;
    }
    if (replay_capture_)
    {
      ++replay_check_count_;
    }
    return accepted;
  }

  moon_jtac_controller::CommandSink & command_sink() noexcept override
  {
    return use_scripted_sink ?
           static_cast<moon_jtac_controller::CommandSink &>(scripted_sink_) :
           MoonJtacController::command_sink();
  }

  bool write_joint_positions(
    admittance_controller::BorrowedSpan<const double> positions) override
  {
    // 先记录写点处两个相关槽位的实时访问计数，再尝试实际写入。
    write_point_guard_observation_.valid = true;
    write_point_guard_observation_.current_slot = core_.current_goal_slot_;
    write_point_guard_observation_.current_access =
      core_.current_goal_slot_ == moon_jtac_controller::GoalLedger::kInvalidSlot
      ? 0u
      : core_.goal_ledger_.rt_access_count(core_.current_goal_slot_);
    const PendingGoal * pending = pending_goal_.readFromRT();
    write_point_guard_observation_.pending_slot =
      pending != nullptr
      ? pending->slot
      : moon_jtac_controller::GoalLedger::kInvalidSlot;
    write_point_guard_observation_.pending_access =
      pending != nullptr &&
      pending->slot != moon_jtac_controller::GoalLedger::kInvalidSlot
      ? core_.goal_ledger_.rt_access_count(pending->slot)
      : 0u;
    if (fail_write_calls > 0)
    {
      --fail_write_calls;
      if (replay_capture_ && replay_write_count_ < replay_write_attempts_.size())
      {
        auto & attempt = replay_write_attempts_[replay_write_count_++];
        attempt.joint_count =
          std::min(positions.size, jtac_replay::kMaxJoints);
        std::copy_n(
          positions.data, attempt.joint_count, attempt.positions.begin());
        attempt.ok = false;
      }
      return false;
    }
    const bool ok = moon_jtac_controller::MoonJtacController::write_joint_positions(
      positions);
    if (replay_capture_ && replay_write_count_ < replay_write_attempts_.size())
    {
      auto & attempt = replay_write_attempts_[replay_write_count_++];
      attempt.joint_count = std::min(positions.size, jtac_replay::kMaxJoints);
      std::copy_n(
        positions.data, attempt.joint_count, attempt.positions.begin());
      attempt.ok = ok;
    }
    return ok;
  }
};

/// 测试用控制器与两关节硬件接口夹具。
class MoonControllerRig
{
public:
  /// 单元测试默认保留旧的延迟应用路径；固定配置用例显式设为 true。
  bool fixed_configuration = false;

  bool setup(
    double goal_completion_timeout = 1.0, double control_period_min = 0.0,
    double control_period_max = 0.0, bool enable_admittance = false,
    double default_goal_position_tolerance = 0.01,
    double default_goal_velocity_tolerance = 0.01,
    double default_path_position_tolerance = 0.1,
    double following_position_tolerance = 0.1,
    double completion_position_tolerance = 0.02,
    double completion_velocity_tolerance = 0.01,
    const std::string & node_name = "test_moon_jtac_controller",
    const std::string & action_name = "~/follow_joint_trajectory",
    bool stop_available = true, double stop_deceleration = 1.9,
    double stop_settle_duration = 0.0, double stop_timeout = 1.0,
    double stopped_velocity_tolerance = 1e-3,
    double stop_position_tolerance = 1e-3,
    bool provide_velocity_state = true,
    const std::string & configuration_name = "测试配置",
    const std::string & configuration_source =
      "tests/test_moon_jtac_controller.cpp#arms.test",
    const std::string & configuration_record_dir = "",
    bool provide_ft_interfaces = false,
    const std::vector<rclcpp::Parameter> & extra_parameters = {})
  {
    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(false);
    options.automatically_declare_parameters_from_overrides(true);
    const std::vector<std::string> state_interface_names =
      provide_velocity_state
      ? std::vector<std::string>{"position", "velocity"}
      : std::vector<std::string>{"position"};
    std::vector<rclcpp::Parameter> parameter_overrides{
      rclcpp::Parameter("joints", std::vector<std::string>{"joint1", "joint2"}),
       rclcpp::Parameter("command_interfaces", std::vector<std::string>{"position"}),
       rclcpp::Parameter("state_interfaces", state_interface_names),
       rclcpp::Parameter("action_name", action_name),
       rclcpp::Parameter("position_min", std::vector<double>{-3.0, -3.0}),
       rclcpp::Parameter("position_max", std::vector<double>{3.0, 3.0}),
       rclcpp::Parameter("max_velocity", std::vector<double>{1.0, 1.0}),
       rclcpp::Parameter("max_acceleration", std::vector<double>{2.0, 2.0}),
       rclcpp::Parameter("goal_completion_timeout", goal_completion_timeout),
       rclcpp::Parameter("control_period.min", control_period_min),
       rclcpp::Parameter("control_period.max", control_period_max),
       rclcpp::Parameter("enable_admittance", enable_admittance),
       rclcpp::Parameter("fixed_configuration", fixed_configuration),
       rclcpp::Parameter("configuration_name", configuration_name),
       rclcpp::Parameter("configuration_source", configuration_source),
       rclcpp::Parameter("configuration_record_dir", configuration_record_dir),
       rclcpp::Parameter(
         "default_goal_position_tolerance", default_goal_position_tolerance),
       rclcpp::Parameter(
         "default_goal_velocity_tolerance", default_goal_velocity_tolerance),
       rclcpp::Parameter(
         "default_path_position_tolerance", default_path_position_tolerance),
       rclcpp::Parameter(
         "following_position_tolerance", following_position_tolerance),
       rclcpp::Parameter(
         "completion_position_tolerance", completion_position_tolerance),
       rclcpp::Parameter(
         "completion_velocity_tolerance", completion_velocity_tolerance),
       // 受控停止是显式能力：测试默认启用，停止减速度取值保证在少量周期内完成。
       rclcpp::Parameter(
         "stop.stop_deceleration",
         stop_available
           ? std::vector<double>{stop_deceleration, stop_deceleration}
           : std::vector<double>{}),
       rclcpp::Parameter(
         "stop.stopped_velocity_tolerance",
         std::vector<double>{stopped_velocity_tolerance, stopped_velocity_tolerance}),
       rclcpp::Parameter(
         "stop.stop_position_tolerance",
         std::vector<double>{stop_position_tolerance, stop_position_tolerance}),
       rclcpp::Parameter(
         "stop.stop_settle_duration", stop_settle_duration),
       rclcpp::Parameter("stop.stop_timeout", stop_timeout)};
    parameter_overrides.insert(
      parameter_overrides.end(), extra_parameters.begin(), extra_parameters.end());
    options.parameter_overrides(parameter_overrides);
    if (controller.init(node_name, "", options) !=
      controller_interface::return_type::OK)
    {
      return false;
    }

    command_interfaces.emplace_back("joint1", "position", &command_values[0]);
    command_interfaces.emplace_back("joint2", "position", &command_values[1]);
    has_velocity_state = provide_velocity_state;
    state_interfaces.emplace_back("joint1", "position", &position_values[0]);
    if (provide_velocity_state)
    {
      state_interfaces.emplace_back("joint1", "velocity", &velocity_values[0]);
    }
    state_interfaces.emplace_back("joint2", "position", &position_values[1]);
    if (provide_velocity_state)
    {
      state_interfaces.emplace_back("joint2", "velocity", &velocity_values[1]);
    }
    if (provide_ft_interfaces)
    {
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "force.x", &ft_values_[0]);
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "force.y", &ft_values_[1]);
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "force.z", &ft_values_[2]);
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "torque.x", &ft_values_[3]);
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "torque.y", &ft_values_[4]);
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "torque.z", &ft_values_[5]);
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "valid", &ft_valid_value_);
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "age", &ft_age_value_);
      state_interfaces.emplace_back(
        "jtac_ft_sensor", "sequence", &ft_sequence_value_);
    }
    for (auto & interface : command_interfaces)
    {
      commands.emplace_back(interface);
    }
    for (auto & interface : state_interfaces)
    {
      states.emplace_back(interface);
    }
    controller.assign_interfaces(std::move(commands), std::move(states));
    return
      controller.on_configure(rclcpp_lifecycle::State()) ==
        controller_interface::CallbackReturn::SUCCESS &&
      controller.on_activate(rclcpp_lifecycle::State()) ==
        controller_interface::CallbackReturn::SUCCESS;
  }

  /// 仿真“位置反馈跟随上一周期命令”。末端完成条件检查实际反馈，
  /// 因此需要此开关的测试才有真实到位过程；默认关闭表示机械臂滞后。
  bool feedback_follows_command = false;
  bool has_velocity_state = true;

  controller_interface::return_type step(
    const rclcpp::Time & time, const rclcpp::Duration & period)
  {
    const auto result = controller.update(time, period);
    if (feedback_follows_command)
    {
      const auto previous = position_values;
      position_values = command_values;
      // 硬件速度接口与位置反馈保持一致，避免容差检查读到过期的零速度。
      const double dt = period.seconds();
      for (size_t joint = 0; joint < velocity_values.size(); ++joint)
      {
        velocity_values[joint] =
          dt > 0.0 ? (position_values[joint] - previous[joint]) / dt : 0.0;
      }
    }
    return result;
  }

  /// 以人工推进的固定周期运行，直到结果产生或达到上限。
  /// 停止确认需要多个周期；测试不实际等待墙钟时间。
  /// feedback_follows_after_stop 用于“先让反馈滞后触发路径/跟随故障，
  /// 再让反馈跟随停止命令完成确认”的场景。
  bool run_until_result(
    int max_cycles = 2000, bool feedback_follows_after_stop = false)
  {
    const auto period = rclcpp::Duration::from_seconds(0.01);
    for (int cycle = 0; cycle < max_cycles; ++cycle)
    {
      if (controller.ready_result_count() > 0)
      {
        return true;
      }
      if (step(rclcpp::Time(0), period) != controller_interface::return_type::OK)
      {
        return false;
      }
      if (
        feedback_follows_after_stop &&
        controller.state() == admittance_controller::ExecutionState::Stopping)
      {
        feedback_follows_command = true;
      }
    }
    return controller.ready_result_count() > 0;
  }

  /// 真实导纳输入夹具：使用生产 AdmittanceRuleInput/KDL，额外参数由用例提供。
  bool setup_with_real_admittance(
    const std::vector<rclcpp::Parameter> & extra_parameters)
  {
    return setup(
      1.0, 0.0, 0.0, true, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
      "test_moon_jtac_controller", "~/follow_joint_trajectory", true, 1.9, 0.0,
      1.0, 1e-3, 1e-3, true, "测试配置",
      "tests/test_moon_jtac_controller.cpp#arms.test", "", true,
      extra_parameters);
  }

  TestableMoonJtacController controller;
  std::array<double, 2> command_values = {9.0, 9.0};  std::array<double, 2> position_values = {0.1, 0.2};
  std::array<double, 2> velocity_values = {0.0, 0.0};
  std::array<double, 6> ft_values_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double ft_valid_value_ = 1.0;
  double ft_age_value_ = 0.0;
  double ft_sequence_value_ = 1.0;
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  std::vector<hardware_interface::StateInterface> state_interfaces;
  std::vector<hardware_interface::LoanedCommandInterface> commands;
  std::vector<hardware_interface::LoanedStateInterface> states;
};
}  // namespace

TEST(PluginLoad, loads_moon_jtac_controller)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  auto instance = loader.createSharedInstance("moon_jtac_controller/MoonJtacController");
  ASSERT_NE(instance, nullptr);
}

TEST(MoonJtacControllerTest, status_topics_are_latched_and_reliable)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  const auto expect_latched = [](const rclcpp::QoS & qos) {
      EXPECT_EQ(qos.depth(), 1u);
      EXPECT_EQ(
        qos.durability(), rclcpp::DurabilityPolicy::TransientLocal);
      EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::Reliable);
    };
  expect_latched(rig.controller.parameter_status_qos_for_test());
  expect_latched(rig.controller.diagnostic_status_qos_for_test());
  expect_latched(rig.controller.configuration_status_qos_for_test());
  expect_latched(rig.controller.exit_status_qos_for_test());
}

TEST(MoonJtacControllerTest, cycle_status_maps_to_controller_return_type)
{
  using moon_jtac_controller::CycleStatus;
  EXPECT_EQ(
    moon_jtac_controller::MoonJtacController::return_type_for(CycleStatus::Ok),
    controller_interface::return_type::OK);
  for (const CycleStatus status : {
      CycleStatus::NotConfigured, CycleStatus::InvalidPeriod,
      CycleStatus::FeedbackUnavailable, CycleStatus::InternalStateMismatch,
      CycleStatus::InvalidBuffers, CycleStatus::CommandWriteFailed})
  {
    EXPECT_EQ(
      moon_jtac_controller::MoonJtacController::return_type_for(status),
      controller_interface::return_type::ERROR);
  }
}

TEST(MoonJtacControllerTest, cycle_interface_values_do_not_allocate)
{
  const std::array<double, 2> positions{0.1, 0.2};
  const std::array<double, 2> velocities{0.0, 0.0};
  const size_t before = g_allocations.load(std::memory_order_relaxed);
  g_count_allocations = true;

  moon_jtac_controller::PendingGoal goal{0, 1, 2, 3};
  moon_jtac_controller::PendingCancel cancel{0, 1, 2, 3};
  moon_jtac_controller::JointFeedbackView feedback;
  feedback.positions = {positions.data(), positions.size()};
  feedback.velocities = {velocities.data(), velocities.size()};
  moon_jtac_controller::FtMetadataView metadata;
  metadata.valid = 1.0;
  moon_jtac_controller::WrenchView wrench;
  wrench.raw = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  moon_jtac_controller::TransformView transform;
  transform.required = true;
  moon_jtac_controller::CycleOutput output;
  output.fault.reason = admittance_controller::StopReason::None;
  const auto status = moon_jtac_controller::CycleStatus::Ok;

  g_count_allocations = false;
  EXPECT_EQ(g_allocations.load(std::memory_order_relaxed), before);
  EXPECT_EQ(feedback.positions.data, positions.data());
  EXPECT_EQ(feedback.positions.size, positions.size());
  EXPECT_TRUE(moon_jtac_controller::cycle_status_ok(status));
  static_cast<void>(goal);
  static_cast<void>(cancel);
  static_cast<void>(metadata);
  static_cast<void>(wrench);
  static_cast<void>(transform);
  static_cast<void>(output);
}

TEST(MoonJtacControllerTest, command_sink_rejects_wrong_size_and_non_finite)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  auto & sink = rig.controller.ros_command_sink_for_test();
  const double before0 = rig.command_values[0];
  const double before1 = rig.command_values[1];

  const double wrong_size[1] = {0.5};
  admittance_controller::JointCommandView command;
  command.position = {wrong_size, 1};
  command.position_available = true;
  auto result = sink.write(command);
  EXPECT_FALSE(result.accepted());
  EXPECT_EQ(result.reason, admittance_controller::StopReason::InvalidInput);
  EXPECT_DOUBLE_EQ(rig.command_values[0], before0);
  EXPECT_DOUBLE_EQ(rig.command_values[1], before1);

  const double non_finite[2] = {
    std::numeric_limits<double>::quiet_NaN(), 0.2};
  command.position = {non_finite, 2};
  result = sink.write(command);
  EXPECT_FALSE(result.accepted());
  EXPECT_EQ(result.reason, admittance_controller::StopReason::WriteFailure);
  // 先整体校验再写入：第一关节不能用合法值造成部分更新。
  EXPECT_DOUBLE_EQ(rig.command_values[0], before0);
  EXPECT_DOUBLE_EQ(rig.command_values[1], before1);
}

namespace
{
size_t replay_check_attempts(
  TestableMoonJtacController & controller,
  jtac_replay::CheckAttempt (&attempts)[jtac_replay::kMaxChecks])
{
  return controller.replay_check_attempts_for_test(
    attempts, jtac_replay::kMaxChecks);
}
}  // namespace

TEST(MoonJtacControllerTest, scripted_command_sink_reject_then_accept)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  rig.controller.use_scripted_command_sink(true);
  const moon_jtac_controller::WriteOutcome outcomes[] = {
    moon_jtac_controller::WriteOutcome::Rejected,
    moon_jtac_controller::WriteOutcome::Accepted};
  rig.controller.scripted_sink_for_test().set_outcomes(outcomes, 2);
  const auto history_before = rig.controller.command_history_for_test();
  rig.controller.begin_replay_capture();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);

  const auto & sink = rig.controller.scripted_sink_for_test();
  ASSERT_EQ(sink.call_count(), 2u);
  EXPECT_EQ(sink.call(0).scripted, moon_jtac_controller::WriteOutcome::Rejected);
  EXPECT_EQ(sink.call(1).scripted, moon_jtac_controller::WriteOutcome::Accepted);
  EXPECT_FALSE(sink.call(0).result.accepted());
  EXPECT_TRUE(sink.call(1).result.accepted());

  jtac_replay::CheckAttempt checks[jtac_replay::kMaxChecks];
  const size_t check_count = replay_check_attempts(rig.controller, checks);
  ASSERT_EQ(check_count, 2u);
  EXPECT_TRUE(checks[0].sink_called);
  EXPECT_FALSE(checks[0].accepted);
  EXPECT_FALSE(checks[0].interface_called);
  EXPECT_TRUE(checks[1].sink_called);
  EXPECT_TRUE(checks[1].accepted);
  EXPECT_TRUE(checks[1].interface_called);

  // 只接受一次：正式历史前进一步，并与最后一次成功接受的命令一致。
  const auto & history = rig.controller.command_history_for_test();
  EXPECT_EQ(history.sequence, history_before.sequence + 1);
  const auto & last_commanded = rig.controller.last_commanded_for_test();
  for (size_t joint = 0; joint < 2; ++joint)
  {
    EXPECT_DOUBLE_EQ(history.position[joint], sink.call(1).positions[joint]);
    EXPECT_DOUBLE_EQ(
      last_commanded.position[joint], sink.call(1).positions[joint]);
    // 位置含义一致；速度/加速度仍分开保存：history 是位置差分，
    // last_commanded 是实际写入的原始命令，不能合并。
    EXPECT_DOUBLE_EQ(last_commanded.position[joint], history.position[joint]);
  }
  EXPECT_EQ(last_commanded.velocity.size(), 2u);
}

TEST(MoonJtacControllerTest, scripted_command_sink_reject_reject_accept)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  rig.controller.use_scripted_command_sink(true);
  const moon_jtac_controller::WriteOutcome outcomes[] = {
    moon_jtac_controller::WriteOutcome::Rejected,
    moon_jtac_controller::WriteOutcome::Rejected,
    moon_jtac_controller::WriteOutcome::Accepted};
  rig.controller.scripted_sink_for_test().set_outcomes(outcomes, 3);
  const auto history_before = rig.controller.command_history_for_test();
  rig.controller.begin_replay_capture();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);

  const auto & sink = rig.controller.scripted_sink_for_test();
  ASSERT_EQ(sink.call_count(), 3u);
  EXPECT_FALSE(sink.call(0).result.accepted());
  EXPECT_FALSE(sink.call(1).result.accepted());
  EXPECT_TRUE(sink.call(2).result.accepted());
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);

  // 前两次拒绝不提交；第三次接受后只提交一次，且对应第三次命令。
  const auto & history = rig.controller.command_history_for_test();
  EXPECT_EQ(history.sequence, history_before.sequence + 1);
  for (size_t joint = 0; joint < 2; ++joint)
  {
    EXPECT_DOUBLE_EQ(history.position[joint], sink.call(2).positions[joint]);
  }

  jtac_replay::CheckAttempt checks[jtac_replay::kMaxChecks];
  const size_t check_count = replay_check_attempts(rig.controller, checks);
  ASSERT_EQ(check_count, 3u);
  EXPECT_FALSE(checks[0].accepted);
  EXPECT_FALSE(checks[1].accepted);
  EXPECT_TRUE(checks[2].accepted);
  EXPECT_TRUE(checks[2].sink_called);
}

TEST(MoonJtacControllerTest, scripted_command_sink_rejects_all_attempts)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  rig.controller.use_scripted_command_sink(true);
  const moon_jtac_controller::WriteOutcome outcomes[] = {
    moon_jtac_controller::WriteOutcome::Rejected,
    moon_jtac_controller::WriteOutcome::Rejected,
    moon_jtac_controller::WriteOutcome::Rejected};
  rig.controller.scripted_sink_for_test().set_outcomes(outcomes, 3);
  const auto history_before = rig.controller.command_history_for_test();
  const auto last_commanded_before =
    rig.controller.last_commanded_for_test();
  rig.controller.begin_replay_capture();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  EXPECT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::ERROR);

  const auto & sink = rig.controller.scripted_sink_for_test();
  ASSERT_EQ(sink.call_count(), 3u);
  for (size_t i = 0; i < sink.call_count(); ++i)
  {
    EXPECT_FALSE(sink.call(i).result.accepted());
  }

  jtac_replay::CheckAttempt checks[jtac_replay::kMaxChecks];
  const size_t check_count = replay_check_attempts(rig.controller, checks);
  ASSERT_EQ(check_count, 3u);
  for (size_t i = 0; i < check_count; ++i)
  {
    EXPECT_TRUE(checks[i].sink_called);
    EXPECT_FALSE(checks[i].accepted);
  }
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);

  // 所有出口调用都被拒绝：正式历史与最后命令快照不得改变。
  const auto & history = rig.controller.command_history_for_test();
  EXPECT_EQ(history.sequence, history_before.sequence);
  for (size_t joint = 0; joint < 2; ++joint)
  {
    EXPECT_DOUBLE_EQ(history.position[joint], history_before.position[joint]);
  }
  const auto & last_commanded = rig.controller.last_commanded_for_test();
  EXPECT_DOUBLE_EQ(
    last_commanded.position[0], last_commanded_before.position[0]);
  EXPECT_DOUBLE_EQ(
    last_commanded.velocity[0], last_commanded_before.velocity[0]);
}

TEST(MoonJtacControllerTest, activate_holds_without_goal_and_exports_no_references)
{
  auto controller = std::make_unique<TestableMoonJtacController>();
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(false);
  options.automatically_declare_parameters_from_overrides(true);
  options.parameter_overrides(
    {rclcpp::Parameter("joints", std::vector<std::string>{"joint1", "joint2"}),
     rclcpp::Parameter("command_interfaces", std::vector<std::string>{"position"}),
     rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
     rclcpp::Parameter("action_name", "~/follow_joint_trajectory"),
     rclcpp::Parameter("position_min", std::vector<double>{-3.0, -3.0}),
     rclcpp::Parameter("position_max", std::vector<double>{3.0, 3.0}),
     rclcpp::Parameter("max_velocity", std::vector<double>{1.0, 1.0}),
     rclcpp::Parameter("max_acceleration", std::vector<double>{2.0, 2.0}),
     rclcpp::Parameter(
       "stop.stop_deceleration", std::vector<double>{10.0, 10.0}),
     rclcpp::Parameter("stop.stop_settle_duration", 0.0)});

  ASSERT_EQ(
    controller->init("test_moon_jtac_controller", "", options),
    controller_interface::return_type::OK);

  std::array<double, 2> command_values = {9.0, 9.0};
  std::array<double, 2> position_values = {0.1, 0.2};
  std::array<double, 2> velocity_values = {0.0, 0.0};
  std::vector<hardware_interface::LoanedCommandInterface> commands;
  std::vector<hardware_interface::LoanedStateInterface> states;
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  std::vector<hardware_interface::StateInterface> state_interfaces;

  command_interfaces.emplace_back("joint1", "position", &command_values[0]);
  command_interfaces.emplace_back("joint2", "position", &command_values[1]);
  state_interfaces.emplace_back("joint1", "position", &position_values[0]);
  state_interfaces.emplace_back("joint1", "velocity", &velocity_values[0]);
  state_interfaces.emplace_back("joint2", "position", &position_values[1]);
  state_interfaces.emplace_back("joint2", "velocity", &velocity_values[1]);
  for (auto & interface : command_interfaces)
  {
    commands.emplace_back(interface);
  }
  for (auto & interface : state_interfaces)
  {
    states.emplace_back(interface);
  }
  controller->assign_interfaces(std::move(commands), std::move(states));

  ASSERT_EQ(
    controller->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(
    controller->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(controller->state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    dynamic_cast<controller_interface::ChainableControllerInterface *>(controller.get()), nullptr);

  const auto period = rclcpp::Duration::from_seconds(0.01);
  const rclcpp::Time time(0);

  // 保持路径：实时周期不得分配。
  const size_t hold_before = g_allocations.load(std::memory_order_relaxed);
  bool hold_ok = true;
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    hold_ok =
      hold_ok && controller->update(time, period) == controller_interface::return_type::OK;
  }
  const size_t hold_after = g_allocations.load(std::memory_order_relaxed);
  EXPECT_EQ(hold_after, hold_before);
  EXPECT_TRUE(hold_ok);
  // 未接收目标：保持激活时刻的位置，不自行运动。
  EXPECT_DOUBLE_EQ(command_values[0], 0.1);
  EXPECT_DOUBLE_EQ(command_values[1], 0.2);
  EXPECT_EQ(controller->state(), admittance_controller::ExecutionState::Hold);

  // 无效目标在 Hold 中直接拒绝，不改变当前状态。
  auto invalid_goal =
    std::make_shared<FollowJointTrajectory::Goal>();
  invalid_goal->trajectory.joint_names = {"joint1", "joint2"};
  EXPECT_EQ(
    controller->goal_response_for_test(invalid_goal), rclcpp_action::GoalResponse::REJECT);
  EXPECT_FALSE(controller->goal_active_for_test());
  EXPECT_EQ(controller->state(), admittance_controller::ExecutionState::Hold);

  // 执行中的目标不会被新目标替换；非法输入也不应改变运行中的目标。
  ASSERT_TRUE(controller->inject_running_goal());
  auto new_goal = std::make_shared<FollowJointTrajectory::Goal>();
  new_goal->trajectory.joint_names = {"joint1", "joint2"};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {0.1, 0.2};
  point.time_from_start.sec = 0;
  new_goal->trajectory.points.push_back(point);
  point.positions = {0.2, 0.3};
  point.time_from_start.sec = 1;
  new_goal->trajectory.points.push_back(point);
  EXPECT_EQ(
    controller->goal_response_for_test(new_goal), rclcpp_action::GoalResponse::REJECT);
  EXPECT_TRUE(controller->goal_active_for_test());
  EXPECT_EQ(controller->state(), admittance_controller::ExecutionState::Running);

  const size_t run_before = g_allocations.load(std::memory_order_relaxed);
  bool run_ok = true;
  for (int cycle = 0; cycle < 220; ++cycle)
  {
    run_ok =
      run_ok && controller->update(time, period) == controller_interface::return_type::OK;
    // 位置反馈跟随上一周期命令，使末端完成条件可以真正满足。
    position_values = command_values;
  }
  const size_t run_after = g_allocations.load(std::memory_order_relaxed);
  EXPECT_EQ(run_after, run_before);
  EXPECT_TRUE(run_ok);
  EXPECT_EQ(controller->state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(controller->ready_result_count(), 1u);
  EXPECT_NEAR(command_values[0], 0.5, 1e-12);
  EXPECT_NEAR(command_values[1], 0.6, 1e-12);

  // 最终命令检查失败的周期不得提交候选轨迹进度。
  controller->release_active_goal_for_test();
  ASSERT_EQ(controller->state(), admittance_controller::ExecutionState::Hold);
  // 模拟机械臂已回到新目标起点，避免旧终点触发路径容差。
  position_values = {0.1, 0.2};
  velocity_values = {0.0, 0.0};
  ASSERT_TRUE(controller->inject_running_goal(0.12));
  bool stop_started = false;
  bool stop_failure = false;
  bool tau_committed_on_failure = false;
  for (int cycle = 0; cycle < 80; ++cycle)
  {
    const double committed_time = controller->active_trajectory_time();
    const size_t committed_segment = controller->active_segment_index();
    ASSERT_EQ(
      controller->update(time, period), controller_interface::return_type::OK);
    if (!stop_started &&
      controller->state() == admittance_controller::ExecutionState::Stopping)
    {
      stop_started = true;
      tau_committed_on_failure =
        controller->active_trajectory_time() != committed_time ||
        controller->active_segment_index() != committed_segment;
    }
    stop_failure =
      stop_failure ||
      controller->state() == admittance_controller::ExecutionState::Fault;
    if (controller->ready_result_count() > 0)
    {
      break;
    }
    // 反馈跟随命令，使停止确认可以完成。
    position_values = command_values;
  }
  // 制动可行性/停止可能在触发周期内完成并直接结案；也可能先进入 Stopping
  // 或 Fault。三种情况都不能提交触发失败的那一周期候选。
  EXPECT_TRUE(stop_started || stop_failure || controller->ready_result_count() > 0);
  EXPECT_FALSE(tau_committed_on_failure);
  EXPECT_EQ(controller->ready_result_count(), 1u);

  // 参数版本变化后，旧目标不得继续采样。Fault 需要重新激活才能接受目标。
  if (controller->state() == admittance_controller::ExecutionState::Fault)
  {
    ASSERT_TRUE(controller->deactivate_for_test());
    ASSERT_TRUE(controller->activate_for_test());
  }
  else
  {
    controller->release_active_goal_for_test();
  }
  position_values = {0.1, 0.2};
  velocity_values = {0.0, 0.0};
  ASSERT_EQ(controller->state(), admittance_controller::ExecutionState::Hold);
  ASSERT_TRUE(controller->inject_running_goal());
  controller->bump_parameter_version_for_test();
  const double time_before_version_change = controller->active_trajectory_time();
  ASSERT_EQ(
    controller->update(time, period), controller_interface::return_type::OK);
  EXPECT_EQ(controller->state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(controller->active_trajectory_time(), time_before_version_change);
  EXPECT_EQ(controller->ready_result_count(), 1u);
}


TEST(MoonJtacControllerTest, future_stamp_waits_and_starts_at_stamp)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(1000000000LL, {0.1, 0.2}));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  EXPECT_DOUBLE_EQ(rig.command_values[1], 0.2);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(1000000000LL), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
}

TEST(MoonJtacControllerTest, expired_stamp_is_rejected_without_motion)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(-200000000LL, {0.1, 0.2}));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  EXPECT_DOUBLE_EQ(rig.command_values[1], 0.2);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::OldHeaderTimestamp);
}

TEST(MoonJtacControllerTest, start_snapshot_is_rechecked_at_takeover)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 准备后反馈发生变化：接管时必须拒绝，不能带着过期起点启动。
  rig.position_values = {0.5, 0.6};
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_EQ(rig.controller.active_trajectory_time(), 0.0);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  EXPECT_DOUBLE_EQ(rig.command_values[1], 0.2);
}

TEST(MoonJtacControllerTest, trajectory_time_starts_at_zero_and_commits_after_write)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  rig.controller.clear_traces_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 第一个周期必须采样 tau=0，写入成功后才提交 tau=0；不能直接跳到 dt。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  moon_jtac_controller::ExecutionTrace trace;
  ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
  EXPECT_EQ(trace.kind, moon_jtac_controller::TraceKind::FirstCommit);
  EXPECT_EQ(
    trace.output_source,
    static_cast<uint8_t>(moon_jtac_controller::OutputSource::Trajectory));
  EXPECT_TRUE(trace.sampled);
  EXPECT_TRUE(trace.first_sample);
  EXPECT_DOUBLE_EQ(trace.sampled_time, 0.0);
  EXPECT_TRUE(trace.write_attempted);
  EXPECT_TRUE(trace.write_ok);
  EXPECT_TRUE(trace.committed);
  EXPECT_DOUBLE_EQ(trace.committed_before, 0.0);
  EXPECT_DOUBLE_EQ(trace.committed_after, 0.0);
  EXPECT_EQ(
    trace.execution_state,
    static_cast<int32_t>(admittance_controller::ExecutionState::Running));
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  // 导纳关闭：候选就是同一时刻的采样参考，但加速度必须来自多项式，
  // 不能是未初始化的零值。末端速度为零时该三次段在 tau=0 的参考加速度为 0.6。
  EXPECT_FALSE(trace.admittance_enabled);
  EXPECT_TRUE(trace.reference_acceleration_valid);
  EXPECT_EQ(
    trace.reference_acceleration_source,
    static_cast<uint8_t>(moon_jtac_controller::ReferenceAccelerationSource::Polynomial));
  EXPECT_NEAR(trace.reference_acceleration0, 0.6, 1e-12);
  EXPECT_DOUBLE_EQ(trace.correction_position0, 0.0);
  EXPECT_DOUBLE_EQ(trace.correction_velocity0, 0.0);
  EXPECT_DOUBLE_EQ(trace.correction_acceleration0, 0.0);
  EXPECT_DOUBLE_EQ(trace.command_position0, 0.1);
  EXPECT_NEAR(trace.command_acceleration0, 0.6, 1e-12);
  // 关闭导纳时最终命令与参考完全相同，二者摘要一致。
  EXPECT_EQ(trace.reference_hash, trace.command_hash);

  // 第二个周期才推进到 dt，并同样在写入成功后提交。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
  EXPECT_EQ(trace.kind, moon_jtac_controller::TraceKind::Cycle);
  EXPECT_FALSE(trace.first_sample);
  EXPECT_DOUBLE_EQ(trace.sampled_time, 0.01);
  EXPECT_TRUE(trace.committed);
  EXPECT_DOUBLE_EQ(trace.committed_after, 0.01);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.01);
}

TEST(MoonJtacControllerTest, trajectory_time_is_clamped_at_duration)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  // 短轨迹、微小位移和零端点速度：段内速度和加速度都在限值内，
  // 便于只观察 tau 的夹取行为。
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 0.02, 1e-4, 0.0));
  rig.controller.clear_traces_for_test();
  const auto first_period = rclcpp::Duration::from_seconds(0.01);
  // 0.015 仍在命令历史允许的周期变化范围内，但 0.01 + 0.015 会超过轨迹时长。
  const auto next_period = rclcpp::Duration::from_seconds(0.015);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), first_period),
    controller_interface::return_type::OK);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), next_period),
    controller_interface::return_type::OK);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), next_period),
    controller_interface::return_type::OK);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_end = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::End)
    {
      found_end = true;
      // 已提交 0.015 + dt 0.015 = 0.03，但候选必须夹到轨迹终点 0.02。
      EXPECT_DOUBLE_EQ(trace.sampled_time, 0.02);
      EXPECT_TRUE(trace.committed);
      EXPECT_DOUBLE_EQ(trace.committed_after, 0.02);
      EXPECT_TRUE(trace.write_ok);
      // 到达末端只进入等待，不冻结、不产生结果。
      EXPECT_FALSE(trace.frozen);
    }
  }
  EXPECT_TRUE(found_end);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.02);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->phase, moon_jtac_controller::GoalPhase::EndpointWait);
  EXPECT_NEAR(rig.command_values[0], 0.1001, 1e-12);
  EXPECT_NEAR(rig.command_values[1], 0.2001, 1e-12);

  // 下一周期不采样、不外推：即使进入完成检查，也绝不重新采样 tau。
  rig.controller.clear_traces_for_test();
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), next_period),
    controller_interface::return_type::OK);
  ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
  EXPECT_FALSE(trace.sampled);
  EXPECT_DOUBLE_EQ(trace.sampled_time, 0.02);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.02);
  EXPECT_NEAR(rig.command_values[0], 0.1001, 1e-12);
}

TEST(MoonJtacControllerTest, stop_confirmation_timeout_enters_fault_without_result)
{
  MoonControllerRig rig;
  // 停止位移容差极严，反馈永远无法确认；stop_timeout 是唯一绑定限制。
  ASSERT_TRUE(rig.setup(
    1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
    "test_moon_jtac_controller", "~/follow_joint_trajectory",
    true, 1.9, 0.0, 0.025, 1e-3, 1e-9));
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const double frozen_time = rig.controller.active_trajectory_time();
  // 反馈停在远离停止终点的位置：命令曲线完成也不能确认停止。
  rig.position_values = {0.5, 0.6};
  rig.controller.clear_traces_for_test();
  rig.controller.enqueue_cancel_for_test(true);

  // 超时前：Stopping 持续多个周期，轨迹冻结，不产生任何结果。
  for (int cycle = 0; cycle < 2; ++cycle)
  {
    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    EXPECT_EQ(
      rig.controller.state(), admittance_controller::ExecutionState::Stopping);
    EXPECT_EQ(rig.controller.ready_result_count(), 0u);
    EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), frozen_time);
  }
  moon_jtac_controller::ExecutionTrace trace;
  ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
  EXPECT_EQ(
    trace.execution_state,
    static_cast<int32_t>(admittance_controller::ExecutionState::Stopping));
  EXPECT_FALSE(trace.sampled);
  EXPECT_TRUE(trace.frozen);

  // 超过 stop_timeout：停止未确认，进入 Fault 并给出故障结果。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), frozen_time);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(context->original_reason, admittance_controller::StopReason::Cancel);
  EXPECT_EQ(
    context->stop_failure_reason,
    admittance_controller::StopReason::StopConfirmationTimeout);
  EXPECT_TRUE(context->stop_unconfirmed);

  bool found_timeout = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Timeout)
    {
      found_timeout = true;
      EXPECT_EQ(
        trace.stop_failure_reason,
        static_cast<int32_t>(
          admittance_controller::StopReason::StopConfirmationTimeout));
    }
  }
  EXPECT_TRUE(found_timeout);
}

TEST(MoonJtacControllerTest, invalid_control_period_never_advances_time)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.05));
  ASSERT_TRUE(rig.controller.inject_running_goal());
  rig.controller.clear_traces_for_test();

  const auto expect_period_fault = [&rig](double dt) {
      rig.controller.clear_traces_for_test();
      EXPECT_EQ(
        rig.controller.update(
          rclcpp::Time(0), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::ERROR);
      moon_jtac_controller::ExecutionTrace trace;
      ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
      EXPECT_EQ(trace.kind, moon_jtac_controller::TraceKind::PeriodAnomaly);
      EXPECT_FALSE(trace.sampled);
      EXPECT_FALSE(trace.committed);
      EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
    };
  expect_period_fault(0.0);
  expect_period_fault(-0.01);
  expect_period_fault(0.06);

  // 异常周期不推进任何时间；随后合法周期仍从 tau=0 开始。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
  moon_jtac_controller::ExecutionTrace trace;
  ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
  EXPECT_EQ(trace.kind, moon_jtac_controller::TraceKind::FirstCommit);
  EXPECT_TRUE(trace.first_sample);
  EXPECT_DOUBLE_EQ(trace.sampled_time, 0.0);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
}

TEST(MoonJtacControllerTest, hold_and_fault_do_not_sample_old_goal)
{
  const auto period = rclcpp::Duration::from_seconds(0.01);

  {
    MoonControllerRig rig;
    ASSERT_TRUE(rig.setup());
    ASSERT_TRUE(rig.controller.inject_running_goal());
    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    const double committed = rig.controller.active_trajectory_time();
    ASSERT_TRUE(rig.controller.force_hold_for_test());
    rig.controller.clear_traces_for_test();

    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    moon_jtac_controller::ExecutionTrace trace;
    ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
    EXPECT_EQ(
      trace.execution_state,
      static_cast<int32_t>(admittance_controller::ExecutionState::Hold));
    EXPECT_FALSE(trace.sampled);
    EXPECT_TRUE(trace.frozen);
    EXPECT_FALSE(trace.committed);
    EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), committed);
  }

  {
    MoonControllerRig rig;
    ASSERT_TRUE(rig.setup());
    ASSERT_TRUE(rig.controller.inject_running_goal());
    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    const double committed = rig.controller.active_trajectory_time();
    ASSERT_TRUE(rig.controller.force_fault_for_test());
    rig.controller.clear_traces_for_test();

    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    moon_jtac_controller::ExecutionTrace trace;
    ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
    EXPECT_EQ(
      trace.execution_state,
      static_cast<int32_t>(admittance_controller::ExecutionState::Fault));
    EXPECT_EQ(
      trace.output_source,
      static_cast<uint8_t>(moon_jtac_controller::OutputSource::Fault));
    EXPECT_FALSE(trace.sampled);
    EXPECT_TRUE(trace.frozen);
    EXPECT_FALSE(trace.committed);
    EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), committed);
    // 故障策略为保持：写入成功后才产生中止结果。
    EXPECT_EQ(rig.controller.ready_result_count(), 1u);
    EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  }
}

TEST(MoonJtacControllerTest, backward_ros_clock_keeps_waiting_without_negative_time)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(2000000000LL, {0.1, 0.2}));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(1000000000LL), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);

  // ROS 时间回退：仍然等待未来启动时刻，不产生负时间积分，也不提前启动。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(500000000LL), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  EXPECT_DOUBLE_EQ(rig.command_values[1], 0.2);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(2000000000LL), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
}

TEST(MoonJtacControllerTest, admittance_uses_sampled_reference_and_commits_after_write)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  rig.feedback_follows_command = true;
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  EXPECT_EQ(fake->configure_count, 1);
  EXPECT_EQ(fake->update_parameters_count, 1);

  // 内部路点在 t=1s，用于确认段切换不会重置导纳积分。
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 2.0, 0.4, 0.0, true));
  EXPECT_EQ(fake->reset_count, 1);
  rig.controller.clear_traces_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.step(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(fake->prepare_count, 1);
  EXPECT_EQ(fake->commit_count, 1);
  EXPECT_EQ(fake->discard_count, 0);

  ASSERT_GE(fake->last_reference.positions.size(), 2u);
  EXPECT_DOUBLE_EQ(fake->last_reference.positions[0], 0.1);
  EXPECT_DOUBLE_EQ(fake->last_reference.velocities[0], 0.0);
  // 首段 q(0)=0.1、q(1)=0.3、v(0)=v(1)=0，因此参考加速度 a(0)=1.2；
  // 它来自同一个插值多项式，而不是初始化零值。
  EXPECT_NEAR(fake->last_reference.accelerations[0], 1.2, 1e-12);
  EXPECT_DOUBLE_EQ(fake->last_current.positions[0], 0.1);
  EXPECT_DOUBLE_EQ(fake->last_wrench.force.x, 0.0);

  // 最终命令 = 参考 + 修正。
  EXPECT_NEAR(rig.command_values[0], 0.101, 1e-12);

  moon_jtac_controller::ExecutionTrace trace;
  ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
  EXPECT_TRUE(trace.admittance_enabled);
  EXPECT_TRUE(trace.admittance_candidate_prepared);
  EXPECT_TRUE(trace.reference_acceleration_valid);
  EXPECT_EQ(
    trace.reference_acceleration_source,
    static_cast<uint8_t>(moon_jtac_controller::ReferenceAccelerationSource::Polynomial));
  EXPECT_NEAR(trace.reference_position0, 0.1, 1e-12);
  EXPECT_NEAR(trace.reference_acceleration0, 1.2, 1e-12);
  EXPECT_NEAR(trace.correction_position0, 0.001, 1e-12);
  EXPECT_NEAR(trace.correction_velocity0, 0.002, 1e-12);
  EXPECT_NEAR(trace.correction_acceleration0, 0.003, 1e-12);
  EXPECT_NEAR(trace.command_position0, 0.101, 1e-12);
  EXPECT_TRUE(trace.committed);
  // 开启导纳后最终命令包含修正，摘要与参考不同。
  EXPECT_NE(trace.reference_hash, trace.command_hash);

  // 越过内部路点后继续执行；导纳积分不因段切换清零。
  for (int cycle = 0; cycle < 150; ++cycle)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
  }
  EXPECT_EQ(fake->reset_count, 1);
  EXPECT_GT(fake->prepare_count, 100);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
}

TEST(MoonJtacControllerTest, final_command_acceleration_rejects_admittance_excess)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  auto * fake = rig.controller.fake_admittance;
  ASSERT_NE(fake, nullptr);
  // 名义轨迹首段加速度 0.6，仍在 max_acceleration=2 内；导纳修正再叠加 2.0，
  // 最终命令加速度 2.6 超限。只检查名义轨迹不能发现这个问题。
  fake->correction_position = 0.0;
  fake->correction_velocity = 0.0;
  fake->correction_acceleration = 2.0;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  rig.controller.clear_traces_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_TRUE(rig.run_until_result());
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::AccelerationLimit);

  moon_jtac_controller::ExecutionTrace trace;
  bool found = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (
      trace.kind == moon_jtac_controller::TraceKind::Abort &&
      trace.candidate_write_attempted && !trace.candidate_write_ok)
    {
      found = true;
      EXPECT_EQ(
        trace.reason,
        static_cast<int32_t>(admittance_controller::StopReason::AccelerationLimit));
      EXPECT_EQ(
        trace.check_component,
        static_cast<int32_t>(
          admittance_controller::ConstraintType::CommandAcceleration));
    }
  }
  EXPECT_TRUE(found);
}

TEST(MoonJtacControllerTest, brake_infeasible_inside_position_bounds)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  const double position_before = rig.command_values[0];
  const double upper = position_before + 0.005;
  ASSERT_GT(std::abs(rig.velocity_values[0]), 1e-3);
  // 位置仍在边界内，但按当前速度、减速度和跟随余量已无法在边界前停止。
  rig.controller.set_stop_bounds_for_test({-3.0, -3.0}, {upper, 3.0});
  rig.controller.clear_traces_for_test();

  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_LT(position_before, upper);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_brake_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (
      trace.kind == moon_jtac_controller::TraceKind::Abort &&
      trace.reason ==
        static_cast<int32_t>(admittance_controller::StopReason::BrakeInfeasible))
    {
      found_brake_abort = true;
      EXPECT_TRUE(trace.candidate_write_attempted);
      EXPECT_FALSE(trace.candidate_write_ok);
    }
  }
  EXPECT_TRUE(found_brake_abort);

  ASSERT_TRUE(rig.run_until_result());
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::BrakeInfeasible);
}

TEST(MoonJtacControllerTest, admittance_discards_candidate_when_final_check_rejects)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  // 位置边界充足，但最终命令速度上限极低：导纳候选在最终检查处被拒绝。
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 2.0, 0.4, 0.0, false, 1e-4));
  rig.controller.clear_traces_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  bool stop_started = false;
  bool finished = false;
  for (int cycle = 0; cycle < 220; ++cycle)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    if (rig.controller.state() == admittance_controller::ExecutionState::Stopping)
    {
      stop_started = true;
      // 反馈从停止开始起跟随停止命令，完成反馈确认。
      rig.feedback_follows_command = true;
    }
    if (rig.controller.ready_result_count() > 0)
    {
      finished = true;
      break;
    }
  }
  // 停止可能因同一命令位置边界不可行而直接进入 Fault；两种情况都不得
  // 把被拒绝的正常候选写入或提交。
  EXPECT_TRUE(finished);
  // 停止可能在本周期内完成并回到 Hold，也可能先进入 Stopping/Fault。
  EXPECT_TRUE(
    stop_started ||
    rig.controller.state() == admittance_controller::ExecutionState::Hold ||
    rig.controller.state() == admittance_controller::ExecutionState::Fault);
  EXPECT_GE(fake->discard_count, 1);
  EXPECT_LE(fake->commit_count, fake->prepare_count);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);

  // 记录了“候选已生成但最终写入失败”，且轨迹进度未提交。
  moon_jtac_controller::ExecutionTrace trace;
  bool found_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (
      trace.kind == moon_jtac_controller::TraceKind::Abort &&
      trace.candidate_write_attempted)
    {
      found_abort = true;
      EXPECT_TRUE(trace.sampled);
      EXPECT_TRUE(trace.admittance_candidate_prepared);
      EXPECT_FALSE(trace.candidate_write_ok);
      EXPECT_FALSE(trace.committed);
      // 最终写入的是停止/保持命令，因此最终写入本身成功。
      EXPECT_TRUE(trace.write_ok);
    }
  }
  EXPECT_TRUE(found_abort);
}

TEST(MoonJtacControllerTest, enabling_admittance_requires_admittance_parameter_block)
{
  // 真实导纳规则需要 admittance_controller.* 参数块；缺失时初始化必须明确失败，
  // 不能带着默认零质量/零刚度继续运行。
  MoonControllerRig rig;
  EXPECT_FALSE(rig.setup(1.0, 0.0, 0.0, true));
}

TEST(MoonJtacControllerTest, admittance_prepare_failure_aborts_without_commit)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  ASSERT_TRUE(rig.controller.inject_running_goal());
  fake->fail_prepare = true;
  rig.controller.clear_traces_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  const double committed_before = rig.controller.active_trajectory_time();

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(fake->prepare_count, 1);
  EXPECT_EQ(fake->discard_count, 1);
  EXPECT_EQ(fake->commit_count, 0);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_EQ(rig.controller.active_trajectory_time(), committed_before);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Abort)
    {
      found_abort = true;
      EXPECT_EQ(
        trace.reason,
        static_cast<int32_t>(admittance_controller::StopReason::NumericalFailure));
      EXPECT_FALSE(trace.committed);
    }
  }
  EXPECT_TRUE(found_abort);
}

TEST(MoonJtacControllerTest, cancel_at_speed_stops_multiple_cycles_before_result)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 先累积非零命令速度：取消必须从真实速度开始减速，而不是写一次保持位置。
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  const double committed_before_cancel = rig.controller.active_trajectory_time();
  const double command_before_cancel = rig.command_values[0];
  ASSERT_GT(committed_before_cancel, 0.0);
  ASSERT_GT(std::abs(rig.velocity_values[0]), 1e-3);
  rig.controller.clear_traces_for_test();

  rig.controller.enqueue_cancel_for_test();
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  // 取消请求只进入 Stopping：第一段减速命令已写入，但反馈尚未确认停止。
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), committed_before_cancel);
  EXPECT_GT(rig.command_values[0], command_before_cancel);
  EXPECT_GT(std::abs(rig.velocity_values[0]), 0.0);

  int stop_cycles = 1;
  while (rig.controller.ready_result_count() == 0 && stop_cycles < 200)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
    ++stop_cycles;
  }
  // 非零速度停止必须跨多个控制周期，反馈确认后才产生取消结果。
  EXPECT_GT(stop_cycles, 1);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), committed_before_cancel);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Cancelled);
  EXPECT_FALSE(context->stop_unconfirmed);

  // 停止终点保持：再走一个周期命令位置不再变化。
  const double stop_endpoint = rig.command_values[0];
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(rig.command_values[0], stop_endpoint);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_cancel = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (
      trace.kind == moon_jtac_controller::TraceKind::Cancel &&
      trace.output_source ==
        static_cast<uint8_t>(moon_jtac_controller::OutputSource::Stopping))
    {
      found_cancel = true;
      EXPECT_TRUE(trace.write_ok);
      EXPECT_FALSE(trace.committed);
      EXPECT_EQ(
        trace.reason,
        static_cast<int32_t>(admittance_controller::StopReason::Cancel));
    }
  }
  EXPECT_TRUE(found_cancel);
}

TEST(MoonJtacControllerTest, sampling_failure_at_speed_stops_before_result)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  const double committed_before_failure = rig.controller.active_trajectory_time();
  ASSERT_GT(committed_before_failure, 0.0);
  ASSERT_GT(std::abs(rig.velocity_values[0]), 1e-3);
  rig.controller.clear_traces_for_test();

  // 非零速度下计算失败：进入多周期停止，当周期不产生结果。
  rig.controller.fail_sampling = true;
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), committed_before_failure);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (
      trace.kind == moon_jtac_controller::TraceKind::Abort &&
      trace.stop_failure_reason == 0)
    {
      found_abort = true;
      EXPECT_TRUE(trace.sampled);
      EXPECT_FALSE(trace.committed);
      EXPECT_TRUE(trace.write_attempted);
      EXPECT_TRUE(trace.write_ok);
      EXPECT_FALSE(trace.candidate_write_attempted);
    }
  }
  EXPECT_TRUE(found_abort);

  // 反馈跟随停止命令，确认后才产生中止结果；非零速度必须跨多个周期。
  int stop_cycles = 0;
  while (rig.controller.ready_result_count() == 0 && stop_cycles < 200)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    ++stop_cycles;
  }
  EXPECT_GT(stop_cycles, 1);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), committed_before_failure);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::NumericalFailure);
  EXPECT_FALSE(context->stop_unconfirmed);
}

TEST(MoonJtacControllerTest, final_check_failure_writes_stop_from_last_committed)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  // 位置边界充足，但最终命令速度上限极低：第一周期速度为 0 通过，
  // 第二周期速度超限，触发同周期受控停止。
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 2.0, 0.4, 0.0, false, 1e-4));
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  const double last_committed_command = rig.command_values[0];
  EXPECT_NEAR(last_committed_command, 0.1, 1e-12);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  rig.controller.clear_traces_for_test();

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  // 正常候选被拒绝；停止候选从最后已写命令衔接，轨迹时间不推进。
  EXPECT_NEAR(rig.command_values[0], last_committed_command, 1e-6);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Abort)
    {
      found_abort = true;
      EXPECT_EQ(
        trace.output_source,
        static_cast<uint8_t>(moon_jtac_controller::OutputSource::Stopping));
      EXPECT_TRUE(trace.sampled);
      EXPECT_TRUE(trace.candidate_write_attempted);
      EXPECT_FALSE(trace.candidate_write_ok);
      EXPECT_TRUE(trace.write_attempted);
      EXPECT_TRUE(trace.write_ok);
      EXPECT_FALSE(trace.committed);
      EXPECT_EQ(
        trace.reason,
        static_cast<int32_t>(admittance_controller::StopReason::VelocityLimit));
    }
  }
  EXPECT_TRUE(found_abort);
}

TEST(MoonJtacControllerTest, candidate_rejection_event_reports_candidate_and_commit)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  auto * fake = rig.controller.fake_admittance;
  ASSERT_NE(fake, nullptr);
  // 不注入恒定修正：第一周期命令历史速度仍为零，第二周期轨迹速度才会
  // 超过 1e-4 并被最终检查拒绝。
  fake->correction_position = 0.0;
  fake->correction_velocity = 0.0;
  fake->correction_acceleration = 0.0;
  rig.controller.relax_command_acceleration_for_test(100.0);
  // 第一周期速度为 0 通过；第二周期正常候选速度超过 1e-4，最终检查拒绝。
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 2.0, 0.4, 0.0, false, 1e-4));
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  const double last_written_command = rig.command_values[0];
  ASSERT_NEAR(last_written_command, 0.1, 1e-12);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);

  moon_jtac_controller::GoalFeedbackSnapshot event;
  bool found_rejection = false;
  bool found_result = false;
  while (rig.controller.pop_diagnostic_event_for_test(event))
  {
    if (
      event.event_kind == static_cast<uint8_t>(
        moon_jtac_controller::DiagnosticEventKind::CandidateRejected))
    {
      found_rejection = true;
      EXPECT_TRUE(event.event);
      EXPECT_FALSE(event.final);
      EXPECT_EQ(event.goal_id, 1u);
      EXPECT_TRUE(event.admittance_candidate_valid);
      EXPECT_FALSE(event.admittance_candidate_committed);
      EXPECT_EQ(
        event.candidate_commit_result,
        static_cast<uint8_t>(
          moon_jtac_controller::CandidateCommitResult::Rejected));
      EXPECT_TRUE(event.candidate_rejected);
      EXPECT_EQ(
        event.candidate_rejection.reason,
        static_cast<int32_t>(
          admittance_controller::StopReason::VelocityLimit));
      EXPECT_EQ(
        event.trigger.reason,
        static_cast<int32_t>(
          admittance_controller::StopReason::VelocityLimit));
      // 候选已算出，但最终命令仍是最后成功写入的值。
      EXPECT_GT(event.candidate_position[0], event.command_position[0]);
      EXPECT_NEAR(event.command_position[0], last_written_command, 1e-12);
      EXPECT_TRUE(event.stop_requested);
      EXPECT_FALSE(event.stop_confirmed);
      EXPECT_EQ(
        event.original_reason,
        static_cast<int32_t>(admittance_controller::StopReason::None));

      const auto json = moon_jtac_controller::feedback_status_json(event, 123);
      EXPECT_NE(json.find("\"kind\":\"event\""), std::string::npos);
      EXPECT_NE(
        json.find("\"event_kind\":\"candidate_rejected\""), std::string::npos);
      EXPECT_NE(
        json.find("\"candidate\":{\"available\":true,\"positions\":["),
        std::string::npos);
      EXPECT_NE(json.find("\"commit_result\":\"rejected\""), std::string::npos);
      EXPECT_NE(
        json.find("\"candidate_rejection\":{\"rejected\":true"), std::string::npos);
      EXPECT_NE(json.find("\"reason\":\"VelocityLimit\""), std::string::npos);
      EXPECT_NE(
        json.find("\"command\":{\"positions\":["), std::string::npos);
      EXPECT_NE(json.find("\"source\":\"last_written_command\""), std::string::npos);
      EXPECT_NE(json.find("\"stop\":{\"requested\":true"), std::string::npos);
    }
    else if (
      event.event_kind == static_cast<uint8_t>(
        moon_jtac_controller::DiagnosticEventKind::Result))
    {
      found_result = true;
      EXPECT_TRUE(event.final);
      EXPECT_TRUE(event.stop_confirmed);
      EXPECT_EQ(
        event.original_reason,
        static_cast<int32_t>(
          admittance_controller::StopReason::VelocityLimit));
      EXPECT_EQ(
        event.outcome,
        static_cast<uint8_t>(moon_jtac_controller::GoalOutcome::Aborted));
    }
  }
  EXPECT_TRUE(found_rejection);
  EXPECT_TRUE(found_result);
  EXPECT_EQ(rig.controller.diagnostic_event_drops_for_test(), 0u);
}

TEST(MoonJtacControllerTest, write_failure_falls_back_to_stop_in_same_cycle)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  const double last_committed_command = rig.command_values[0];
  ASSERT_EQ(rig.controller.active_trajectory_time(), 0.0);
  rig.controller.clear_traces_for_test();

  rig.controller.fail_write_calls = 1;
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.command_values[0], last_committed_command);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Abort)
    {
      found_abort = true;
      EXPECT_TRUE(trace.candidate_write_attempted);
      EXPECT_FALSE(trace.candidate_write_ok);
      EXPECT_TRUE(trace.write_attempted);
      EXPECT_TRUE(trace.write_ok);
      EXPECT_FALSE(trace.committed);
      EXPECT_EQ(
        trace.reason,
        static_cast<int32_t>(admittance_controller::StopReason::WriteFailure));
    }
  }
  EXPECT_TRUE(found_abort);
}

TEST(MoonJtacControllerTest, stop_write_failure_reports_unconfirmed_fault)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  rig.controller.clear_traces_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 正常候选与停止候选的写入都失败：不提交轨迹或停止状态；本周期改为写入
  // 故障保持命令，并产生“停止未确认”的故障结果，控制器进入 Fault。
  rig.controller.fail_write_calls = 2;
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Fault);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * failed_context = rig.controller.active_context_for_test();
  ASSERT_NE(failed_context, nullptr);
  EXPECT_EQ(failed_context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_TRUE(failed_context->stop_unconfirmed);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Abort)
    {
      found_abort = true;
      EXPECT_TRUE(trace.candidate_write_attempted);
      EXPECT_FALSE(trace.candidate_write_ok);
      EXPECT_FALSE(trace.committed);
      EXPECT_EQ(
        trace.reason,
        static_cast<int32_t>(admittance_controller::StopReason::WriteFailure));
      EXPECT_EQ(
        trace.stop_failure_reason,
        static_cast<int32_t>(admittance_controller::StopReason::WriteFailure));
    }
  }
  EXPECT_TRUE(found_abort);

  // Fault 状态不接受新目标；必须重新配置/激活后才能恢复。
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::REJECT);
}

TEST(MoonJtacControllerTest, goal_reception_rejects_moving_arm)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  // 发布一份包含实际非零速度的接管快照。
  rig.velocity_values = {0.2, 0.2};
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_FALSE(rig.controller.takeover_verified_for_test());
  // 实际仍在运动时不能把目标当作静止起点接收。
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::REJECT);
  EXPECT_FALSE(rig.controller.goal_active_for_test());
}

TEST(MoonJtacControllerTest, goal_takeover_rejects_velocity_mismatch)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  // 准备时快照速度为零，接管前实际速度变为 0.2，超过 start_velocity_tolerance。
  rig.velocity_values = {0.2, 0.2};
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason, admittance_controller::StopReason::StartRejected);
}

TEST(MoonJtacControllerTest, velocity_unavailable_blocks_takeover_until_history)
{
  MoonControllerRig rig;
  // 不声明硬件速度状态接口，只能使用反馈差分；首周期没有差分历史。
  ASSERT_TRUE(rig.setup(
    1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
    "test_moon_jtac_controller", "~/follow_joint_trajectory",
    true, 1.9, 0.0, 1.0, 1e-3, 1e-3, false));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 激活快照没有有效速度，目标接收必须拒绝。
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::REJECT);

  // 第一个周期没有上一帧差分，仍不可用。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_FALSE(rig.controller.takeover_verified_for_test());
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::REJECT);

  // 第二个周期已有完整差分历史且仍静止，接管条件成立。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_TRUE(rig.controller.takeover_verified_for_test());
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
  rig.controller.release_reserved_goal_for_test();
}

TEST(MoonJtacControllerTest, goal_reception_reserves_slot_and_rejects_concurrent)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());

  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
  EXPECT_TRUE(rig.controller.goal_active_for_test());
  // 第一个目标已预留账本槽位；第二个并发目标必须被拒绝。
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::REJECT);

  rig.controller.release_reserved_goal_for_test();
  EXPECT_FALSE(rig.controller.goal_active_for_test());
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
  rig.controller.release_reserved_goal_for_test();
}

TEST(MoonJtacControllerTest, cancel_request_identity_ignores_old_goal)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  const double committed = rig.controller.active_trajectory_time();
  ASSERT_EQ(committed, 0.0);

  // 身份不匹配的旧取消：只消费，不影响当前目标。
  rig.controller.enqueue_cancel_for_test(false);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.01);

  // 身份匹配后进入取消处理，停止写入成功并回到 Hold 后才产生结果。
  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.01);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Cancelled);
}

TEST(MoonJtacControllerTest, cancel_before_start_generates_no_motion)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  // 未来启动时间戳，目标尚未接管。
  ASSERT_TRUE(rig.controller.inject_pending_goal(10000000000LL, {0.1, 0.2}));
  rig.controller.enqueue_cancel_for_test(true);
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  EXPECT_DOUBLE_EQ(rig.command_values[1], 0.2);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Cancelled);
}

TEST(MoonJtacControllerTest, pending_goal_slot_is_registered_before_context_access)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  // 未来时间戳：目标保持 Pending，本周期只读取其上下文，不启动。
  ASSERT_TRUE(rig.controller.inject_pending_goal(10000000000LL, {0.1, 0.2}));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);

  // 写命令时刻仍在访问待接管槽位：必须先登记，非实时回收才能等待本周期结束。
  const auto & observation = rig.controller.write_point_guard_observation();
  ASSERT_TRUE(observation.valid);
  EXPECT_EQ(observation.pending_slot, 0u);
  EXPECT_GT(observation.pending_access, 0u);
}

TEST(MoonJtacControllerTest, early_return_paths_release_rt_slot_registration)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const size_t slot = rig.controller.active_slot_for_test();
  ASSERT_NE(slot, moon_jtac_controller::GoalLedger::kInvalidSlot);

  // 非法周期：在读取反馈与 pending 之前返回；登记由 RAII 释放，目标不结案。
  const auto invalid_period = rclcpp::Duration::from_seconds(0.0);
  EXPECT_EQ(
    rig.controller.update(rclcpp::Time(0), invalid_period),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(rig.controller.slot_access_count_for_test(slot), 0u);
  EXPECT_TRUE(rig.controller.has_active_goal_for_test());

  // 反馈失效：结案后返回；同样必须释放登记，不能把槽位留作已访问。
  rig.position_values[0] = std::numeric_limits<double>::quiet_NaN();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  EXPECT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(rig.controller.slot_access_count_for_test(slot), 0u);
  EXPECT_FALSE(rig.controller.has_active_goal_for_test());
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
}

TEST(MoonJtacControllerTest, newly_taken_over_goal_is_registered_in_first_update)
{  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);

  // 首次接管在本周期把 core_.current_goal_slot_ 切换到 pending 槽位；
  // 该槽位在命令写入点必须已有实时访问登记，而不是等到下一周期。
  const auto & observation = rig.controller.write_point_guard_observation();
  ASSERT_TRUE(observation.valid);
  EXPECT_EQ(observation.current_slot, observation.pending_slot);
  EXPECT_GT(observation.current_access, 0u);
}

TEST(MoonJtacControllerTest, stop_generation_failure_emits_diagnostic_without_rt_log)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  // 停止生成失败后故障路径要写入保持命令；放宽最终加速度检查，
  // 让“保持命令从非零速度阶跃到零”不影响本用例要验证的诊断路径。
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  // 停止生成失败：候选缓冲尺寸失效，下一周期无法生成停止命令。
  rig.controller.clear_stop_candidate_buffers_for_test();
  rig.controller.enqueue_cancel_for_test(true);
  rig.controller.clear_traces_for_test();

  const rcutils_logging_output_handler_t previous_handler =
    rcutils_logging_get_output_handler();
  g_log_messages.store(0, std::memory_order_release);
  rcutils_logging_set_output_handler(counting_log_output);
  const auto update_result = rig.controller.update(rclcpp::Time(0), period);
  const int rt_log_messages = g_log_messages.load(std::memory_order_acquire);

  // 实时线程只提交诊断事件，不直接打印日志。
  EXPECT_EQ(update_result, controller_interface::return_type::OK);
  EXPECT_EQ(rt_log_messages, 0);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_TRUE(context->stop_unconfirmed);
  EXPECT_EQ(
    context->original_reason, admittance_controller::StopReason::Cancel);
  EXPECT_EQ(
    context->stop_failure_reason,
    admittance_controller::StopReason::StopNotAvailable);

  // 非实时消费者取出 trace 后才输出日志。
  g_log_messages.store(0, std::memory_order_release);
  rig.controller.publish_traces_for_test();
  const int non_rt_log_messages = g_log_messages.load(std::memory_order_acquire);
  rcutils_logging_set_output_handler(previous_handler);
  EXPECT_GT(non_rt_log_messages, 0);
}

TEST(MoonJtacControllerTest, stop_write_failure_emits_diagnostic_without_rt_log)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  rig.controller.clear_traces_for_test();

  // 正常候选、停止候选和最终故障保持命令的写入全部失败：
  // 本周期以“停止未确认”结案，但实时线程不得直接打印。
  rig.controller.fail_write_calls = 3;
  const rcutils_logging_output_handler_t previous_handler =
    rcutils_logging_get_output_handler();
  g_log_messages.store(0, std::memory_order_release);
  rcutils_logging_set_output_handler(counting_log_output);
  const auto update_result = rig.controller.update(rclcpp::Time(0), period);
  const int rt_log_messages = g_log_messages.load(std::memory_order_acquire);
  rcutils_logging_set_output_handler(previous_handler);

  EXPECT_EQ(update_result, controller_interface::return_type::ERROR);
  EXPECT_EQ(rt_log_messages, 0);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_TRUE(context->stop_unconfirmed);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::WriteFailure);

  bool found = false;
  moon_jtac_controller::ExecutionTrace trace;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (
      trace.kind == moon_jtac_controller::TraceKind::Anomaly &&
      trace.stop_failure_reason != 0)
    {
      found = true;
      EXPECT_EQ(
        trace.stop_failure_reason,
        static_cast<int32_t>(admittance_controller::StopReason::WriteFailure));
    }
  }
  EXPECT_TRUE(found);
}

TEST(MoonJtacControllerTest, cancel_at_first_takeover_does_not_start)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  // stamp=0 表示本周期即可接管；取消先于启动处理。
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  rig.controller.enqueue_cancel_for_test(true);
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Cancelled);
}

TEST(MoonJtacControllerTest, cancel_during_endpoint_wait_stops_and_cancels)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_TRUE(rig.controller.force_endpoint_wait_for_test());
  const double committed = rig.controller.active_trajectory_time();

  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), committed);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Cancelled);
  EXPECT_FALSE(context->stop_unconfirmed);
}

TEST(MoonJtacControllerTest, replay_observation_records_endpoint_nominal)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_TRUE(rig.controller.force_endpoint_wait_for_test());
  ASSERT_EQ(
    rig.controller.active_context_for_test()->phase,
    moon_jtac_controller::GoalPhase::EndpointWait);
  // 让实际位置偏离名义终点，避免本周期直接满足完成条件而跳过末端候选。
  rig.position_values[0] = 0.15;

  rig.controller.begin_replay_capture();
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);

  moon_jtac_controller::ExecutionTrace traces[4];
  const size_t trace_count =
    rig.controller.drain_traces_for_test(traces, 4);
  ASSERT_GE(trace_count, 1u);
  const auto & trace = traces[trace_count - 1];
  EXPECT_EQ(trace.nominal_source, 2);
  const auto observation =
    rig.controller.replay_joint_observation_for_test(trace.nominal_source);
  EXPECT_TRUE(observation.nominal_valid);
  EXPECT_EQ(observation.joint_count, 2u);
  EXPECT_DOUBLE_EQ(observation.nominal_position[0], 0.1);
  EXPECT_DOUBLE_EQ(observation.nominal_position[1], 0.2);
  EXPECT_DOUBLE_EQ(observation.nominal_velocity[0], 0.0);
  EXPECT_DOUBLE_EQ(observation.nominal_velocity[1], 0.0);

  jtac_replay::CheckAttempt checks[jtac_replay::kMaxChecks];
  const size_t check_count = rig.controller.replay_check_attempts_for_test(
    checks, jtac_replay::kMaxChecks);
  ASSERT_EQ(check_count, 1u);
  EXPECT_TRUE(checks[0].accepted);
  EXPECT_EQ(checks[0].joint_count, 2u);
}

TEST(MoonJtacControllerTest, cancel_during_stop_keeps_first_stop_cause)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  // 先累积非零命令速度，确保停止需要多个周期。
  for (int cycle = 0; cycle < 10; ++cycle)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
  }
  const double committed = rig.controller.active_trajectory_time();

  // 参数版本变化先触发停止；停止尚未完成时又收到取消。
  rig.controller.bump_parameter_version_for_test();
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Stopping);
  ASSERT_EQ(rig.controller.ready_result_count(), 0u);

  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_TRUE(rig.run_until_result());
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), committed);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  // 第一次停止原因优先：取消不能把已开始的异常停止改写成正常取消。
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::ParameterChanged);
  EXPECT_FALSE(context->stop_unconfirmed);
}

TEST(MoonJtacControllerTest, cancel_stop_failure_reports_aborted_not_cancelled)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  rig.controller.enqueue_cancel_for_test(true);
  rig.controller.fail_write_calls = 1;

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  // 停止命令写入失败：不能报告正常取消完成，必须进入 Fault 并给出故障结果。
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(context->original_reason, admittance_controller::StopReason::Cancel);
  EXPECT_TRUE(context->stop_unconfirmed);
}

TEST(MoonJtacControllerTest, stale_pending_identity_does_not_start_goal)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  rig.controller.corrupt_pending_identity_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->phase, moon_jtac_controller::GoalPhase::Pending);
}

TEST(MoonJtacControllerTest, parameter_version_change_before_start_aborts_goal)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  // 准备阶段结束时固化了版本；接管前出现任何运动配置变化都必须拒绝启动，
  // 不能出现“按旧限值验证、按新参数执行”。
  rig.controller.bump_parameter_version_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  EXPECT_DOUBLE_EQ(rig.command_values[0], 0.1);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason, admittance_controller::StopReason::ParameterChanged);
}

TEST(MoonJtacControllerTest, admittance_version_change_before_start_aborts_goal)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  rig.controller.bump_admittance_parameter_version_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason, admittance_controller::StopReason::ParameterChanged);
}

TEST(MoonJtacControllerTest, stop_version_change_before_start_aborts_goal)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  rig.controller.bump_stop_parameter_version_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason, admittance_controller::StopReason::ParameterChanged);
}

TEST(MoonJtacControllerTest, fixed_configuration_rejects_motion_and_stop_in_hold)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  const uint64_t motion_before =
    rig.controller.motion_parameter_version_for_test();
  const uint64_t stop_before =
    rig.controller.stop_parameter_version_for_test();
  const double settle_before = rig.controller.stop_settle_duration();

  const auto motion = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter(
      "max_velocity", std::vector<double>{2.0, 2.0})});
  EXPECT_FALSE(motion.successful);
  EXPECT_NE(motion.reason.find("固定配置"), std::string::npos);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(
    rig.controller.motion_parameter_version_for_test(), motion_before);

  const auto stop = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("stop.stop_settle_duration", 0.05)});
  EXPECT_FALSE(stop.successful);
  EXPECT_NE(stop.reason.find("停止并重新加载"), std::string::npos);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(rig.controller.stop_parameter_version_for_test(), stop_before);
  EXPECT_DOUBLE_EQ(rig.controller.stop_settle_duration(), settle_before);
}

TEST(MoonJtacControllerTest, fixed_configuration_rejects_updates_while_running_and_stopping)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup(
    1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
    "test_moon_jtac_controller", "~/follow_joint_trajectory",
    true, 1.9, 0.1));
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Running);
  const uint64_t motion_before =
    rig.controller.motion_parameter_version_for_test();
  const auto running = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter(
      "max_velocity", std::vector<double>{2.0, 2.0})});
  EXPECT_FALSE(running.successful);
  EXPECT_NE(running.reason.find("固定配置"), std::string::npos);
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(
    rig.controller.motion_parameter_version_for_test(), motion_before);

  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Stopping);
  const auto stopping = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("stop.stop_settle_duration", 0.2)});
  EXPECT_FALSE(stopping.successful);
  EXPECT_NE(stopping.reason.find("固定配置"), std::string::npos);
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
}

TEST(MoonJtacControllerTest, fixed_configuration_rejects_mixed_atomic_request)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  auto * fake = rig.controller.fake_admittance;
  ASSERT_NE(fake, nullptr);
  const int admittance_updates_before = fake->update_parameters_count;
  ASSERT_TRUE(rig.controller.trace_logging_enabled_for_test());
  const uint64_t motion_before =
    rig.controller.motion_parameter_version_for_test();

  // 同一原子事务混入诊断与运动参数：整次失败，诊断项也不能部分生效。
  const auto mixed = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("trace_logging_enabled", false),
     rclcpp::Parameter("max_velocity", std::vector<double>{2.0, 2.0})});
  EXPECT_FALSE(mixed.successful);
  EXPECT_TRUE(rig.controller.trace_logging_enabled_for_test());
  EXPECT_EQ(
    rig.controller.motion_parameter_version_for_test(), motion_before);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(fake->update_parameters_count, admittance_updates_before);

  // 纯诊断项允许，但仍不改变任何运动/导纳/停止版本，也不重建导纳状态。
  const auto diagnostic = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("trace_logging_enabled", false)});
  EXPECT_TRUE(diagnostic.successful);
  EXPECT_FALSE(rig.controller.trace_logging_enabled_for_test());
  EXPECT_EQ(
    rig.controller.motion_parameter_version_for_test(), motion_before);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(fake->update_parameters_count, admittance_updates_before);
}

TEST(MoonJtacControllerTest, reload_after_cleanup_applies_new_fixed_configuration)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  ASSERT_DOUBLE_EQ(rig.controller.stop_settle_duration(), 0.0);
  const uint64_t stop_version_before =
    rig.controller.stop_parameter_version_for_test();

  // 固定模式下运行中拒绝；cleanup 后配置期允许修改，重新 configure 读取新值。
  ASSERT_EQ(
    rig.controller.on_cleanup(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  const auto changed = rig.controller.node_for_test()->set_parameter(
    rclcpp::Parameter("stop.stop_settle_duration", 0.02));
  EXPECT_TRUE(changed.successful);
  ASSERT_EQ(
    rig.controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(rig.controller.stop_settle_duration(), 0.02);
  EXPECT_GT(
    rig.controller.stop_parameter_version_for_test(), stop_version_before);
  ASSERT_EQ(
    rig.controller.on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_FALSE(rig.controller.goal_active_for_test());
}

TEST(MoonJtacControllerTest, configuration_record_is_bound_to_each_configure)
{
  const auto directory = std::filesystem::temp_directory_path() /
    ("moon_jtac_config_" + std::to_string(
      std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::remove_all(directory);
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup(
    1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
    "test_moon_jtac_controller", "~/follow_joint_trajectory",
    true, 1.9, 0.0, 1.0, 1e-3, 1e-3, true,
    "单臂低速验证配置", "config/jtac_mode.yaml#arms.left",
    directory.string()));

  EXPECT_EQ(
    rig.controller.configuration_name_for_test(), "单臂低速验证配置");
  EXPECT_EQ(
    rig.controller.configuration_source_for_test(),
    "config/jtac_mode.yaml#arms.left");
  EXPECT_FALSE(rig.controller.configuration_session_id_for_test().empty());
  EXPECT_EQ(
    rig.controller.configuration_parameter_digest_for_test().rfind("fnv1a64:", 0),
    0u);
  EXPECT_FALSE(rig.controller.configuration_default_tolerances_for_test().empty());
  const std::string identity =
    rig.controller.configuration_identity_json_for_test();
  EXPECT_NE(identity.find("\"name\":\"单臂低速验证配置\""), std::string::npos);
  EXPECT_NE(identity.find("\"session_id\":\""), std::string::npos);

  size_t record_files = 0;
  std::string record_text;
  for (const auto & entry : std::filesystem::directory_iterator(directory))
  {
    if (entry.path().extension() != ".json")
    {
      continue;
    }
    ++record_files;
    std::ifstream stream(entry.path());
    record_text.assign(
      std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
  }
  ASSERT_EQ(record_files, 1u);
  EXPECT_NE(
    record_text.find("\"configuration_name\":\"单臂低速验证配置\""),
    std::string::npos);
  EXPECT_NE(record_text.find("\"parameter_digest\":\"fnv1a64:"), std::string::npos);
  EXPECT_NE(record_text.find("\"default_tolerances\":{"), std::string::npos);
  EXPECT_NE(record_text.find("\"parameters\":{"), std::string::npos);
  EXPECT_NE(record_text.find("\"fixed_configuration\":true"), std::string::npos);
  EXPECT_NE(record_text.find("\"code_version\":\""), std::string::npos);

  const std::string first_session =
    rig.controller.configuration_session_id_for_test();
  const std::string first_digest =
    rig.controller.configuration_parameter_digest_for_test();

  // 磁盘配置在运行中“改变”只能通过重新加载体现：cleanup 后修改并重新 configure。
  ASSERT_EQ(
    rig.controller.on_cleanup(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  const auto changed = rig.controller.node_for_test()->set_parameter(
    rclcpp::Parameter("stop.stop_settle_duration", 0.02));
  ASSERT_TRUE(changed.successful);
  ASSERT_EQ(
    rig.controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  EXPECT_NE(
    rig.controller.configuration_session_id_for_test(), first_session);
  EXPECT_NE(
    rig.controller.configuration_parameter_digest_for_test(), first_digest);
  EXPECT_EQ(
    rig.controller.configuration_name_for_test(), "单臂低速验证配置");
  record_files = 0;
  for (const auto & entry : std::filesystem::directory_iterator(directory))
  {
    if (entry.path().extension() == ".json")
    {
      ++record_files;
    }
  }
  EXPECT_EQ(record_files, 2u);
  std::filesystem::remove_all(directory);
}

TEST(MoonJtacControllerTest, stop_and_exit_cancels_goal_and_confirms_stop)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Running);

  const auto response = rig.controller.request_stop_and_exit_for_test();
  EXPECT_TRUE(response->success);
  EXPECT_NE(response->message.find("goal_id=1"), std::string::npos);
  EXPECT_EQ(
    rig.controller.exit_phase_for_test(),
    TestableMoonJtacController::kExitStopping);
  EXPECT_FALSE(rig.controller.exit_stop_confirmed_for_test());

  // 退出请求后拒绝新目标，即使随后已经回到 Hold。
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::REJECT);

  ASSERT_TRUE(rig.run_until_result());
  // 注入目标没有 Action handle：终态发送失败时不能允许卸载。
  rig.controller.deliver_goal_results_for_test();
  rig.controller.update_exit_state_for_test();
  EXPECT_EQ(
    rig.controller.exit_phase_for_test(),
    TestableMoonJtacController::kExitStopping);
  EXPECT_TRUE(rig.controller.exit_stop_confirmed_for_test());
  EXPECT_EQ(rig.controller.pending_result_count_for_test(), 1u);
  rig.controller.acknowledge_pending_results_for_test();
  rig.controller.update_exit_state_for_test();
  EXPECT_EQ(
    rig.controller.exit_phase_for_test(),
    TestableMoonJtacController::kExitStopped);
  EXPECT_TRUE(rig.controller.exit_stop_confirmed_for_test());
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Hold);
}

TEST(MoonJtacControllerTest, stop_and_exit_does_not_claim_confirmation_while_moving)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Running);
  const auto response = rig.controller.request_stop_and_exit_for_test();
  ASSERT_TRUE(response->success);
  // 只发出取消，不立即宣称停止；停止确认必须来自后续多周期停止。
  rig.controller.update_exit_state_for_test();
  EXPECT_FALSE(rig.controller.exit_stop_confirmed_for_test());
}

TEST(MoonJtacControllerTest, stop_and_exit_accepts_empty_ledger_after_stationary_hold)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 100; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(cycle * 10000000LL), period),
      controller_interface::return_type::OK);
  }
  ASSERT_TRUE(rig.controller.takeover_verified_for_test());
  // 空账本没有活动/预留目标，也没有待发送结果；空槽位仍会返回 context
  // 存储地址，退出门槛必须按状态判断，不能按 context 是否为空判断。
  ASSERT_EQ(rig.controller.pending_result_count_for_test(), 0u);
  ASSERT_EQ(rig.controller.ready_result_count(), 0u);
  ASSERT_TRUE(rig.controller.request_stop_and_exit_for_test()->success);
  rig.controller.update_exit_state_for_test();
  EXPECT_EQ(
    rig.controller.exit_phase_for_test(),
    TestableMoonJtacController::kExitStopped);
  EXPECT_TRUE(rig.controller.exit_stop_confirmed_for_test());
}

TEST(MoonJtacControllerTest, stop_and_exit_rejects_pending_goal_before_takeover)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 100; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(cycle * 10000000LL), period),
      controller_interface::return_type::OK);
  }
  ASSERT_TRUE(rig.controller.takeover_verified_for_test());
  ASSERT_TRUE(rig.controller.inject_pending_goal(0, {0.1, 0.2}));
  ASSERT_TRUE(rig.controller.request_stop_and_exit_for_test()->success);
  // 即使 Hold 已静止，尚未接管/尚未结案的预留目标仍阻止卸载。
  rig.controller.update_exit_state_for_test();
  EXPECT_EQ(rig.controller.exit_phase_for_test(), TestableMoonJtacController::kExitStopping);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.ready_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(
    context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::Deactivated);
}

TEST(MoonJtacControllerTest, stop_and_exit_fault_is_not_reported_as_confirmed)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_TRUE(rig.controller.request_stop_and_exit_for_test()->success);
  ASSERT_TRUE(rig.controller.force_fault_for_test());
  rig.controller.update_exit_state_for_test();
  EXPECT_EQ(
    rig.controller.exit_phase_for_test(),
    TestableMoonJtacController::kExitFault);
  EXPECT_FALSE(rig.controller.exit_stop_confirmed_for_test());
  // Fault 后不自动回退，也不接受新目标恢复运动。
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::REJECT);
}

TEST(MoonJtacControllerTest, action_tolerance_override_is_goal_scoped)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  const std::string digest_before =
    rig.controller.configuration_parameter_digest_for_test();
  double default_goal_position = -1.0;
  for (const auto & entry :
    rig.controller.configuration_default_tolerances_for_test())
  {
    if (entry.first == "goal.default_position")
    {
      default_goal_position = std::stod(entry.second);
    }
  }
  EXPECT_DOUBLE_EQ(default_goal_position, 0.01);

  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  const auto before = rig.controller.feedback_snapshot_for_test();
  ASSERT_TRUE(before.goal_tolerances_available);
  EXPECT_EQ(before.goal_action_override_count, 0u);
  EXPECT_EQ(
    std::string(before.configuration_parameter_digest.data()), digest_before);

  control_msgs::msg::JointTolerance tolerance;
  tolerance.name = "joint1";
  tolerance.position = 0.02;
  tolerance.velocity = 0.0;
  ASSERT_TRUE(
    rig.controller.set_active_goal_tolerances_for_test({tolerance}, 0.5));
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  const auto after = rig.controller.feedback_snapshot_for_test();
  ASSERT_TRUE(after.goal_tolerances_available);
  EXPECT_EQ(after.goal_action_override_count, 1u);
  EXPECT_DOUBLE_EQ(after.goal_position_tolerance[0], 0.02);
  EXPECT_EQ(
    after.goal_position_tolerance_source[0],
    static_cast<uint8_t>(
      moon_jtac_controller::ToleranceSource::Action));
  EXPECT_DOUBLE_EQ(after.action_goal_time_tolerance, 0.5);
  EXPECT_EQ(
    rig.controller.configuration_parameter_digest_for_test(), digest_before);
  EXPECT_DOUBLE_EQ(default_goal_position, 0.01);

  // 纯诊断参数更新仍允许，但不改变配置身份或参数摘要。
  const auto diagnostic = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("trace_logging_enabled", false)});
  EXPECT_TRUE(diagnostic.successful);
  EXPECT_EQ(
    rig.controller.configuration_parameter_digest_for_test(), digest_before);
}

TEST(MoonJtacControllerTest, stop_parameter_update_is_deferred_until_idle)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  const uint64_t stop_version_before =
    rig.controller.stop_parameter_version_for_test();
  ASSERT_DOUBLE_EQ(rig.controller.stop_settle_duration(), 0.0);

  // 通过节点写入会同时触发控制器的边界回调和 generated ParamListener；
  // 有活动目标时只记录为延迟，不改变实时停止参数。
  const auto result = rig.controller.node_for_test()->set_parameter(
    rclcpp::Parameter("stop.stop_settle_duration", 0.02));
  EXPECT_TRUE(result.successful);
  EXPECT_TRUE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(
    rig.controller.stop_parameter_version_for_test(), stop_version_before);
  rig.controller.apply_parameters_if_idle_for_test();
  EXPECT_EQ(
    rig.controller.stop_parameter_version_for_test(), stop_version_before);
  EXPECT_DOUBLE_EQ(rig.controller.stop_settle_duration(), 0.0);

  // 目标结束后空闲时才应用，并提升停止参数版本。
  rig.controller.release_active_goal_for_test();
  ASSERT_TRUE(rig.controller.force_hold_for_test());
  rig.controller.apply_parameters_if_idle_for_test();
  EXPECT_EQ(
    rig.controller.stop_parameter_version_for_test(), stop_version_before + 1);
  EXPECT_DOUBLE_EQ(rig.controller.stop_settle_duration(), 0.02);
}

TEST(MoonJtacControllerTest, invalid_stop_array_is_reported_rejected)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  const uint64_t stop_version_before =
    rig.controller.stop_parameter_version_for_test();
  ASSERT_EQ(rig.controller.stop_deceleration().size(), 2u);
  const double previous_deceleration = rig.controller.stop_deceleration()[0];

  // 长度与关节数不一致的停止数组：事务本身可以写入参数服务器，但控制器
  // 在非实时应用时拒绝它，保留旧快照并明确报告 rejected；版本不递增。
  const auto result = rig.controller.node_for_test()->set_parameter(
    rclcpp::Parameter(
      "stop.stop_deceleration", std::vector<double>{1.0, 1.0, 1.0}));
  EXPECT_TRUE(result.successful);
  EXPECT_TRUE(rig.controller.has_pending_parameter_update_for_test());
  rig.controller.apply_parameters_if_idle_for_test();
  EXPECT_EQ(
    rig.controller.stop_parameter_version_for_test(), stop_version_before);
  ASSERT_EQ(rig.controller.stop_deceleration().size(), 2u);
  EXPECT_DOUBLE_EQ(
    rig.controller.stop_deceleration()[0], previous_deceleration);
}

TEST(MoonJtacControllerTest, motion_parameter_update_while_running_is_deferred)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const int updates_before = fake->update_parameters_count;
  const uint64_t motion_version_before =
    rig.controller.motion_parameter_version_for_test();

  const auto result = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter(
      "admittance_controller.admittance.mass", std::vector<double>{1.0, 2.0})});
  EXPECT_TRUE(result.successful);
  // 执行中只记录，不触碰导纳规则，也不改变当前目标的版本。
  EXPECT_TRUE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(fake->update_parameters_count, updates_before);
  EXPECT_EQ(
    rig.controller.motion_parameter_version_for_test(), motion_version_before);

  // 下一个目标接收时才真正应用；应用后运动版本递增，旧目标不会被改写。
  ASSERT_TRUE(rig.controller.apply_pending_parameters_for_test());
  EXPECT_EQ(fake->update_parameters_count, updates_before + 1);
  EXPECT_GT(
    rig.controller.motion_parameter_version_for_test(), motion_version_before);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
}

TEST(MoonJtacControllerTest, idle_motion_parameter_update_applies_on_next_non_realtime_cycle)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  const int updates_before = fake->update_parameters_count;
  const uint64_t motion_version_before =
    rig.controller.motion_parameter_version_for_test();

  const auto result = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("admittance_controller.admittance.stiffness",
                       std::vector<double>{10.0, 20.0})});
  EXPECT_TRUE(result.successful);
  // 参数回调运行时新值尚未提交到参数服务器，不能在回调内同步应用。
  EXPECT_TRUE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(fake->update_parameters_count, updates_before);

  // 下一个非实时周期：空闲，应用并递增运动版本。
  rig.controller.apply_parameters_if_idle_for_test();
  EXPECT_EQ(fake->update_parameters_count, updates_before + 1);
  EXPECT_GT(
    rig.controller.motion_parameter_version_for_test(), motion_version_before);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
}

TEST(MoonJtacControllerTest, runtime_update_disabled_rejects_admittance_motion_change)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  rig.controller.set_runtime_update_flag_for_test(false);

  const auto result = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter(
      "admittance_controller.admittance.mass", std::vector<double>{1.0, 2.0})});
  EXPECT_FALSE(result.successful);
  EXPECT_NE(
    result.reason.find("enable_parameter_update_without_reactivation"),
    std::string::npos);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
}

TEST(MoonJtacControllerTest, immutable_parameter_update_is_rejected_after_configure)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  const auto result = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("action_name", std::string("other"))});
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("结构性"), std::string::npos);
}

TEST(MoonJtacControllerTest, diagnostic_parameter_update_applies_immediately)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  EXPECT_TRUE(rig.controller.trace_logging_enabled_for_test());
  const uint64_t motion_before =
    rig.controller.motion_parameter_version_for_test();
  const uint64_t admittance_before =
    rig.controller.admittance_parameter_version_for_test();
  const uint64_t stop_before = rig.controller.stop_parameter_version_for_test();

  const auto result = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("trace_logging_enabled", false),
     rclcpp::Parameter("feedback_rate_hz", 12.5),
     rclcpp::Parameter("diagnostic_rate_hz", 7.5)});
  EXPECT_TRUE(result.successful);
  // 诊断参数立即生效，但不会改变任何运动/停止版本。
  EXPECT_FALSE(rig.controller.trace_logging_enabled_for_test());
  EXPECT_DOUBLE_EQ(rig.controller.feedback_rate_for_test(), 12.5);
  EXPECT_DOUBLE_EQ(rig.controller.diagnostic_rate_for_test(), 7.5);
  EXPECT_EQ(rig.controller.motion_parameter_version_for_test(), motion_before);
  EXPECT_EQ(
    rig.controller.admittance_parameter_version_for_test(), admittance_before);
  EXPECT_EQ(rig.controller.stop_parameter_version_for_test(), stop_before);

  // 频率必须非负有限；非法请求不改变当前诊断值。
  const auto invalid = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("diagnostic_rate_hz", -1.0)});
  EXPECT_FALSE(invalid.successful);
  EXPECT_DOUBLE_EQ(rig.controller.diagnostic_rate_for_test(), 7.5);
}

TEST(MoonJtacControllerTest, feedback_status_reports_admittance_offset_and_command)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);

  const auto snapshot = rig.controller.feedback_snapshot_for_test();
  EXPECT_TRUE(snapshot.admittance_offset_valid);
  EXPECT_TRUE(snapshot.velocity_valid);
  EXPECT_NEAR(
    snapshot.offset_position[0], fake->correction_position, 1e-12);
  EXPECT_NEAR(
    snapshot.command_position[0] - snapshot.desired_position[0],
    fake->correction_position, 1e-12);

  const auto status = moon_jtac_controller::feedback_status_json(snapshot);
  EXPECT_NE(status.find("\"admittance_offset\":{\"available\":true"),
            std::string::npos);
  EXPECT_NE(status.find("\"command\":{\"positions\":"), std::string::npos);
  EXPECT_NE(status.find("\"actual_acceleration_available\":false"),
            std::string::npos);
}

TEST(MoonJtacControllerTest, final_feedback_marks_stopping_and_carries_goal_id)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);

  const auto snapshot = rig.controller.feedback_snapshot_for_test();
  EXPECT_TRUE(snapshot.final);
  EXPECT_EQ(snapshot.stop_phase, 1u);
  EXPECT_EQ(
    snapshot.execution_state,
    static_cast<uint8_t>(admittance_controller::ExecutionState::Stopping));
  EXPECT_EQ(snapshot.goal_id, 1u);
  EXPECT_GT(snapshot.joint_count, 0u);

  const auto status = moon_jtac_controller::feedback_status_json(snapshot);
  EXPECT_NE(status.find("\"phase\":\"stopping\""), std::string::npos);
  EXPECT_NE(status.find("\"stop_phase\":\"stopping\""), std::string::npos);
  EXPECT_NE(status.find("\"state\":\"Stopping\""), std::string::npos);
  EXPECT_NE(status.find("\"goal_id\":1"), std::string::npos);
  // 实际加速度不可用：诊断明确标记，不输出零数组冒充测量。
  EXPECT_NE(
    status.find("\"actual_acceleration_available\":false"), std::string::npos);
}

TEST(MoonJtacControllerTest, final_feedback_is_latched_until_goal_release)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 240 &&
    rig.controller.ready_result_count() == 0; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  ASSERT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.ready_context_for_test();
  ASSERT_NE(context, nullptr);
  const uint64_t old_goal_id = context->goal_id;
  size_t final_slot = moon_jtac_controller::GoalLedger::kInvalidSlot;
  for (size_t slot = 0; slot < moon_jtac_controller::GoalLedger::kSlotCount; ++slot)
  {
    if (rig.controller.final_feedback_sequence_for_test(slot) != 0)
    {
      final_slot = slot;
      break;
    }
  }
  ASSERT_NE(final_slot, moon_jtac_controller::GoalLedger::kInvalidSlot);
  const uint64_t final_sequence =
    rig.controller.final_feedback_sequence_for_test(final_slot);
  EXPECT_EQ(
    rig.controller.final_feedback_for_test(final_slot).goal_id, old_goal_id);
  EXPECT_TRUE(rig.controller.final_feedback_for_test(final_slot).final);

  // 发布线程尚未交付旧 final 时，新目标可以在另一个槽位开始并持续更新
  // 周期快照；旧槽位的 final 不能被覆盖或清除。
  ASSERT_TRUE(rig.controller.inject_running_goal());
  for (int cycle = 0; cycle < 10; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  EXPECT_EQ(
    rig.controller.final_feedback_sequence_for_test(final_slot), final_sequence);
  EXPECT_EQ(
    rig.controller.final_feedback_for_test(final_slot).goal_id, old_goal_id);
  EXPECT_EQ(
    rig.controller.final_feedback_for_test(final_slot).sequence, final_sequence);
}

TEST(MoonJtacControllerTest, endpoint_wait_does_not_succeed_while_feedback_lags)
{
  MoonControllerRig rig;
  // 关闭任务级路径/跟随保护以单独观察末端等待；0.05 s 控制器超时
  // 与 0.02 s Action 时间容差同时存在，较小的 Action 时限应触发。
  ASSERT_TRUE(rig.setup(0.05, 0.0, 0.0, false, 0.01, 0.01, 0.0, 0.0));
  rig.controller.relax_trajectory_acceleration_for_test(10.0);
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 0.5, 0.2));
  ASSERT_TRUE(rig.controller.set_active_goal_tolerances_for_test({}, 0.02));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  bool reached_endpoint = false;
  for (int cycle = 0; cycle < 80 && !reached_endpoint; ++cycle)
  {
    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    const auto * context = rig.controller.active_context_for_test();
    reached_endpoint =
      context != nullptr &&
      context->phase == moon_jtac_controller::GoalPhase::EndpointWait;
  }
  ASSERT_TRUE(reached_endpoint);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.5);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  // 反馈仍停在 {0.1, 0.2}，只是名义轨迹到达末端。
  EXPECT_DOUBLE_EQ(rig.position_values[0], 0.1);
  rig.controller.clear_traces_for_test();

  // 超时后同样进入受控停止；反馈从停止开始起跟随停止命令，确认后才结案。
  ASSERT_TRUE(rig.run_until_result(2000, true));
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.5);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::GoalTimeToleranceViolation);
  // 停止命令从最后已写命令继续制动，不沿用未提交的轨迹候选。
  EXPECT_NEAR(rig.command_values[0], 0.3, 1e-4);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_timeout = false;
  bool found_false_success = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Complete)
    {
      found_false_success = true;
    }
    if (
      trace.kind == moon_jtac_controller::TraceKind::Timeout &&
      trace.goal_check == 2)
    {
      found_timeout = true;
      EXPECT_EQ(
        trace.reason,
        static_cast<int32_t>(
          admittance_controller::StopReason::GoalTimeToleranceViolation));
      EXPECT_FALSE(trace.sampled);
    }
  }
  EXPECT_TRUE(found_timeout);
  EXPECT_FALSE(found_false_success);
}

TEST(MoonJtacControllerTest, endpoint_wait_waits_for_actual_motion_to_stop)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup(1.0));
  rig.feedback_follows_command = true;
  rig.controller.relax_trajectory_acceleration_for_test(10.0);
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 0.5, 0.2));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  bool reached_endpoint = false;
  for (int cycle = 0; cycle < 80 && !reached_endpoint; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
    const auto * context = rig.controller.active_context_for_test();
    reached_endpoint =
      context != nullptr &&
      context->phase == moon_jtac_controller::GoalPhase::EndpointWait;
  }
  ASSERT_TRUE(reached_endpoint);
  rig.controller.clear_traces_for_test();

  // 到达末端的下一周期：实际位置已经到达，但反馈差分速度仍非零，
  // 不能因为名义速度为零就报告成功。
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  moon_jtac_controller::ExecutionTrace trace;
  ASSERT_TRUE(rig.controller.pop_trace_for_test(trace));
  EXPECT_EQ(
    trace.goal_phase,
    static_cast<int32_t>(moon_jtac_controller::GoalPhase::EndpointWait));
  EXPECT_FALSE(trace.sampled);
  EXPECT_DOUBLE_EQ(trace.sampled_time, 0.5);
  EXPECT_EQ(trace.goal_check, 2);
  EXPECT_GT(trace.goal_velocity_error, 0.01);

  // 实际运动停止后才进入停止确认，并产生成功结果。
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->phase, moon_jtac_controller::GoalPhase::ResultPending);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Succeeded);
  // 正常完成建立保持基准：保持点就是停止时最后写入的端点命令。
  EXPECT_NEAR(rig.controller.hold_positions()[0], 0.3, 1e-12);
  EXPECT_NEAR(rig.controller.hold_positions()[1], 0.4, 1e-12);

  bool found_complete = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Complete)
    {
      found_complete = true;
      EXPECT_EQ(trace.goal_check, 1);
      EXPECT_FALSE(trace.sampled);
      EXPECT_DOUBLE_EQ(trace.sampled_time, 0.5);
      EXPECT_TRUE(trace.write_ok);
      EXPECT_FALSE(trace.committed);
    }
  }
  EXPECT_TRUE(found_complete);

  // 结果投递并释放槽位后，新目标从 tau=0 开始，不继承旧目标状态。
  // 模拟机械臂已回到新目标起点，避免旧终点触发路径容差。
  rig.controller.release_active_goal_for_test();
  rig.position_values = {0.1, 0.2};
  rig.velocity_values = {0.0, 0.0};
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 0.5, 0.1));
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
}

TEST(MoonJtacControllerTest, admittance_offset_prevents_endpoint_success)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  // 收紧目标位置容差到 1e-3，使导纳的 5e-3 偏移无法被当作到位；
  // 偏移同时小于单周期速度限值，避免测试在起点就触发速度检查。
  ASSERT_TRUE(rig.setup(0.05, 0.0, 0.0, true, 0.001, 0.01));
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  fake->correction_position = 0.005;
  fake->correction_velocity = 0.0;
  fake->correction_acceleration = 0.0;
  rig.feedback_follows_command = true;
  rig.controller.relax_trajectory_acceleration_for_test(10.0);
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 0.5, 0.2));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  bool aborted = false;
  for (int cycle = 0; cycle < 80 && !aborted; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
    aborted = rig.controller.state() == admittance_controller::ExecutionState::Hold;
  }
  ASSERT_TRUE(aborted);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  // 没有 Action 时间容差时，控制器级完成超时是绑定限制，原因单独记录。
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::GoalCompletionTimeout);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_complete = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Complete)
    {
      found_complete = true;
    }
  }
  EXPECT_FALSE(found_complete);
}

TEST(MoonJtacControllerTest, tolerance_checks_separate_goal_completion_and_following)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);

  const std::vector<double> goal = {0.5, 0.6};
  const std::vector<double> zero = {0.0, 0.0};
  rig.controller.set_endpoint_for_test(goal, zero);
  rig.controller.set_feedback_positions_for_test(goal);
  rig.controller.set_actual_velocity_for_test(zero);
  rig.controller.set_last_written_for_test(goal);
  moon_jtac_controller::ExecutionTrace trace;
  admittance_controller::FaultDetail detail;

  EXPECT_TRUE(rig.controller.standard_goal_for_test(*context, trace, detail));
  EXPECT_TRUE(rig.controller.completion_for_test(*context, trace, detail));
  EXPECT_TRUE(rig.controller.following_for_test(*context, trace, detail));

  // Action 目标容差只看实际反馈与名义终点；命令偏离由收尾条件单独判断。
  rig.controller.set_feedback_positions_for_test({0.53, 0.6});
  EXPECT_FALSE(rig.controller.standard_goal_for_test(*context, trace, detail));
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::GoalToleranceViolation);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::GoalPosition);
  // 命令仍在目标上，收尾命令条件本身通过。
  EXPECT_TRUE(rig.controller.completion_for_test(*context, trace, detail));

  // 目标速度容差独立：位置到位但仍在运动时标准目标检查不通过。
  rig.controller.set_feedback_positions_for_test(goal);
  rig.controller.set_actual_velocity_for_test({0.0, 0.05});
  EXPECT_FALSE(rig.controller.standard_goal_for_test(*context, trace, detail));
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::GoalVelocity);

  // 实际静止但最终命令偏离名义终点：项目收尾条件单独失败。
  rig.controller.set_actual_velocity_for_test(zero);
  rig.controller.set_last_written_for_test({0.5, 0.63});
  EXPECT_TRUE(rig.controller.standard_goal_for_test(*context, trace, detail));
  EXPECT_FALSE(rig.controller.completion_for_test(*context, trace, detail));
  EXPECT_EQ(
    detail.reason,
    admittance_controller::StopReason::CompletionConditionNotSatisfied);
  EXPECT_EQ(detail.joint, 1);
  EXPECT_EQ(
    detail.constraint,
    admittance_controller::ConstraintType::CompletionCommandPosition);

  // 命令在目标上但实际仍在运动：收尾静止条件单独失败。
  rig.controller.set_last_written_for_test(goal);
  rig.controller.set_actual_velocity_for_test({0.0, 0.05});
  EXPECT_FALSE(rig.controller.completion_for_test(*context, trace, detail));
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::CompletionVelocity);

  // 跟随保护使用实际反馈与已写命令，与 Action 目标容差无关。
  rig.controller.set_actual_velocity_for_test(zero);
  rig.controller.set_last_written_for_test({0.5, 0.8});
  EXPECT_FALSE(rig.controller.following_for_test(*context, trace, detail));
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::FollowingError);
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::FollowingPosition);
  EXPECT_EQ(detail.joint, 1);

  // Action -1 只关闭对应的目标速度检查，不关闭项目收尾速率条件。
  control_msgs::msg::JointTolerance tolerance;
  tolerance.name = "joint2";
  tolerance.position = 0.1;
  tolerance.velocity = -1.0;
  ASSERT_TRUE(rig.controller.set_active_goal_tolerances_for_test({tolerance}, 0.0));
  rig.controller.set_feedback_positions_for_test({0.5, 0.65});
  rig.controller.set_last_written_for_test(goal);
  rig.controller.set_actual_velocity_for_test({0.0, 0.05});
  EXPECT_TRUE(rig.controller.standard_goal_for_test(*context, trace, detail));
  EXPECT_FALSE(rig.controller.completion_for_test(*context, trace, detail));
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::CompletionVelocity);
}

TEST(MoonJtacControllerTest, tolerance_checks_at_boundary_and_unavailable_velocity)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);

  const std::vector<double> goal = {0.5, 0.6};
  const std::vector<double> zero = {0.0, 0.0};
  rig.controller.set_endpoint_for_test(goal, zero);
  rig.controller.set_last_written_for_test(goal);
  rig.controller.set_feedback_positions_for_test(goal);
  rig.controller.set_actual_velocity_for_test(zero);
  moon_jtac_controller::ExecutionTrace trace;
  admittance_controller::FaultDetail detail;

  // 容差边界包含等于：略小于限值通过，略大于限值拒绝。
  rig.controller.set_feedback_positions_for_test({0.505, 0.6});
  EXPECT_TRUE(rig.controller.standard_goal_for_test(*context, trace, detail));
  rig.controller.set_feedback_positions_for_test({0.51001, 0.6});
  EXPECT_FALSE(rig.controller.standard_goal_for_test(*context, trace, detail));
  EXPECT_EQ(detail.joint, 0);
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::GoalPosition);

  // 路径容差比较名义参考：0.1 恰好通过，略超即拒绝并给出关节/分量。
  rig.controller.set_feedback_positions_for_test({0.5, 0.2});
  std::vector<double> reference = {0.6, 0.2};
  const std::vector<double> reference_velocity = {0.0, 0.0};
  EXPECT_TRUE(
    rig.controller.path_for_test(
      *context, reference, reference_velocity, trace, detail));
  reference[0] = 0.60001;
  EXPECT_FALSE(
    rig.controller.path_for_test(
      *context, reference, reference_velocity, trace, detail));
  EXPECT_EQ(detail.joint, 0);
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::PathPosition);
  EXPECT_EQ(trace.check_joint, 0);

  // 速度不可用：不以零冒充有效速度。目标/收尾的速度容差返回 NotReady，
  // 而不是把未知速度当作零误差通过。
  rig.controller.set_feedback_positions_for_test(goal);
  rig.controller.set_actual_velocity_for_test(
    {100.0, 100.0}, moon_jtac_controller::VelocitySource::Unavailable);
  EXPECT_FALSE(rig.controller.standard_goal_for_test(*context, trace, detail));
  EXPECT_EQ(
    detail.status, admittance_controller::CheckStatus::NotReady);
  EXPECT_EQ(
    detail.reason,
    admittance_controller::StopReason::ToleranceUnavailable);
  EXPECT_FALSE(rig.controller.completion_for_test(*context, trace, detail));
  EXPECT_EQ(
    detail.status, admittance_controller::CheckStatus::NotReady);
  // 路径默认只启用位置检查；速度不可用不影响位置边界结果。
  rig.controller.set_feedback_positions_for_test({0.5, 0.2});
  EXPECT_TRUE(
    rig.controller.path_for_test(
      *context, {0.5, 0.2}, reference_velocity, trace, detail));
}

TEST(MoonJtacControllerTest, path_tolerance_violation_stops_without_accepting_candidate)
{
  MoonControllerRig rig;
  // 路径位置容差 0.05；关闭跟随保护以单独观察路径检查。
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, false, 0.01, 0.01, 0.05, 0.0));
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 2.0, 0.4));
  const auto period = rclcpp::Duration::from_seconds(0.01);
  rig.controller.clear_traces_for_test();

  bool stop_started = false;
  double command_at_stop_start = 0.0;
  double committed_before_failure = 0.0;
  for (int cycle = 0; cycle < 100 && !stop_started; ++cycle)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    if (rig.controller.state() == admittance_controller::ExecutionState::Stopping)
    {
      stop_started = true;
      command_at_stop_start = rig.command_values[0];
      committed_before_failure = rig.controller.active_trajectory_time();
      // 反馈侧开始跟随停止命令，使停止确认可以完成。
      rig.feedback_follows_command = true;
    }
  }
  ASSERT_TRUE(stop_started);
  // 停止尚未完成：不得产生正常中止结果。
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  int stop_cycles = 0;
  while (rig.controller.ready_result_count() == 0 && stop_cycles < 200)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    ++stop_cycles;
  }
  EXPECT_GT(stop_cycles, 1);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::PathToleranceViolation);
  // 超限周期的正常候选不写入；停止命令从最后已写命令继续向前制动，tau 不推进。
  EXPECT_GE(rig.command_values[0], command_at_stop_start - 1e-12);
  EXPECT_LE(rig.command_values[0], command_at_stop_start + 0.01);
  EXPECT_DOUBLE_EQ(
    rig.controller.active_trajectory_time(), committed_before_failure);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_path_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (
      trace.kind == moon_jtac_controller::TraceKind::Abort &&
      trace.reason ==
        static_cast<int32_t>(admittance_controller::StopReason::PathToleranceViolation) &&
      trace.path_check == 2)
    {
      found_path_abort = true;
      EXPECT_FALSE(trace.committed);
      EXPECT_TRUE(trace.write_ok);
      EXPECT_EQ(
        trace.output_source,
        static_cast<uint8_t>(moon_jtac_controller::OutputSource::Stopping));
      EXPECT_EQ(
        trace.check_component,
        static_cast<int32_t>(
          admittance_controller::ConstraintType::PathPosition));
    }
  }
  EXPECT_TRUE(found_path_abort);
}

TEST(MoonJtacControllerTest, following_protection_is_independent_of_action_tolerances)
{
  MoonControllerRig rig;
  // 路径容差关闭，跟随保护单独启用。
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, false, 0.01, 0.01, 0.0, 0.05));
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 2.0, 0.4));

  // 显式取消 Action 目标位置/速度检查；跟随保护不受 -1 影响。
  control_msgs::msg::JointTolerance joint1;
  joint1.name = "joint1";
  joint1.position = -1.0;
  joint1.velocity = -1.0;
  control_msgs::msg::JointTolerance joint2 = joint1;
  joint2.name = "joint2";
  ASSERT_TRUE(
    rig.controller.set_active_goal_tolerances_for_test({joint1, joint2}, 0.0));

  const auto period = rclcpp::Duration::from_seconds(0.01);
  rig.controller.clear_traces_for_test();
  // 先让反馈保持滞后以触发跟随保护；停止开始后再让反馈跟随停止命令。
  bool stop_started = false;
  for (int cycle = 0; cycle < 100 && !stop_started; ++cycle)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    stop_started =
      rig.controller.state() == admittance_controller::ExecutionState::Stopping;
    if (stop_started)
    {
      rig.feedback_follows_command = true;
    }
  }
  ASSERT_TRUE(stop_started);
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  int stop_cycles = 0;
  while (rig.controller.ready_result_count() == 0 && stop_cycles < 200)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    ++stop_cycles;
  }
  EXPECT_GT(stop_cycles, 1);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(
    context->original_reason, admittance_controller::StopReason::FollowingError);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_following_abort = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (
      trace.kind == moon_jtac_controller::TraceKind::Abort &&
      trace.reason ==
        static_cast<int32_t>(admittance_controller::StopReason::FollowingError) &&
      trace.following_check == 2)
    {
      found_following_abort = true;
      EXPECT_EQ(trace.path_check, 0);  // 路径检查未启用
      EXPECT_EQ(
        trace.check_component,
        static_cast<int32_t>(
          admittance_controller::ConstraintType::FollowingPosition));
    }
  }
  EXPECT_TRUE(found_following_abort);
}

TEST(MoonJtacControllerTest, path_tolerance_uses_nominal_not_admittance_command)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true, 0.01, 0.01, 0.001, 0.0));
  rig.feedback_follows_command = true;
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  fake->correction_position = 0.005;
  fake->correction_velocity = 0.0;
  fake->correction_acceleration = 0.0;
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 2.0, 0.4));
  const auto period = rclcpp::Duration::from_seconds(0.01);
  rig.controller.clear_traces_for_test();

  // 实际反馈等于导纳后的命令，但相对名义参考偏了 5e-3，超过 1e-3 路径容差。
  // 触发后必须经过多周期停止；反馈跟随停止命令，确认后才产生结果。
  ASSERT_TRUE(rig.run_until_result());
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::PathToleranceViolation);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_path = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.path_check == 2)
    {
      found_path = true;
    }
  }
  EXPECT_TRUE(found_path);
}

TEST(MoonJtacControllerTest, completion_condition_timeout_has_its_own_reason)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  // 目标位置容差允许 5e-3 的接触残差，但项目收尾命令条件只允许 1e-3。
  ASSERT_TRUE(rig.setup(
    0.05, 0.0, 0.0, true, 0.01, 0.01, 0.1, 0.0, 0.001, 0.01));
  rig.feedback_follows_command = true;
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  fake->correction_position = 0.005;
  fake->correction_velocity = 0.0;
  fake->correction_acceleration = 0.0;
  rig.controller.relax_trajectory_acceleration_for_test(10.0);
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 0.5, 0.2));
  const auto period = rclcpp::Duration::from_seconds(0.01);
  rig.controller.clear_traces_for_test();

  bool aborted = false;
  for (int cycle = 0; cycle < 80 && !aborted; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
    aborted = rig.controller.state() == admittance_controller::ExecutionState::Hold;
  }
  ASSERT_TRUE(aborted);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  // 标准目标位置已满足，失败来自项目收尾条件，而不是目标或停止超时。
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::CompletionConditionNotSatisfied);
  EXPECT_EQ(
    context->result_detail.constraint,
    admittance_controller::ConstraintType::CompletionCommandPosition);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_timeout = false;
  bool found_complete = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    if (trace.kind == moon_jtac_controller::TraceKind::Complete)
    {
      found_complete = true;
    }
    if (
      trace.kind == moon_jtac_controller::TraceKind::Timeout &&
      trace.completion_check == 2)
    {
      found_timeout = true;
      EXPECT_EQ(trace.goal_check, 1);
      EXPECT_EQ(trace.completion_check, 2);
      EXPECT_EQ(
        trace.reason,
        static_cast<int32_t>(
          admittance_controller::StopReason::CompletionConditionNotSatisfied));
    }
  }
  EXPECT_TRUE(found_timeout);
  EXPECT_FALSE(found_complete);
}

TEST(MoonJtacControllerTest, feedback_reports_nominal_desired_and_signed_error)
{
  MoonControllerRig rig;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  rig.feedback_follows_command = true;
  auto * fake = rig.controller.fake_admittance;
  rig.controller.relax_command_acceleration_for_test(100.0);
  ASSERT_NE(fake, nullptr);
  fake->correction_position = 0.001;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  moon_jtac_controller::ExecutionTrace first;
  moon_jtac_controller::ExecutionTrace second;
  ASSERT_TRUE(rig.controller.pop_trace_for_test(first));
  ASSERT_TRUE(rig.controller.pop_trace_for_test(second));

  std::vector<double> desired;
  std::vector<double> actual;
  std::vector<double> error;
  ASSERT_TRUE(rig.controller.feedback_for_test(desired, actual, error));
  ASSERT_EQ(desired.size(), 2u);
  // Action desired 是名义参考，不是导纳后的最终命令。
  EXPECT_NEAR(desired[0], second.reference_position0, 1e-12);
  EXPECT_GT(std::abs(desired[0] - rig.command_values[0]), 5e-4);
  // error = actual - desired，符号与首关节取值一致。
  EXPECT_NEAR(error[0], actual[0] - desired[0], 1e-12);
}

TEST(MoonJtacControllerTest, cancel_and_fault_in_same_cycle_terminate_once)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  ASSERT_TRUE(rig.controller.force_fault_for_test());
  rig.controller.enqueue_cancel_for_test(true);
  rig.controller.clear_traces_for_test();
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 故障优先于取消：只产生一个 ABORTED 结果，取消请求被消费但不改终态。
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::ExecutionNotReady);
  EXPECT_EQ(
    context->stop_failure_reason, admittance_controller::StopReason::None);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_abort = false;
  bool found_cancel = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    found_abort = found_abort ||
      (trace.kind == moon_jtac_controller::TraceKind::Abort);
    found_cancel = found_cancel ||
      (trace.kind == moon_jtac_controller::TraceKind::Cancel);
  }
  EXPECT_TRUE(found_abort);
  EXPECT_FALSE(found_cancel);

  // 再次更新不能给同一目标产生第二个终态。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
}

TEST(MoonJtacControllerTest, completion_and_cancel_in_same_cycle_terminate_once)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup(1.0));
  rig.feedback_follows_command = true;
  rig.controller.relax_trajectory_acceleration_for_test(10.0);
  ASSERT_TRUE(rig.controller.inject_running_goal(
    std::numeric_limits<double>::infinity(), 0.5, 0.2));
  const auto period = rclcpp::Duration::from_seconds(0.01);

  bool reached_endpoint = false;
  for (int cycle = 0; cycle < 80 && !reached_endpoint; ++cycle)
  {
    ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
    const auto * context = rig.controller.active_context_for_test();
    reached_endpoint =
      context != nullptr &&
      context->phase == moon_jtac_controller::GoalPhase::EndpointWait;
  }
  ASSERT_TRUE(reached_endpoint);
  // 第一个末端等待周期仍有点速度，不会立即成功；下一周期才满足条件。
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  ASSERT_EQ(rig.controller.ready_result_count(), 0u);

  rig.controller.enqueue_cancel_for_test(true);
  rig.controller.clear_traces_for_test();
  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 完成条件与取消同一周期到达：取消先被消费，只产生 CANCELED 终态。
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Cancelled);
  EXPECT_EQ(context->original_reason, admittance_controller::StopReason::Cancel);

  moon_jtac_controller::ExecutionTrace trace;
  bool found_cancel = false;
  bool found_complete = false;
  while (rig.controller.pop_trace_for_test(trace))
  {
    found_cancel = found_cancel ||
      (trace.kind == moon_jtac_controller::TraceKind::Cancel);
    found_complete = found_complete ||
      (trace.kind == moon_jtac_controller::TraceKind::Complete);
  }
  EXPECT_TRUE(found_cancel);
  EXPECT_FALSE(found_complete);

  ASSERT_EQ(rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
}

TEST(MoonJtacControllerTest, result_is_retained_when_handle_not_ready)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_TRUE(rig.controller.force_fault_for_test());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(rig.controller.ready_result_count(), 1u);

  // 注入目标没有真实 Action handle；结果发送端必须保留 ResultReady 而不是丢弃。
  rig.controller.deliver_goal_results_for_test();
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);

  // 再次调用仍只保留一个结果，不产生第二个终态。
  rig.controller.deliver_goal_results_for_test();
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
}

TEST(MoonJtacControllerTest, invalid_feedback_aborts_with_stop_unconfirmed)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  rig.position_values[0] = std::numeric_limits<double>::quiet_NaN();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  EXPECT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * context = rig.controller.active_context_for_test();
  ASSERT_NE(context, nullptr);
  EXPECT_EQ(context->outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(
    context->original_reason,
    admittance_controller::StopReason::FeedbackStale);
  EXPECT_EQ(
    context->stop_failure_reason,
    admittance_controller::StopReason::StopNotAvailable);
  EXPECT_TRUE(context->stop_unconfirmed);
}

TEST(MoonJtacControllerTest, new_goal_accepted_after_old_finish_before_result_delivery)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 取消后旧目标完成停止并释放运动输出权，但结果尚未由非实时线程发送。
  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_FALSE(rig.controller.has_active_goal_for_test());
  auto * old_context = rig.controller.ready_context_for_test();
  ASSERT_NE(old_context, nullptr);
  EXPECT_EQ(old_context->outcome, moon_jtac_controller::GoalOutcome::Cancelled);

  // 旧结果仍占用自己的槽位；新目标可以立即接受，不必等客户端收到结果。
  EXPECT_EQ(
    rig.controller.goal_response_for_test(make_valid_goal()),
    rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
  EXPECT_TRUE(rig.controller.has_active_goal_for_test());
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * still_old = rig.controller.ready_context_for_test();
  ASSERT_NE(still_old, nullptr);
  EXPECT_EQ(still_old->outcome, moon_jtac_controller::GoalOutcome::Cancelled);
  EXPECT_EQ(
    still_old->original_reason, admittance_controller::StopReason::Cancel);
  rig.controller.release_reserved_goal_for_test();
  EXPECT_FALSE(rig.controller.has_active_goal_for_test());
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
}

TEST(MoonJtacControllerTest, new_goal_starts_at_tau_zero_while_old_result_pending)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(rig.controller.ready_result_count(), 1u);

  // 旧结果尚未发送，但运动输出权已释放：新目标直接启动，且从 tau=0 开始。
  ASSERT_TRUE(rig.controller.inject_running_goal());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  // 旧结果仍保留，不会被新目标覆盖。
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  auto * old_context = rig.controller.ready_context_for_test();
  ASSERT_NE(old_context, nullptr);
  EXPECT_EQ(old_context->outcome, moon_jtac_controller::GoalOutcome::Cancelled);
}

TEST(MoonJtacControllerTest, control_cycle_timing_is_measured)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  constexpr int kHoldCycles = 5000;
  double total_s = 0.0;
  double max_s = 0.0;
  for (int cycle = 0; cycle < kHoldCycles; ++cycle)
  {
    const auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(
      rig.controller.update(
        rclcpp::Time(static_cast<int64_t>(cycle) * 10000000LL), period),
      controller_interface::return_type::OK);
    const double elapsed_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count();
    total_s += elapsed_s;
    max_s = std::max(max_s, elapsed_s);
  }
  std::cerr << "[perf] hold_cycle_avg_us=" << total_s / kHoldCycles * 1e6
            << " hold_cycle_max_us=" << max_s * 1e6 << std::endl;
  EXPECT_LT(total_s / kHoldCycles * 1e6, 2000.0);
  EXPECT_LT(max_s * 1e6, 50000.0);

  // 含轨迹采样/导纳分支的执行周期；宽松上限只捕获数量级退化。
  ASSERT_TRUE(rig.controller.inject_running_goal());
  constexpr int kRunCycles = 3000;
  total_s = 0.0;
  max_s = 0.0;
  for (int cycle = 0; cycle < kRunCycles; ++cycle)
  {
    const auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(
      rig.controller.update(
        rclcpp::Time(static_cast<int64_t>(cycle) * 10000000LL), period),
      controller_interface::return_type::OK);
    const double elapsed_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count();
    total_s += elapsed_s;
    max_s = std::max(max_s, elapsed_s);
  }
  std::cerr << "[perf] run_cycle_avg_us=" << total_s / kRunCycles * 1e6
            << " run_cycle_max_us=" << max_s * 1e6 << std::endl;
  EXPECT_LT(total_s / kRunCycles * 1e6, 2000.0);
  EXPECT_LT(max_s * 1e6, 50000.0);
}

TEST(MoonJtacControllerTest, control_cycle_timing_is_reported_with_overrun_count)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());

  // 正常周期：耗时被记录，超周期计数保持 0。
  const auto slow_period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), slow_period),
      controller_interface::return_type::OK);
  }
  auto snapshot = rig.controller.feedback_snapshot_for_test();
  EXPECT_GT(snapshot.measured_cycle_count, 0u);
  EXPECT_GT(snapshot.cycle_compute_max_ns, 0u);
  EXPECT_GE(snapshot.cycle_compute_max_ns, snapshot.cycle_compute_ns);
  EXPECT_EQ(snapshot.cycle_overrun_count, 0u);
  const uint64_t overruns_before = snapshot.cycle_overrun_count;

  // 1ns 周期必然小于 update() 执行耗时；计数必须递增而不是被钳制。
  const auto fast_period = rclcpp::Duration::from_seconds(1e-6);
  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), fast_period),
      controller_interface::return_type::OK);
  }
  // 再用正常周期推进一帧，触发一份携带最新统计的完整快照。
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), slow_period),
    controller_interface::return_type::OK);
  snapshot = rig.controller.feedback_snapshot_for_test();
  EXPECT_GT(snapshot.cycle_overrun_count, overruns_before);
  EXPECT_GT(snapshot.measured_cycle_count, 3u);
}

TEST(MoonJtacControllerTest, dual_instances_advance_in_parallel_with_independent_configuration)
{
  MoonControllerRig left;
  MoonControllerRig right;
  ASSERT_TRUE(left.setup(
    1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
    "jtac_left_parallel", "~/follow_joint_trajectory",
    true, 1.9, 0.0, 1.0, 1e-3, 1e-3, true,
    "左臂固定配置", "tests#arms.left", ""));
  ASSERT_TRUE(right.setup(
    1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
    "jtac_right_parallel", "~/follow_joint_trajectory",
    true, 1.9, 0.0, 1.0, 1e-3, 1e-3, true,
    "右臂固定配置", "tests#arms.right", ""));
  ASSERT_TRUE(left.controller.inject_running_goal());
  ASSERT_TRUE(right.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 两个实例交错推进，模拟同一控制循环中的双臂并行；各自的目标时钟、
  // 配置身份与周期统计不能互相串用。
  for (int cycle = 0; cycle < 4; ++cycle)
  {
    ASSERT_EQ(
      left.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
    ASSERT_EQ(
      right.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
  }
  EXPECT_GT(left.controller.active_trajectory_time(), 0.0);
  EXPECT_GT(right.controller.active_trajectory_time(), 0.0);
  const auto left_snapshot = left.controller.feedback_snapshot_for_test();
  const auto right_snapshot = right.controller.feedback_snapshot_for_test();
  EXPECT_EQ(
    std::string(left_snapshot.configuration_name.data()), "左臂固定配置");
  EXPECT_EQ(
    std::string(right_snapshot.configuration_name.data()), "右臂固定配置");
  EXPECT_NE(
    std::string(left_snapshot.configuration_session.data()),
    std::string(right_snapshot.configuration_session.data()));
  EXPECT_GT(left_snapshot.measured_cycle_count, 0u);
  EXPECT_GT(right_snapshot.measured_cycle_count, 0u);

  // 左臂取消/停止只结束左臂；右臂继续自己的轨迹且没有结果。
  left.controller.enqueue_cancel_for_test(true);
  ASSERT_TRUE(left.run_until_result());
  EXPECT_EQ(left.controller.ready_result_count(), 1u);
  EXPECT_EQ(right.controller.ready_result_count(), 0u);
  EXPECT_EQ(
    right.controller.state(), admittance_controller::ExecutionState::Running);
  const double right_time_before = right.controller.active_trajectory_time();
  for (int cycle = 0; cycle < 2; ++cycle)
  {
    ASSERT_EQ(
      right.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
  }
  EXPECT_GT(right.controller.active_trajectory_time(), right_time_before);
}

TEST(MoonJtacControllerTest, fixed_configuration_stays_same_across_consecutive_goals)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  const std::string digest_before =
    rig.controller.configuration_parameter_digest_for_test();
  const uint64_t motion_before =
    rig.controller.motion_parameter_version_for_test();
  const uint64_t stop_before =
    rig.controller.stop_parameter_version_for_test();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_TRUE(rig.controller.inject_running_goal());
  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
  }
  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_TRUE(rig.run_until_result());
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Hold);

  // 目标之间尝试修改固定运动配置：整次拒绝，不留下延期更新。
  const auto rejected = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("max_velocity", std::vector<double>{2.0, 2.0})});
  EXPECT_FALSE(rejected.successful);
  EXPECT_NE(rejected.reason.find("固定配置"), std::string::npos);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
  EXPECT_EQ(
    rig.controller.configuration_parameter_digest_for_test(), digest_before);
  EXPECT_EQ(rig.controller.motion_parameter_version_for_test(), motion_before);
  EXPECT_EQ(rig.controller.stop_parameter_version_for_test(), stop_before);

  // 第二个目标从自己的 tau=0 开始，使用同一份固定配置。
  ASSERT_TRUE(rig.controller.inject_running_goal());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
  const auto snapshot = rig.controller.feedback_snapshot_for_test();
  EXPECT_EQ(
    std::string(snapshot.configuration_parameter_digest.data()),
    digest_before);
  EXPECT_EQ(
    rig.controller.motion_parameter_version_for_test(), motion_before);
  EXPECT_FALSE(rig.controller.has_pending_parameter_update_for_test());
}

TEST(MoonJtacControllerTest, reload_clears_old_goal_diagnostics_and_events)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  rig.controller.use_fake_admittance = true;
  ASSERT_TRUE(rig.setup(1.0, 0.0, 0.0, true));
  ASSERT_NE(rig.controller.fake_admittance, nullptr);
  rig.feedback_follows_command = true;
  rig.controller.relax_command_acceleration_for_test(100.0);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_TRUE(rig.controller.inject_running_goal());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_TRUE(rig.run_until_result());

  bool had_final_feedback = false;
  for (size_t slot = 0; slot < moon_jtac_controller::GoalLedger::kSlotCount; ++slot)
  {
    had_final_feedback = had_final_feedback ||
      rig.controller.final_feedback_sequence_for_test(slot) != 0;
  }
  EXPECT_TRUE(had_final_feedback);
  EXPECT_GT(rig.controller.diagnostic_events_pending_for_test(), 0u);

  // 测试注入目标没有真实 handle；先模拟送达确认，再验证完整清理。
  rig.controller.acknowledge_pending_results_for_test();
  ASSERT_EQ(rig.controller.pending_result_count_for_test(), 0u);

  // 重新加载后旧目标的 final 反馈、事件队列、待处理请求和周期统计都不能
  // 进入新实例；新实例从 Hold 开始，不续跑旧目标。
  ASSERT_EQ(
    rig.controller.on_cleanup(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(
    rig.controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(
    rig.controller.on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  for (size_t slot = 0; slot < moon_jtac_controller::GoalLedger::kSlotCount; ++slot)
  {
    EXPECT_EQ(rig.controller.final_feedback_sequence_for_test(slot), 0u);
  }
  EXPECT_EQ(rig.controller.diagnostic_events_pending_for_test(), 0u);
  EXPECT_EQ(rig.controller.raw_feedback_snapshot_for_test().sequence, 0u);
  EXPECT_FALSE(rig.controller.goal_active_for_test());
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Hold);
  // 重新 configure 会清空导纳运行期状态：旧目标的候选/积分不会恢复。
  auto * second_admittance = rig.controller.fake_admittance;
  ASSERT_NE(second_admittance, nullptr);
  EXPECT_EQ(second_admittance->configure_count, 2);
  EXPECT_EQ(second_admittance->prepare_count, 0);
  EXPECT_EQ(second_admittance->commit_count, 0);
  EXPECT_EQ(second_admittance->discard_count, 0);
  EXPECT_EQ(second_admittance->reset_count, 0);

  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_FALSE(rig.controller.goal_active_for_test());
}

TEST(MoonJtacControllerTest, diagnostic_events_bypass_rate_limit)
{
  MoonControllerRig rig;
  rig.fixed_configuration = true;
  ASSERT_TRUE(rig.setup());
  const auto rate = rig.controller.set_parameters_for_test(
    {rclcpp::Parameter("diagnostic_rate_hz", 0.0)});
  ASSERT_TRUE(rate.successful);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_TRUE(rig.controller.inject_running_goal());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  rig.controller.enqueue_cancel_for_test(true);
  ASSERT_TRUE(rig.run_until_result());
  ASSERT_GT(rig.controller.diagnostic_events_pending_for_test(), 0u);

  // diagnostic_rate_hz=0 只关闭周期采样；终态/停止事件必须仍被发布。
  rig.controller.publish_diagnostic_for_test();
  EXPECT_EQ(rig.controller.diagnostic_events_pending_for_test(), 0u);
  EXPECT_EQ(rig.controller.diagnostic_event_drops_for_test(), 0u);
}

TEST(MoonJtacControllerTest, dual_instances_keep_goals_and_results_isolated)
{
  MoonControllerRig left;
  MoonControllerRig right;
  ASSERT_TRUE(left.setup(
    1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
    "jtac_left_instance"));
  ASSERT_TRUE(right.setup(
    1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
    "jtac_right_instance"));
  ASSERT_TRUE(left.controller.inject_running_goal());
  ASSERT_TRUE(right.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);

  for (int cycle = 0; cycle < 5; ++cycle)
  {
    ASSERT_EQ(
      left.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
  }
  EXPECT_GT(left.controller.active_trajectory_time(), 0.0);
  // 右臂没有被左臂周期推进，仍停在起点。
  EXPECT_DOUBLE_EQ(right.controller.active_trajectory_time(), 0.0);
  EXPECT_EQ(right.controller.ready_result_count(), 0u);
  EXPECT_EQ(
    right.controller.state(), admittance_controller::ExecutionState::Running);

  // 左臂取消不影响右臂目标、状态或结果。
  left.controller.enqueue_cancel_for_test(true);
  ASSERT_EQ(
    left.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  // 非零速度下的取消进入多周期停止，不再一个周期回到 Hold。
  EXPECT_EQ(left.controller.state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(left.controller.ready_result_count(), 0u);
  ASSERT_TRUE(left.run_until_result());
  EXPECT_EQ(left.controller.state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(left.controller.ready_result_count(), 1u);
  EXPECT_EQ(right.controller.ready_result_count(), 0u);
  EXPECT_EQ(
    right.controller.state(), admittance_controller::ExecutionState::Running);

  // 右臂独立从自己的 tau=0 开始推进；第一周期只提交 tau=0，第二周期才前进。
  for (int cycle = 0; cycle < 2; ++cycle)
  {
    ASSERT_EQ(
      right.controller.update(rclcpp::Time(0), period),
      controller_interface::return_type::OK);
  }
  EXPECT_GT(right.controller.active_trajectory_time(), 0.0);
  EXPECT_EQ(right.controller.ready_result_count(), 0u);
  auto * right_context = right.controller.active_context_for_test();
  ASSERT_NE(right_context, nullptr);
  EXPECT_EQ(right_context->goal_id, 1u);
}

TEST(MoonJtacControllerTest, deactivate_during_execution_cleans_and_reactivates)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);

  ASSERT_TRUE(rig.controller.deactivate_for_test());
  EXPECT_FALSE(rig.controller.has_active_goal_for_test());
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Uninitialized);
  // 停用生成 Aborted 终态；没有真实 handle 时结果必须保留而不是被清空。
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  rig.controller.acknowledge_pending_results_for_test();
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);

  ASSERT_TRUE(rig.controller.activate_for_test());
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);
  // 重新激活后新目标从 tau=0 开始，不续跑旧目标。
  ASSERT_TRUE(rig.controller.inject_running_goal());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
}

TEST(MoonJtacControllerTest, deactivate_while_goal_pending_cleans_and_reactivates)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  // 未来时间戳：目标已预留但尚未启动。
  ASSERT_TRUE(rig.controller.inject_pending_goal(10000000000LL, {0.1, 0.2}));
  EXPECT_TRUE(rig.controller.has_active_goal_for_test());

  ASSERT_TRUE(rig.controller.deactivate_for_test());
  EXPECT_FALSE(rig.controller.has_active_goal_for_test());
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Uninitialized);
  // 接管前停用也要产生一次终态，并保留到送达确认。
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  rig.controller.acknowledge_pending_results_for_test();

  ASSERT_TRUE(rig.controller.activate_for_test());
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Hold);

  // 旧 pending 请求已清理，新目标可以正常开始。
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(rig.controller.state(), admittance_controller::ExecutionState::Running);
  EXPECT_DOUBLE_EQ(rig.controller.active_trajectory_time(), 0.0);
}

TEST(MoonJtacControllerTest, deactivate_retains_unsent_result_and_pending_cleanup)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_TRUE(rig.controller.force_fault_for_test());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  const size_t slot = rig.controller.active_slot_for_test();
  ASSERT_NE(slot, moon_jtac_controller::GoalLedger::kInvalidSlot);
  ASSERT_EQ(rig.controller.ready_result_count(), 1u);
  ASSERT_GT(rig.controller.final_feedback_sequence_for_test(slot), 0u);

  ASSERT_TRUE(rig.controller.deactivate_for_test());
  EXPECT_FALSE(rig.controller.has_active_goal_for_test());
  EXPECT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Uninitialized);
  // 停用后结果与 final 反馈仍然存在；发送通道继续持有句柄与定时器。
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_EQ(rig.controller.pending_result_count_for_test(), 1u);
  EXPECT_GT(rig.controller.final_feedback_sequence_for_test(slot), 0u);
  EXPECT_TRUE(rig.controller.completion_timer_alive_for_test());
  EXPECT_TRUE(rig.controller.action_server_alive_for_test());

  ASSERT_EQ(
    rig.controller.on_cleanup(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  EXPECT_TRUE(rig.controller.cleanup_pending_for_test());
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_TRUE(rig.controller.completion_timer_alive_for_test());
  EXPECT_TRUE(rig.controller.action_server_alive_for_test());
  // 结果未排空时拒绝重新配置，避免覆盖旧结果所需数据。
  EXPECT_EQ(
    rig.controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);

  // 模拟发送成功（真实 Action handle 由专门用例覆盖），排空后完成清理。
  rig.controller.acknowledge_pending_results_for_test();
  ASSERT_EQ(rig.controller.pending_result_count_for_test(), 0u);
  rig.controller.finish_pending_cleanup_for_test();
  EXPECT_FALSE(rig.controller.cleanup_pending_for_test());
  EXPECT_FALSE(rig.controller.completion_timer_alive_for_test());
  EXPECT_FALSE(rig.controller.action_server_alive_for_test());
  ASSERT_EQ(
    rig.controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
}

TEST(MoonJtacControllerTest, reconfigure_finishes_pending_cleanup_and_ignores_stale_timer)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_TRUE(rig.controller.force_fault_for_test());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(0), period),
    controller_interface::return_type::OK);
  ASSERT_EQ(rig.controller.ready_result_count(), 1u);

  ASSERT_TRUE(rig.controller.deactivate_for_test());
  ASSERT_EQ(
    rig.controller.on_cleanup(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  ASSERT_TRUE(rig.controller.cleanup_pending_for_test());

  // 确定性交错：最后结果送达，旧清理仍挂起，旧定时器尚未执行。
  rig.controller.acknowledge_pending_results_for_test();
  ASSERT_EQ(rig.controller.pending_result_count_for_test(), 0u);
  ASSERT_TRUE(rig.controller.cleanup_pending_for_test());
  const uint64_t stale_generation =
    rig.controller.lifecycle_generation_for_test();

  // 重新配置必须先在同一把非实时锁内完成旧清理，再配置新核心。
  ASSERT_EQ(
    rig.controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  EXPECT_TRUE(rig.controller.configured_for_test());
  EXPECT_FALSE(rig.controller.cleanup_pending_for_test());
  EXPECT_TRUE(rig.controller.action_server_alive_for_test());
  EXPECT_TRUE(rig.controller.completion_timer_alive_for_test());
  const uint64_t current_generation =
    rig.controller.lifecycle_generation_for_test();
  EXPECT_GT(current_generation, stale_generation);

  // 旧代次的定时器回调晚到：不得清理新核心或释放新的发送资源。
  rig.controller.run_completion_tick_for_test(stale_generation);
  EXPECT_TRUE(rig.controller.configured_for_test());
  EXPECT_FALSE(rig.controller.cleanup_pending_for_test());
  EXPECT_TRUE(rig.controller.action_server_alive_for_test());
  EXPECT_TRUE(rig.controller.completion_timer_alive_for_test());

  // 新代次回调正常；没有挂起清理时不能清理有效核心。
  rig.controller.run_completion_tick_for_test(current_generation);
  EXPECT_TRUE(rig.controller.configured_for_test());
  EXPECT_TRUE(rig.controller.action_server_alive_for_test());
  EXPECT_TRUE(rig.controller.completion_timer_alive_for_test());
}

TEST(MoonJtacControllerTest, deactivate_missing_handle_then_resend_succeeds)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  auto controller_node = rig.controller.node_for_test();
  auto client_node = std::make_shared<rclcpp::Node>("jtac_resend_client");
  auto client = rclcpp_action::create_client<FollowJointTrajectory>(
    client_node, "/test_moon_jtac_controller/follow_joint_trajectory");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_node->get_node_base_interface());
  executor.add_node(client_node);
  std::atomic<bool> stop_spinner{false};
  std::thread spinner([&executor, &stop_spinner]() {
      while (!stop_spinner.load(std::memory_order_acquire))
      {
        executor.spin_some(std::chrono::milliseconds(2));
      }
    });

  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(3)));
  auto goal_future = client->async_send_goal(*make_valid_goal());
  ASSERT_EQ(
    goal_future.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  auto goal_handle = goal_future.get();
  ASSERT_NE(goal_handle, nullptr);
  auto result_future = client->async_get_result(goal_handle);

  size_t slot = moon_jtac_controller::GoalLedger::kInvalidSlot;
  for (int wait = 0; wait < 200; ++wait)
  {
    slot = rig.controller.active_slot_for_test();
    if (slot != moon_jtac_controller::GoalLedger::kInvalidSlot &&
      rig.controller.goal_handle_present_for_test(slot))
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ASSERT_NE(slot, moon_jtac_controller::GoalLedger::kInvalidSlot);
  auto saved_handle = rig.controller.take_goal_handle_for_test(slot);
  ASSERT_NE(saved_handle, nullptr);

  const auto period = rclcpp::Duration::from_seconds(0.01);
  int64_t now_ns = 0;
  for (int cycle = 0; cycle < 50 &&
    rig.controller.state() != admittance_controller::ExecutionState::Running; ++cycle)
  {
    now_ns += 10000000;
    ASSERT_EQ(
      rig.controller.update(rclcpp::Time(now_ns), period),
      controller_interface::return_type::OK);
  }
  ASSERT_EQ(
    rig.controller.state(), admittance_controller::ExecutionState::Running);
  ASSERT_TRUE(rig.controller.force_fault_for_test());
  ASSERT_EQ(
    rig.controller.update(rclcpp::Time(now_ns + 10000000), period),
    controller_interface::return_type::OK);
  ASSERT_EQ(rig.controller.ready_result_count(), 1u);

  // 第一次发送时 handle 缺失：停用后结果仍在，不得清空或重复生成终态。
  ASSERT_TRUE(rig.controller.deactivate_for_test());
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_FALSE(rig.controller.goal_handle_present_for_test(slot));

  // handle_accepted 晚到：按 UUID 找到已决定的终态，绑定原 handle 后发送。
  rig.controller.handle_accepted_for_test(saved_handle);
  ASSERT_EQ(
    result_future.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  const auto wrapped = result_future.get();
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  for (int wait = 0; wait < 100 && rig.controller.ready_result_count() != 0; ++wait)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);
  EXPECT_FALSE(rig.controller.goal_handle_present_for_test(slot));

  stop_spinner.store(true, std::memory_order_release);
  spinner.join();
}

TEST(MoonJtacControllerTest, accepted_before_deactivate_can_be_found_by_uuid)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  auto goal = make_valid_goal();
  EXPECT_EQ(
    rig.controller.goal_response_for_test(goal),
    rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE);
  const size_t slot = rig.controller.active_slot_for_test();
  ASSERT_NE(slot, moon_jtac_controller::GoalLedger::kInvalidSlot);
  const rclcpp_action::GoalUUID uuid{};
  EXPECT_EQ(rig.controller.goal_slot_for_uuid_for_test(uuid), slot);
  EXPECT_FALSE(rig.controller.goal_handle_present_for_test(slot));

  // handle_accepted 尚未到达就停用：槽位不再是 Active，但终态与身份保留。
  ASSERT_TRUE(rig.controller.deactivate_for_test());
  EXPECT_FALSE(rig.controller.has_active_goal_for_test());
  EXPECT_EQ(rig.controller.ready_result_count(), 1u);
  EXPECT_EQ(rig.controller.goal_slot_for_uuid_for_test(uuid), slot);
  EXPECT_FALSE(rig.controller.goal_handle_present_for_test(slot));

  ASSERT_EQ(
    rig.controller.on_cleanup(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(rig.controller.goal_slot_for_uuid_for_test(uuid), slot);
  rig.controller.acknowledge_pending_results_for_test();
  rig.controller.finish_pending_cleanup_for_test();
  EXPECT_EQ(
    rig.controller.goal_slot_for_uuid_for_test(uuid),
    moon_jtac_controller::GoalLedger::kInvalidSlot);
}

TEST(MoonJtacControllerTest, action_client_completes_goal_and_releases_resources)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;

  auto controller_node = rig.controller.node_for_test();
  auto client_node = std::make_shared<rclcpp::Node>("jtac_action_client");
  auto client = rclcpp_action::create_client<FollowJointTrajectory>(
    client_node, "/test_moon_jtac_controller/follow_joint_trajectory");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller_node->get_node_base_interface());
  executor.add_node(client_node);
  std::atomic<bool> stop_spinner{false};
  std::thread spinner([&executor, &stop_spinner]() {
      while (!stop_spinner.load(std::memory_order_acquire))
      {
        executor.spin_some(std::chrono::milliseconds(2));
      }
    });

  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(3)));
  auto goal = make_valid_goal();
  std::mutex feedback_mutex;
  std::vector<std::string> feedback_frames;
  rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
  options.feedback_callback =
    [&feedback_mutex, &feedback_frames](
      rclcpp_action::ClientGoalHandle<FollowJointTrajectory>::SharedPtr,
      const std::shared_ptr<const FollowJointTrajectory::Feedback> feedback) {
      std::lock_guard<std::mutex> lock(feedback_mutex);
      feedback_frames.push_back(feedback->header.frame_id);
    };
  auto goal_future = client->async_send_goal(*goal, options);
  ASSERT_EQ(
    goal_future.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  auto goal_handle = goal_future.get();
  ASSERT_NE(goal_handle, nullptr);
  auto result_future = client->async_get_result(goal_handle);

  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 450; ++cycle)
  {
    if (result_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    {
      break;
    }
    // 人工推进控制周期，不等待完整轨迹的真实时间。
    rig.step(rclcpp::Time(static_cast<int64_t>(cycle) * 10000000LL), period);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_EQ(
    result_future.wait_for(std::chrono::seconds(3)), std::future_status::ready);
  const auto wrapped = result_future.get();
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_NE(wrapped.result, nullptr);
  EXPECT_EQ(
    wrapped.result->error_code,
    FollowJointTrajectory::Result::SUCCESSFUL);

  // 发布线程可能慢于更新线程，但 final 反馈锁存后必须随终态一起交付。
  {
    std::lock_guard<std::mutex> lock(feedback_mutex);
    EXPECT_FALSE(feedback_frames.empty());
    EXPECT_NE(
      std::find(feedback_frames.begin(), feedback_frames.end(), "stopping"),
      feedback_frames.end());
  }

  // 终态发送完成后释放运动输出权和结果槽位。
  for (int spin = 0; spin < 100 && rig.controller.ready_result_count() != 0; ++spin)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  EXPECT_FALSE(rig.controller.has_active_goal_for_test());
  EXPECT_EQ(rig.controller.ready_result_count(), 0u);

  stop_spinner.store(true, std::memory_order_release);
  spinner.join();
}

namespace
{
/// 单个回放会话：在 update() 前后采集测试侧输入、实时快照、写入尝试和轨迹。
/// 录制在 update() 返回后进行，不进入生产实时路径；测试通过 env 决定是否落盘。
class ReplaySession
{
public:
  ReplaySession(jtac_replay::Capture & capture, std::string instance)
  : capture_(capture), instance_(std::move(instance))
  {
  }

  controller_interface::return_type step_raw(double dt = 0.01)
  {
    const rclcpp::Time update_time(time_ns_);
    const rclcpp::Duration period = rclcpp::Duration::from_seconds(dt);
    jtac_replay::CycleRecord record;
    record.instance = instance_;
    record.cycle_index = cycle_index_++;
    record.update_time_ns = time_ns_;
    record.dt = dt;
    record.joint_count =
      std::min<size_t>(rig.position_values.size(), jtac_replay::kMaxJoints);
    record.velocity_state_available = rig.has_velocity_state;
    int64_t scheduled_start_ns = 0;
    record.has_scheduled_start =
      rig.controller.current_goal_start_time_for_test(scheduled_start_ns);
    record.scheduled_start_ns = scheduled_start_ns;
    uint64_t pending_goal_id = 0;
    uint64_t pending_request_sequence = 0;
    int64_t pending_start_ns = 0;
    record.has_pending_goal = rig.controller.pending_goal_for_test(
      pending_goal_id, pending_request_sequence, pending_start_ns);
    record.pending_goal_id = pending_goal_id;
    record.pending_request_sequence = pending_request_sequence;
    if (record.has_pending_goal && !record.has_scheduled_start)
    {
      record.has_scheduled_start = true;
      record.scheduled_start_ns = pending_start_ns;
    }
    for (size_t joint = 0; joint < record.joint_count; ++joint)
    {
      record.q_before[joint] = rig.position_values[joint];
      record.v_before[joint] = rig.velocity_values[joint];
    }

    rig.controller.begin_replay_capture();
    const auto result = rig.step(update_time, period);
    record.return_code = static_cast<int32_t>(result);

    record.snapshot = rig.controller.raw_feedback_snapshot_for_test();
    moon_jtac_controller::ExecutionTrace traces[jtac_replay::kMaxTraces];
    record.trace_count = rig.controller.drain_traces_for_test(
      traces, jtac_replay::kMaxTraces);
    for (size_t i = 0; i < record.trace_count; ++i)
    {
      record.traces[i] = traces[i];
    }
    rig.controller.repush_traces_for_test(traces, record.trace_count);
    record.write_count = rig.controller.replay_write_attempts_for_test(
      record.writes.data(), jtac_replay::kMaxWrites);
    record.check_count = rig.controller.replay_check_attempts_for_test(
      record.checks.data(), jtac_replay::kMaxChecks);
    // drain/repush 保留队列中较早的记录；最新一条是本周期 trace。
    const uint8_t nominal_source = record.trace_count > 0
      ? record.traces[record.trace_count - 1].nominal_source : 0;
    record.joints =
      rig.controller.replay_joint_observation_for_test(nominal_source);
    for (size_t i = 0; i < record.check_count; ++i)
    {
      record.joints.command_written_this_cycle =
        record.joints.command_written_this_cycle ||
        record.checks[i].interface_accepted;
    }
    record.filter_committed =
      rig.controller.replay_filter_committed_for_test();
    record.admittance_candidate_prepared =
      rig.controller.replay_candidate_prepared_for_test();
    record.has_current_goal = rig.controller.current_goal_identity_for_test(
      record.current_goal_id, record.current_execution_generation,
      record.current_request_sequence);

    record.goal_active = rig.controller.goal_active_for_test();
    record.ready_result_count = rig.controller.ready_result_count();
    record.exit_phase = rig.controller.exit_phase_for_test();
    record.takeover_verified = rig.controller.takeover_verified_for_test();
    record.state = static_cast<uint8_t>(rig.controller.state());
    record.stop_phase = static_cast<uint8_t>(rig.controller.stop_phase());
    record.last_consumed_request =
      rig.controller.last_consumed_request_for_test();
    record.next_request_sequence =
      rig.controller.next_request_sequence_for_test();
    record.last_consumed_cancel =
      rig.controller.last_consumed_cancel_for_test();
    record.next_cancel_sequence =
      rig.controller.next_cancel_sequence_for_test();
    record.motion_parameter_version =
      rig.controller.motion_parameter_version_for_test();
    record.admittance_parameter_version =
      rig.controller.admittance_parameter_version_for_test();
    record.stop_parameter_version =
      rig.controller.stop_parameter_version_for_test();
    const auto & stop = rig.controller.stop_runtime();
    record.stop_active = stop.active;
    record.stop_id = stop.stop_id;
    record.stop_elapsed = stop.elapsed;
    record.stop_command_complete = stop.command_complete;
    record.stop_endpoint_valid = stop.endpoint_valid;
    record.stop_feedback_settled = stop.feedback_settled;
    record.stop_confirmed = stop.confirmed;
    record.stop_confirm_count = stop.confirm_count;
    record.stop_settle_elapsed = stop.settle_elapsed;
    record.steady_clock_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    record.snapshot_fresh =
      record.trace_count > 0 &&
      record.traces[0].cycle == record.snapshot.cycle_sequence;

    capture_.cycles.push_back(record);
    time_ns_ += static_cast<int64_t>(std::llround(dt * 1e9));
    return result;
  }

  bool step(double dt = 0.01)
  {
    return step_raw(dt) == controller_interface::return_type::OK;
  }

  bool step_at(int64_t time_ns, double dt = 0.01)
  {
    time_ns_ = time_ns;
    return step(dt);
  }

  bool run_until_result(
    int max_cycles = 2000, bool feedback_follows_after_stop = false)
  {
    for (int cycle = 0; cycle < max_cycles; ++cycle)
    {
      if (rig.controller.ready_result_count() > 0)
      {
        return true;
      }
      if (!step())
      {
        return false;
      }
      if (
        feedback_follows_after_stop &&
        rig.controller.state() == admittance_controller::ExecutionState::Stopping)
      {
        rig.feedback_follows_command = true;
      }
    }
    return rig.controller.ready_result_count() > 0;
  }

  MoonControllerRig rig;
  int64_t time_ns_ = 0;

private:
  jtac_replay::Capture & capture_;
  std::string instance_;
  uint64_t cycle_index_ = 0;
};

jtac_replay::RequestRecord make_request_record(
  uint64_t index, const FollowJointTrajectory::Goal & goal,
  rclcpp_action::GoalResponse response)
{
  jtac_replay::RequestRecord record;
  record.index = index;
  record.joint_count = goal.trajectory.joint_names.size();
  record.point_count = goal.trajectory.points.size();
  record.response = static_cast<int32_t>(response);
  size_t with_positions = 0;
  size_t with_velocities = 0;
  size_t with_accelerations = 0;
  size_t with_efforts = 0;
  bool velocity_sizes_ok = true;
  bool acceleration_sizes_ok = true;
  bool finite_values = true;
  for (const auto & point : goal.trajectory.points)
  {
    with_positions += point.positions.empty() ? 0u : 1u;
    with_velocities += point.velocities.empty() ? 0u : 1u;
    with_accelerations += point.accelerations.empty() ? 0u : 1u;
    with_efforts += point.effort.empty() ? 0u : 1u;
    if (!point.velocities.empty() &&
      point.velocities.size() != record.joint_count)
    {
      velocity_sizes_ok = false;
    }
    if (!point.accelerations.empty() &&
      point.accelerations.size() != record.joint_count)
    {
      acceleration_sizes_ok = false;
    }
    for (const double value : point.positions)
    {
      finite_values = finite_values && std::isfinite(value);
    }
    for (const double value : point.velocities)
    {
      finite_values = finite_values && std::isfinite(value);
    }
    for (const double value : point.accelerations)
    {
      finite_values = finite_values && std::isfinite(value);
    }
    for (const double value : point.effort)
    {
      finite_values = finite_values && std::isfinite(value);
    }
  }
  record.all_have_positions =
    record.point_count > 0 && with_positions == record.point_count;
  record.all_have_velocities =
    record.point_count > 0 && with_velocities == record.point_count;
  record.all_have_accelerations =
    record.point_count > 0 && with_accelerations == record.point_count;
  record.all_have_efforts =
    record.point_count > 0 && with_efforts == record.point_count;
  record.consistent_velocity_sizes =
    (with_velocities == 0 || with_velocities == record.point_count) &&
    velocity_sizes_ok;
  record.consistent_acceleration_sizes =
    (with_accelerations == 0 || with_accelerations == record.point_count) &&
    acceleration_sizes_ok;
  record.finite_values = finite_values;
  if (!goal.trajectory.points.empty())
  {
    const auto & point = goal.trajectory.points.front();
    if (!point.positions.empty())
    {
      record.first_position0 = point.positions.front();
    }
    if (!point.velocities.empty())
    {
      record.first_velocity0 = point.velocities.front();
    }
    if (!point.accelerations.empty())
    {
      record.first_acceleration0 = point.accelerations.front();
    }
    record.first_time_from_start =
      static_cast<double>(point.time_from_start.sec) +
      static_cast<double>(point.time_from_start.nanosec) * 1e-9;
  }
  return record;
}

/// 同一驱动运行两次，比较确定性记录；可选把两次结果写入 JTAC_REPLAY_DIR。
bool run_replay_scenario(
  const std::string & scenario,
  const std::function<bool(jtac_replay::Capture &)> & driver)
{
  jtac_replay::Capture first;
  if (!driver(first))
  {
    ADD_FAILURE() << scenario << ": first replay run failed";
    return false;
  }
  jtac_replay::Capture second;
  if (!driver(second))
  {
    ADD_FAILURE() << scenario << ": second replay run failed";
    return false;
  }
  if (first.cycles.empty() && first.requests.empty())
  {
    ADD_FAILURE() << scenario << ": replay recorded no cycles or requests";
    return false;
  }
  const std::string first_det = jtac_replay::serialize_capture_det(first);
  const std::string second_det = jtac_replay::serialize_capture_det(second);
  if (first_det != second_det)
  {
    ADD_FAILURE() << scenario << ": repeated replay is not deterministic ("
                  << first_det.size() << " vs " << second_det.size()
                  << " deterministic bytes)";
    return false;
  }
  if (jtac_replay::replay_enabled() &&
    (!jtac_replay::write_capture(scenario, first, 1) ||
    !jtac_replay::write_capture(scenario, second, 2)))
  {
    ADD_FAILURE() << scenario << ": failed to write replay files";
    return false;
  }
  return true;
}

FollowJointTrajectory::Goal make_replay_goal(
  bool with_velocities, bool with_accelerations, bool with_efforts,
  bool inconsistent_velocities, bool non_finite, double first_time = 0.0,
  double end_time = 2.0)
{
  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = {"joint1", "joint2"};
  trajectory_msgs::msg::JointTrajectoryPoint first;
  first.positions = {0.1, 0.2};
  if (with_velocities)
  {
    first.velocities = {0.0, 0.0};
  }
  if (with_accelerations)
  {
    first.accelerations = {0.0, 0.0};
  }
  if (with_efforts)
  {
    first.effort = {0.0, 0.0};
  }
  first.time_from_start.sec = static_cast<int32_t>(first_time);
  trajectory_msgs::msg::JointTrajectoryPoint last = first;
  last.positions = {0.5, 0.6};
  last.time_from_start.sec = static_cast<int32_t>(end_time);
  if (non_finite)
  {
    last.positions[0] = std::numeric_limits<double>::quiet_NaN();
  }
  goal.trajectory.points.push_back(first);
  if (inconsistent_velocities)
  {
    last.velocities.clear();
  }
  goal.trajectory.points.push_back(last);
  return goal;
}

/// 生产 AdmittanceRuleInput 的 2 轴 KDL 夹具；帧都在同一条链上，
/// world 直接取 base_link，不需要外部变换话题。
const char * kAdapterTestUrdf = R"(
<robot name="jtac_adapter_test">
  <link name="base_link"/>
  <link name="link1"/>
  <link name="link2"/>
  <link name="jtac_ft_link"/>
  <link name="jtac_tip"/>
  <joint name="joint1" type="revolute">
    <origin xyz="0 0 0"/>
    <parent link="base_link"/>
    <child link="link1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="100.0" velocity="10.0"/>
  </joint>
  <joint name="joint2" type="revolute">
    <origin xyz="1.0 0 0"/>
    <parent link="link1"/>
    <child link="link2"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="100.0" velocity="10.0"/>
  </joint>
  <joint name="ft_mount_joint" type="fixed">
    <origin xyz="1.0 0 0"/>
    <parent link="link2"/>
    <child link="jtac_ft_link"/>
  </joint>
  <joint name="tip_mount_joint" type="fixed">
    <origin xyz="0.1 0 0"/>
    <parent link="jtac_ft_link"/>
    <child link="jtac_tip"/>
  </joint>
</robot>
)";

std::vector<rclcpp::Parameter> adapter_test_parameters(
  bool enable_position_offset_limit, double max_position_offset,
  const std::string & base_transform_topic = "",
  std::vector<bool> selected_axes = {false, true, false, false, false, false})
{
  return {
    rclcpp::Parameter("robot_description", std::string(kAdapterTestUrdf)),
    rclcpp::Parameter(
      "admittance_controller.joints", std::vector<std::string>{"joint1", "joint2"}),
    rclcpp::Parameter(
      "admittance_controller.command_interfaces",
      std::vector<std::string>{"position"}),
    rclcpp::Parameter(
      "admittance_controller.state_interfaces",
      std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter(
      "admittance_controller.robot_description", std::string(kAdapterTestUrdf)),
    rclcpp::Parameter(
      "admittance_controller.kinematics.plugin_package",
      std::string("kinematics_interface")),
    rclcpp::Parameter(
      "admittance_controller.kinematics.plugin_name",
      std::string("kinematics_interface_kdl/KinematicsInterfaceKDL")),
    rclcpp::Parameter(
      "admittance_controller.kinematics.base", std::string("base_link")),
    rclcpp::Parameter(
      "admittance_controller.kinematics.tip", std::string("jtac_tip")),
    rclcpp::Parameter("admittance_controller.kinematics.alpha", 0.0005),
    rclcpp::Parameter(
      "admittance_controller.ft_sensor.name", std::string("jtac_ft_sensor")),
    rclcpp::Parameter(
      "admittance_controller.ft_sensor.frame.id", std::string("jtac_ft_link")),
    rclcpp::Parameter("admittance_controller.ft_sensor.filter_coefficient", 0.5),
    rclcpp::Parameter(
      "admittance_controller.control.frame.id", std::string("jtac_tip")),
    rclcpp::Parameter(
      "admittance_controller.fixed_world_frame.frame.id",
      std::string(base_transform_topic.empty() ? "base_link" : "world")),
    rclcpp::Parameter(
      "admittance_controller.gravity_compensation.frame.id",
      std::string("jtac_ft_link")),
    rclcpp::Parameter(
      "admittance_controller.gravity_compensation.CoG.pos",
      std::vector<double>{0.0, 0.0, 0.0}),
    rclcpp::Parameter(
      "admittance_controller.gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter(
      "admittance_controller.admittance.selected_axes", selected_axes),
    rclcpp::Parameter(
      "admittance_controller.admittance.mass",
      std::vector<double>{5.0, 5.0, 5.0, 0.5, 0.5, 0.5}),
    rclcpp::Parameter(
      "admittance_controller.admittance.damping_ratio",
      std::vector<double>{2.0, 2.0, 2.0, 2.0, 2.0, 2.0}),
    rclcpp::Parameter(
      "admittance_controller.admittance.stiffness",
      std::vector<double>{300.0, 300.0, 300.0, 25.0, 25.0, 25.0}),
    rclcpp::Parameter("admittance_controller.admittance.joint_damping", 5.0),
    rclcpp::Parameter(
      "admittance_controller.admittance.enable_joint_position_offset_limit",
      enable_position_offset_limit),
    rclcpp::Parameter(
      "admittance_controller.admittance.max_joint_position_offset",
      max_position_offset),
    rclcpp::Parameter(
      "admittance_controller.admittance.enable_joint_velocity_offset_limit",
      false),
    rclcpp::Parameter(
      "admittance_controller.admittance.enable_joint_acceleration_offset_limit",
      false),
    rclcpp::Parameter(
      "admittance_controller.base_transform_topic", base_transform_topic),
  };
}

moon_jtac_controller::AdmittanceCycleInput make_adapter_cycle_input(
  double force_y)
{
  moon_jtac_controller::AdmittanceCycleInput input;
  input.current_joint_positions = Eigen::Vector2d::Zero();
  input.reference_joint_positions = Eigen::Vector2d::Zero();
  input.reference_joint_velocities = Eigen::Vector2d::Zero();
  input.reference_joint_accelerations = Eigen::Vector2d::Zero();
  input.measured_wrench.setZero();
  input.measured_wrench[1] = force_y;
  return input;
}
}  // namespace

TEST(MoonJtacControllerTest, admittance_adapter_reports_filtered_wrench_and_memory)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup_with_real_admittance(
    adapter_test_parameters(false, 0.0)));
  auto * input = rig.controller.admittance_input_for_test();
  ASSERT_NE(input, nullptr);
  ASSERT_TRUE(input->reset_for_hold({0.0, 0.0}));

  moon_jtac_controller::AdmittanceCandidateCommand candidate;
  candidate.positions = Eigen::VectorXd::Zero(2);
  candidate.velocities = Eigen::VectorXd::Zero(2);
  candidate.accelerations = Eigen::VectorXd::Zero(2);
  moon_jtac_controller::AdmittanceWrenchSample sample;

  // 首周期滤波记忆为零：0.5 * 20 N = 10 N。
  auto cycle = make_adapter_cycle_input(20.0);
  EXPECT_EQ(
    input->prepare(cycle, 0.01, candidate),
    admittance_controller::StopReason::None);
  input->last_wrench_sample(sample);
  EXPECT_TRUE(sample.compensated_valid);
  EXPECT_NEAR(sample.compensated[1], 10.0, 1e-9);

  // 输入归零后仍保留上一周期滤波记忆：0.5 * 0 + 0.5 * 10 = 5 N。
  cycle = make_adapter_cycle_input(0.0);
  EXPECT_EQ(
    input->prepare(cycle, 0.01, candidate),
    admittance_controller::StopReason::None);
  input->last_wrench_sample(sample);
  EXPECT_TRUE(sample.compensated_valid);
  EXPECT_NEAR(sample.compensated[1], 5.0, 1e-9);
}

TEST(MoonJtacControllerTest, admittance_adapter_keeps_filter_success_when_candidate_rejected)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup_with_real_admittance(
    adapter_test_parameters(true, 1e-6)));
  auto * input = rig.controller.admittance_input_for_test();
  ASSERT_NE(input, nullptr);
  ASSERT_TRUE(input->reset_for_hold({0.0, 0.0}));

  moon_jtac_controller::AdmittanceCandidateCommand candidate;
  candidate.positions = Eigen::VectorXd::Zero(2);
  candidate.velocities = Eigen::VectorXd::Zero(2);
  candidate.accelerations = Eigen::VectorXd::Zero(2);
  moon_jtac_controller::AdmittanceWrenchSample sample;

  // 滤波成功提交，但修正量超过位置偏移限值：候选失败不能抹掉补偿力。
  auto cycle = make_adapter_cycle_input(20.0);
  EXPECT_EQ(
    input->prepare(cycle, 0.01, candidate),
    admittance_controller::StopReason::AdmittanceLimit);
  input->last_wrench_sample(sample);
  EXPECT_TRUE(sample.compensated_valid);
  EXPECT_NEAR(sample.compensated[1], 10.0, 1e-9);

  // 下一周期输入归零，但滤波记忆来自上一次成功处理：候选仍被拒绝，
  // 补偿力仍有效且数值为 5 N。
  cycle = make_adapter_cycle_input(0.0);
  EXPECT_EQ(
    input->prepare(cycle, 0.01, candidate),
    admittance_controller::StopReason::AdmittanceLimit);
  input->last_wrench_sample(sample);
  EXPECT_TRUE(sample.compensated_valid);
  EXPECT_NEAR(sample.compensated[1], 5.0, 1e-9);
}

TEST(MoonJtacControllerTest, admittance_adapter_keeps_filter_success_when_output_mapping_fails)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup_with_real_admittance(
    adapter_test_parameters(false, 0.0)));
  auto * input = rig.controller.admittance_input_for_test();
  ASSERT_NE(input, nullptr);
  ASSERT_TRUE(input->reset_for_hold({0.0, 0.0}));

  // 调用方未预分配候选缓冲：滤波已成功提交，但适配层输出尺寸检查失败。
  moon_jtac_controller::AdmittanceCandidateCommand candidate;
  moon_jtac_controller::AdmittanceWrenchSample sample;
  auto cycle = make_adapter_cycle_input(20.0);
  EXPECT_EQ(
    input->prepare(cycle, 0.01, candidate),
    admittance_controller::StopReason::InvalidInput);
  input->last_wrench_sample(sample);
  EXPECT_TRUE(sample.compensated_valid);
  EXPECT_NEAR(sample.compensated[1], 10.0, 1e-9);
}

TEST(MoonJtacControllerTest, admittance_adapter_invalid_inputs_have_no_compensated_wrench)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup_with_real_admittance(
    adapter_test_parameters(false, 0.0)));
  auto * input = rig.controller.admittance_input_for_test();
  ASSERT_NE(input, nullptr);
  ASSERT_TRUE(input->reset_for_hold({0.0, 0.0}));

  moon_jtac_controller::AdmittanceCandidateCommand candidate;
  candidate.positions = Eigen::VectorXd::Zero(2);
  candidate.velocities = Eigen::VectorXd::Zero(2);
  candidate.accelerations = Eigen::VectorXd::Zero(2);
  moon_jtac_controller::AdmittanceWrenchSample sample;

  // 原始力非有限：滤波前失败，不得产生补偿力。
  auto cycle = make_adapter_cycle_input(0.0);
  cycle.measured_wrench[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    input->prepare(cycle, 0.01, candidate),
    admittance_controller::StopReason::InvalidInput);
  input->last_wrench_sample(sample);
  EXPECT_FALSE(sample.raw_valid);
  EXPECT_FALSE(sample.compensated_valid);

  // 外部变换在滤波前不可用：返回运动学失败，同样没有补偿力。
  MoonControllerRig transform_rig;
  ASSERT_TRUE(transform_rig.setup_with_real_admittance(
    adapter_test_parameters(
      false, 0.0, "/jtac_adapter_test/base_transform")));
  auto * transform_input = transform_rig.controller.admittance_input_for_test();
  ASSERT_NE(transform_input, nullptr);
  ASSERT_TRUE(transform_input->reset_for_hold({0.0, 0.0}));
  auto transform_cycle = make_adapter_cycle_input(20.0);
  // 先走纯快照接口：没有发布样本时 required=true/available=false；超时
  // 判定已由核心负责，这里模拟核心拒绝后的 AdmittanceCycleInput。
  moon_jtac_controller::AdmittanceTransformStatus transform_status;
  ASSERT_TRUE(transform_input->read_transform_status(transform_status));
  EXPECT_TRUE(transform_status.required);
  EXPECT_FALSE(transform_status.available);
  transform_cycle.external_transform_required = true;
  transform_cycle.external_transform_valid = false;
  EXPECT_EQ(
    transform_input->prepare(transform_cycle, 0.01, candidate),
    admittance_controller::StopReason::KinematicsFailure);
  transform_input->last_wrench_sample(sample);
  EXPECT_FALSE(sample.compensated_valid);
}

TEST(BaselineReplay, normal_trajectory)
{
  EXPECT_TRUE(run_replay_scenario("normal_trajectory", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    if (!session.rig.setup()) {
      return false;
    }
    session.rig.feedback_follows_command = true;
    if (!session.rig.controller.inject_running_goal()) {
      return false;
    }
    if (!session.run_until_result(400)) {
      return false;
    }
    bool saw_sampled = false;
    bool saw_write = false;
    bool saw_history = false;
    for (const auto & cycle : capture.cycles) {
      if (
        cycle.trace_count > 0 &&
        cycle.traces[cycle.trace_count - 1].sampled)
      {
        saw_sampled = true;
        EXPECT_TRUE(cycle.joints.nominal_valid);
        EXPECT_EQ(cycle.joints.joint_count, 2u);
      }
      if (cycle.check_count > 0) {
        const auto & attempt = cycle.checks[cycle.check_count - 1];
        EXPECT_EQ(attempt.joint_count, 2u);
        if (attempt.accepted) {
          saw_write = true;
          EXPECT_TRUE(cycle.joints.command_written_this_cycle);
          for (size_t joint = 0; joint < attempt.joint_count; ++joint) {
            EXPECT_DOUBLE_EQ(
              cycle.joints.command_position[joint], attempt.positions[joint]);
            EXPECT_DOUBLE_EQ(
              cycle.joints.command_velocity[joint], attempt.velocities[joint]);
            EXPECT_DOUBLE_EQ(
              cycle.joints.command_acceleration[joint],
              attempt.accelerations[joint]);
          }
        }
      }
      if (cycle.joints.history_valid) {
        saw_history = true;
      }
    }
    EXPECT_TRUE(saw_sampled);
    EXPECT_TRUE(saw_write);
    EXPECT_TRUE(saw_history);
    return true;
  }));
}

TEST(BaselineReplay, derivative_field_combinations)
{
  EXPECT_TRUE(run_replay_scenario(
    "derivative_field_combinations", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      uint64_t index = 0;
      const auto record_goal = [&](FollowJointTrajectory::Goal goal) {
          auto response = session.rig.controller.goal_response_for_test(
            std::make_shared<FollowJointTrajectory::Goal>(goal));
          capture.requests.push_back(
            make_request_record(index++, goal, response));
          session.rig.controller.release_reserved_goal_for_test();
        };
      record_goal(make_replay_goal(false, false, false, false, false));
      record_goal(make_replay_goal(true, false, false, false, false));
      record_goal(make_replay_goal(true, true, false, false, false));
      record_goal(make_replay_goal(true, false, true, false, false));
      record_goal(make_replay_goal(true, false, false, true, false));
      record_goal(make_replay_goal(false, false, false, false, true));
      return true;
    }));
}

TEST(BaselineReplay, delayed_first_point)
{
  EXPECT_TRUE(run_replay_scenario(
    "delayed_first_point", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      // 首点不在 0 时刻的请求：验证接收阶段要求接管起点快照。
      auto goal = make_replay_goal(true, false, false, false, false, 1.0, 3.0);
      auto response = session.rig.controller.goal_response_for_test(
        std::make_shared<FollowJointTrajectory::Goal>(goal));
      capture.requests.push_back(make_request_record(0, goal, response));
      session.rig.controller.release_reserved_goal_for_test();
      if (!session.rig.controller.inject_pending_goal(1000000000LL, {0.1, 0.2})) {
        return false;
      }
      if (!session.step_at(0)) {
        return false;
      }
      if (!session.step_at(1000000000LL)) {
        return false;
      }
      for (int cycle = 0; cycle < 5; ++cycle) {
        if (!session.step()) {
          return false;
        }
      }
      return true;
    }));
}

TEST(BaselineReplay, future_start)
{
  EXPECT_TRUE(run_replay_scenario("future_start", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    if (!session.rig.setup()) {
      return false;
    }
    if (!session.rig.controller.inject_pending_goal(2000000000LL, {0.1, 0.2})) {
      return false;
    }
    if (!session.step_at(0)) {
      return false;
    }
    if (!session.step_at(1000000000LL)) {
      return false;
    }
    if (!session.step_at(2000000000LL)) {
      return false;
    }
    return session.step_at(2500000000LL);
  }));
}

TEST(BaselineReplay, expired_start)
{
  EXPECT_TRUE(run_replay_scenario("expired_start", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    if (!session.rig.setup()) {
      return false;
    }
    if (!session.rig.controller.inject_pending_goal(-200000000LL, {0.1, 0.2})) {
      return false;
    }
    return session.step_at(0) && session.step();
  }));
}

TEST(BaselineReplay, nonzero_velocity_cancel)
{
  EXPECT_TRUE(run_replay_scenario(
    "nonzero_velocity_cancel", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      session.rig.feedback_follows_command = true;
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      for (int cycle = 0; cycle < 10; ++cycle) {
        if (!session.step()) {
          return false;
        }
      }
      session.rig.controller.enqueue_cancel_for_test(true);
      return session.run_until_result();
    }));
}

TEST(BaselineReplay, endpoint_wait_cancel)
{
  EXPECT_TRUE(run_replay_scenario(
    "endpoint_wait_cancel", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      if (!session.step()) {
        return false;
      }
      if (!session.rig.controller.force_endpoint_wait_for_test()) {
        return false;
      }
      session.rig.controller.enqueue_cancel_for_test(true);
      return session.run_until_result();
    }));
}

TEST(BaselineReplay, candidate_limit)
{
  EXPECT_TRUE(run_replay_scenario("candidate_limit", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    session.rig.controller.use_fake_admittance = true;
    if (!session.rig.setup(1.0, 0.0, 0.0, true)) {
      return false;
    }
    session.rig.controller.relax_command_acceleration_for_test(100.0);
    // 最终命令速度上限极低：导纳候选在最终检查处被拒绝。
    if (!session.rig.controller.inject_running_goal(
        std::numeric_limits<double>::infinity(), 2.0, 0.4, 0.0, false, 1e-4))
    {
      return false;
    }
    if (!session.run_until_result(300, true)) {
      return false;
    }
    // 最终检查拒绝时命令出口不应被调用；与硬件/脚本出口拒绝区分。
    bool saw_final_check_reject = false;
    for (const auto & cycle : capture.cycles) {
      for (size_t i = 0; i < cycle.check_count; ++i) {
        if (!cycle.checks[i].accepted && !cycle.checks[i].sink_called) {
          saw_final_check_reject = true;
        }
      }
    }
    EXPECT_TRUE(saw_final_check_reject);
    return true;
  }));
}

TEST(BaselineReplay, brake_infeasible)
{
  EXPECT_TRUE(run_replay_scenario(
    "brake_infeasible", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      session.rig.feedback_follows_command = true;
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      for (int cycle = 0; cycle < 20; ++cycle) {
        if (!session.step()) {
          return false;
        }
      }
      const double upper = session.rig.command_values[0] + 0.005;
      session.rig.controller.set_stop_bounds_for_test({-3.0, -3.0}, {upper, 3.0});
      if (!session.step()) {
        return false;
      }
      return session.run_until_result();
    }));
}

TEST(BaselineReplay, write_failure_same_cycle_stop)
{
  EXPECT_TRUE(run_replay_scenario(
    "write_failure_same_cycle_stop", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      if (!session.step()) {
        return false;
      }
      session.rig.controller.fail_write_calls = 1;
      if (!session.step()) {
        return false;
      }
      const auto & cycle = capture.cycles.back();
      EXPECT_EQ(cycle.check_count, 2u);
      EXPECT_FALSE(cycle.checks[0].accepted);
      EXPECT_TRUE(cycle.checks[0].interface_called);
      EXPECT_FALSE(cycle.checks[0].interface_accepted);
      EXPECT_TRUE(cycle.checks[1].accepted);
      EXPECT_FALSE(cycle.checks[1].require_normal_tracking);
      EXPECT_TRUE(cycle.joints.command_written_this_cycle);
      return true;
    }));
}

TEST(BaselineReplay, stop_write_failure)
{
  EXPECT_TRUE(run_replay_scenario(
    "stop_write_failure", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      session.rig.controller.fail_write_calls = 2;
      if (!session.step()) {
        return false;
      }
      const auto & cycle = capture.cycles.back();
      EXPECT_EQ(cycle.check_count, 3u);
      EXPECT_FALSE(cycle.checks[0].accepted);
      EXPECT_TRUE(cycle.checks[0].require_normal_tracking);
      EXPECT_TRUE(cycle.checks[0].interface_called);
      EXPECT_FALSE(cycle.checks[0].interface_accepted);
      EXPECT_FALSE(cycle.checks[1].accepted);
      EXPECT_FALSE(cycle.checks[1].require_normal_tracking);
      EXPECT_TRUE(cycle.checks[1].interface_called);
      EXPECT_FALSE(cycle.checks[1].interface_accepted);
      EXPECT_TRUE(cycle.checks[2].accepted);
      EXPECT_FALSE(cycle.checks[2].require_normal_tracking);
      EXPECT_TRUE(cycle.checks[2].interface_accepted);
      EXPECT_TRUE(cycle.joints.command_written_this_cycle);
      EXPECT_EQ(
        static_cast<int>(cycle.state),
        static_cast<int>(admittance_controller::ExecutionState::Fault));
      return true;
    }));
}

TEST(BaselineReplay, feedback_unavailable)
{
  EXPECT_TRUE(run_replay_scenario(
    "feedback_unavailable", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      session.rig.position_values[0] =
        std::numeric_limits<double>::quiet_NaN();
      // 本场景预期 update() 返回 ERROR；录制仍必须完成。
      session.step_raw();
      return session.rig.controller.ready_result_count() == 1u;
    }));
}

TEST(BaselineReplay, ft_freeze)
{
  EXPECT_TRUE(run_replay_scenario("ft_freeze", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    session.rig.controller.use_fake_admittance = true;
    if (!session.rig.setup(1.0, 0.0, 0.0, true)) {
      return false;
    }
    session.rig.controller.relax_command_acceleration_for_test(100.0);
    if (!session.rig.controller.inject_running_goal()) {
      return false;
    }
    for (int cycle = 0; cycle < 3; ++cycle) {
      if (!session.step()) {
        return false;
      }
    }
    auto * fake = session.rig.controller.fake_admittance;
    if (fake == nullptr) {
      return false;
    }
    fake->wrench_valid = false;
    if (!session.run_until_result(300, true)) {
      return false;
    }
    bool saw_filter_commit = false;
    bool saw_filter_rejected = false;
    for (const auto & cycle : capture.cycles) {
      if (cycle.filter_committed) {
        saw_filter_commit = true;
      }
      if (
        cycle.snapshot.admittance_inputs_evaluated &&
        !cycle.filter_committed)
      {
        saw_filter_rejected = true;
      }
    }
    EXPECT_TRUE(saw_filter_commit);
    EXPECT_TRUE(saw_filter_rejected);
    return true;
  }));
}

TEST(BaselineReplay, transform_interruption)
{
  EXPECT_TRUE(run_replay_scenario(
    "transform_interruption", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      session.rig.controller.use_fake_admittance = true;
      if (!session.rig.setup(1.0, 0.0, 0.0, true)) {
        return false;
      }
      session.rig.controller.relax_command_acceleration_for_test(100.0);
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      for (int cycle = 0; cycle < 3; ++cycle) {
        if (!session.step()) {
          return false;
        }
      }
      auto * fake = session.rig.controller.fake_admittance;
      if (fake == nullptr) {
        return false;
      }
      fake->transform_valid = false;
      return session.run_until_result(300, true);
    }));
}

TEST(BaselineReplay, stop_confirmation_timeout)
{
  EXPECT_TRUE(run_replay_scenario(
    "stop_confirmation_timeout", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup(
          1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
          "test_moon_jtac_controller", "~/follow_joint_trajectory",
          true, 1.9, 0.0, 0.025, 1e-3, 1e-9))
      {
        return false;
      }
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      if (!session.step()) {
        return false;
      }
      session.rig.position_values = {0.5, 0.6};
      session.rig.controller.enqueue_cancel_for_test(true);
      for (int cycle = 0; cycle < 4; ++cycle) {
        if (!session.step()) {
          return false;
        }
      }
      return session.rig.controller.ready_result_count() == 1u;
    }));
}

TEST(BaselineReplay, parameter_version_mismatch)
{
  EXPECT_TRUE(run_replay_scenario(
    "parameter_version_mismatch", [](jtac_replay::Capture & capture) {
      {
        ReplaySession session(capture, "motion");
        if (!session.rig.setup()) {
          return false;
        }
        if (!session.rig.controller.inject_pending_goal(0, {0.1, 0.2})) {
          return false;
        }
        session.rig.controller.bump_parameter_version_for_test();
        if (!session.step()) {
          return false;
        }
      }
      {
        ReplaySession session(capture, "admittance");
        session.rig.controller.use_fake_admittance = true;
        if (!session.rig.setup(1.0, 0.0, 0.0, true)) {
          return false;
        }
        if (!session.rig.controller.inject_pending_goal(0, {0.1, 0.2})) {
          return false;
        }
        session.rig.controller.bump_admittance_parameter_version_for_test();
        if (!session.step()) {
          return false;
        }
      }
      {
        ReplaySession session(capture, "stop");
        if (!session.rig.setup()) {
          return false;
        }
        if (!session.rig.controller.inject_pending_goal(0, {0.1, 0.2})) {
          return false;
        }
        session.rig.controller.bump_stop_parameter_version_for_test();
        if (!session.step()) {
          return false;
        }
      }
      return true;
    }));
}

TEST(BaselineReplay, delayed_cancel)
{
  EXPECT_TRUE(run_replay_scenario("delayed_cancel", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    if (!session.rig.setup()) {
      return false;
    }
    if (!session.rig.controller.inject_running_goal()) {
      return false;
    }
    if (!session.step()) {
      return false;
    }
    // 旧目标身份的延迟取消：只消费，不影响当前目标。
    session.rig.controller.enqueue_cancel_for_test(false);
    if (!session.step()) {
      return false;
    }
    session.rig.controller.enqueue_cancel_for_test(true);
    return session.run_until_result();
  }));
}

TEST(BaselineReplay, result_consumer_lag)
{
  EXPECT_TRUE(run_replay_scenario(
    "result_consumer_lag", [](jtac_replay::Capture & capture) {
      ReplaySession session(capture, "single");
      if (!session.rig.setup()) {
        return false;
      }
      if (!session.rig.controller.inject_running_goal()) {
        return false;
      }
      if (!session.step()) {
        return false;
      }
      if (!session.rig.controller.force_fault_for_test()) {
        return false;
      }
      if (!session.step()) {
        return false;
      }
      // 注入目标没有真实 Action handle：结果必须保留而不是丢弃。
      session.rig.controller.deliver_goal_results_for_test();
      if (!session.step()) {
        return false;
      }
      session.rig.controller.deliver_goal_results_for_test();
      return session.rig.controller.ready_result_count() == 1u;
    }));
}

TEST(BaselineReplay, dual_instance_interleaving)
{
  EXPECT_TRUE(run_replay_scenario(
    "dual_instance_interleaving", [](jtac_replay::Capture & capture) {
      ReplaySession left(capture, "left");
      ReplaySession right(capture, "right");
      if (!left.rig.setup(
          1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
          "jtac_replay_left", "~/follow_joint_trajectory",
          true, 1.9, 0.0, 1.0, 1e-3, 1e-3, true,
          "左臂回放", "tests#replay.left", ""))
      {
        return false;
      }
      if (!right.rig.setup(
          1.0, 0.0, 0.0, false, 0.01, 0.01, 0.1, 0.1, 0.02, 0.01,
          "jtac_replay_right", "~/follow_joint_trajectory",
          true, 1.9, 0.0, 1.0, 1e-3, 1e-3, true,
          "右臂回放", "tests#replay.right", ""))
      {
        return false;
      }
      if (!left.rig.controller.inject_running_goal() ||
        !right.rig.controller.inject_running_goal())
      {
        return false;
      }
      for (int cycle = 0; cycle < 4; ++cycle) {
        if (!left.step() || !right.step()) {
          return false;
        }
      }
      left.rig.controller.enqueue_cancel_for_test(true);
      if (!left.run_until_result()) {
        return false;
      }
      for (int cycle = 0; cycle < 2; ++cycle) {
        if (!right.step()) {
          return false;
        }
      }
      return left.rig.controller.ready_result_count() == 1u &&
             right.rig.controller.ready_result_count() == 0u;
    }));
}



namespace
{
struct DualEntryAttempt
{
  bool require_normal_tracking = false;
  bool accepted = false;
  size_t joint_count = 0;
  std::array<double, moon_jtac_controller::kMaxFeedbackJoints> positions{};
};

struct DualEntryCycle
{
  int state = 0;
  int stop_phase = 0;
  int source = 0;
  bool write_attempted = false;
  bool write_ok = false;
  bool committed = false;
  double committed_after = 0.0;
  bool stop_command_complete = false;
  bool stop_confirmed = false;
  std::vector<double> command_positions;
  std::array<DualEntryAttempt, 4> attempts{};
  size_t attempt_count = 0;
};

size_t first_stopping_index(const std::vector<DualEntryCycle> & cycles)
{
  for (size_t index = 0; index < cycles.size(); ++index)
  {
    if (
      cycles[index].state ==
      static_cast<int>(admittance_controller::ExecutionState::Stopping))
    {
      return index;
    }
  }
  return cycles.size();
}

std::vector<std::string> compare_dual_entry(
  const std::vector<DualEntryCycle> & pure,
  const std::vector<DualEntryCycle> & ros, size_t allowed_offset,
  bool compare_command_positions,
  moon_jtac_controller::GoalOutcome pure_outcome,
  admittance_controller::StopReason pure_reason,
  moon_jtac_controller::GoalOutcome ros_outcome,
  admittance_controller::StopReason ros_reason)
{
  std::vector<std::string> errors;
  const auto fail = [&errors](const std::string & message) {
      errors.push_back(message);
    };
  if (pure_outcome != ros_outcome)
  {
    fail("terminal outcome differs");
  }
  if (pure_reason != ros_reason)
  {
    fail("terminal reason differs");
  }
  const size_t pure_stop = first_stopping_index(pure);
  const size_t ros_stop = first_stopping_index(ros);
  if (pure_stop == pure.size())
  {
    fail("pure entry never entered Stopping");
  }
  if (ros_stop == ros.size())
  {
    fail("ros entry never entered Stopping");
  }
  if (!errors.empty())
  {
    return errors;
  }
  const size_t offset = pure_stop > ros_stop ?
    pure_stop - ros_stop : ros_stop - pure_stop;
  if (offset > allowed_offset)
  {
    fail(
      "handoff offset " + std::to_string(offset) + " exceeds " +
      std::to_string(allowed_offset));
  }

  const auto compare_cycle = [&](
    const DualEntryCycle & left, const DualEntryCycle & right,
    const std::string & where) {
      if (left.state != right.state)
      {
        fail(where + ": state differs");
      }
      if (left.stop_phase != right.stop_phase)
      {
        fail(where + ": stop phase differs");
      }
      if (left.source != right.source)
      {
        fail(where + ": source differs");
      }
      if (left.write_attempted != right.write_attempted)
      {
        fail(where + ": write_attempted differs");
      }
      if (left.write_ok != right.write_ok)
      {
        fail(where + ": write_ok differs");
      }
      if (left.committed != right.committed)
      {
        fail(where + ": committed differs");
      }
      if (std::abs(left.committed_after - right.committed_after) > 1e-9)
      {
        fail(where + ": committed_after differs");
      }
      if (left.stop_command_complete != right.stop_command_complete)
      {
        fail(where + ": stop_command_complete differs");
      }
      if (left.stop_confirmed != right.stop_confirmed)
      {
        fail(where + ": stop_confirmed differs");
      }
      if (left.command_positions.size() != right.command_positions.size())
      {
        fail(where + ": command size differs");
      }
      else if (compare_command_positions)
      {
        for (size_t joint = 0; joint < left.command_positions.size(); ++joint)
        {
          if (
            std::abs(
              left.command_positions[joint] - right.command_positions[joint]) >
            1e-6)
          {
            fail(
              where + ": command differs at joint " + std::to_string(joint) +
              " pure=" + std::to_string(left.command_positions[joint]) +
              " ros=" + std::to_string(right.command_positions[joint]));
          }
        }
      }
      if (left.attempt_count != right.attempt_count)
      {
        fail(where + ": write attempt count differs");
        return;
      }
      for (size_t attempt = 0; attempt < left.attempt_count; ++attempt)
      {
        const auto & left_attempt = left.attempts[attempt];
        const auto & right_attempt = right.attempts[attempt];
        if (
          left_attempt.require_normal_tracking !=
          right_attempt.require_normal_tracking)
        {
          fail(
            where + ": attempt " + std::to_string(attempt) + " kind differs");
        }
        if (left_attempt.accepted != right_attempt.accepted)
        {
          fail(
            where + ": attempt " + std::to_string(attempt) +
            " acceptance differs");
        }
        if (left_attempt.joint_count != right_attempt.joint_count)
        {
          fail(
            where + ": attempt " + std::to_string(attempt) +
            " joint count differs");
          continue;
        }
        if (!compare_command_positions)
        {
          continue;
        }
        for (size_t joint = 0; joint < left_attempt.joint_count; ++joint)
        {
          if (
            std::abs(
              left_attempt.positions[joint] - right_attempt.positions[joint]) >
            1e-6)
          {
            fail(
              where + ": attempt " + std::to_string(attempt) +
              " position differs at joint " + std::to_string(joint) +
              " pure=" + std::to_string(left_attempt.positions[joint]) +
              " ros=" + std::to_string(right_attempt.positions[joint]));
          }
        }
      }
    };

  // 对齐前的公共前缀同样逐周期比较；候选提交时点等差异不能因位于停止前
  // 就被忽略。
  const size_t prefix = std::min(pure_stop, ros_stop);
  for (size_t index = 0; index < prefix; ++index)
  {
    compare_cycle(
      pure[index], ros[index], "prefix cycle " + std::to_string(index));
  }

  const size_t pure_remaining = pure.size() - pure_stop;
  const size_t ros_remaining = ros.size() - ros_stop;
  // 对齐后的完整长度必须相同；未匹配尾部不能被静默忽略。
  if (pure_remaining != ros_remaining)
  {
    fail(
      "remaining cycle count differs: pure=" + std::to_string(pure_remaining) +
      " ros=" + std::to_string(ros_remaining));
  }
  const size_t common = std::min(pure_remaining, ros_remaining);
  for (size_t offset_index = 0; offset_index < common; ++offset_index)
  {
    compare_cycle(
      pure[pure_stop + offset_index], ros[ros_stop + offset_index],
      "stop offset " + std::to_string(offset_index));
  }
  return errors;
}

DualEntryCycle dual_entry_from_pure(
  const jtac_test::PureCoreCycleRecord & record)
{
  DualEntryCycle cycle;
  cycle.state = record.state;
  cycle.stop_phase = record.stop_phase;
  cycle.source = record.source;
  cycle.write_attempted = record.write_attempted;
  cycle.write_ok = record.write_ok;
  cycle.committed = record.committed;
  cycle.committed_after = record.committed_after;
  cycle.stop_command_complete = record.stop_command_complete;
  cycle.stop_confirmed = record.stop_confirmed;
  cycle.command_positions = record.command_positions;
  cycle.attempt_count = record.write_attempt_count;
  for (size_t attempt = 0; attempt < record.write_attempt_count; ++attempt)
  {
    const auto & source = record.write_attempts[attempt];
    auto & target = cycle.attempts[attempt];
    target.require_normal_tracking = source.require_normal_tracking;
    target.accepted = source.accepted;
    target.joint_count = source.joint_count;
    target.positions = source.positions;
  }
  return cycle;
}

void collect_ros_dual_entry(
  MoonControllerRig & rig, int cancel_cycle, int fail_write_cycle,
  std::vector<DualEntryCycle> & cycles)
{
  const auto period = rclcpp::Duration::from_seconds(0.01);
  rig.controller.record_write_attempts_ = true;
  for (int cycle = 0; cycle < 600; ++cycle)
  {
    if (cycle == cancel_cycle)
    {
      rig.controller.enqueue_cancel_for_test(true);
    }
    if (cycle == fail_write_cycle)
    {
      // 下一个出口调用失败一次；同周期停止回退仍可成功。
      rig.controller.fail_write_calls = 1;
    }
    rig.controller.begin_write_attempt_cycle_for_test();
    const auto result = rig.step(rclcpp::Time(0), period);
    DualEntryCycle record;
    record.state = static_cast<int>(rig.controller.state());
    record.stop_phase = static_cast<int>(rig.controller.stop_phase());
    moon_jtac_controller::ExecutionTrace trace;
    if (rig.controller.latest_trace_for_test(trace))
    {
      record.source = trace.output_source;
      record.write_attempted = trace.write_attempted;
      record.write_ok = trace.write_ok;
      record.committed = trace.committed;
      record.committed_after = trace.committed_after;
    }
    record.stop_command_complete = rig.controller.stop_runtime().command_complete;
    record.stop_confirmed = rig.controller.stop_runtime().confirmed;
    record.command_positions =
      rig.controller.last_commanded_for_test().position;
    record.attempt_count = rig.controller.recorded_write_attempt_count_;
    for (size_t attempt = 0; attempt < record.attempt_count; ++attempt)
    {
      const auto & source =
        rig.controller.recorded_write_attempts_[attempt];
      auto & target = record.attempts[attempt];
      target.require_normal_tracking = source.require_normal_tracking;
      target.accepted = source.accepted;
      target.joint_count = source.joint_count;
      target.positions = source.positions;
    }
    cycles.push_back(record);
    if (result != controller_interface::return_type::OK)
    {
      break;
    }
    if (
      rig.controller.ready_result_count() > 0 &&
      !rig.controller.has_active_goal_for_test())
    {
      break;
    }
  }
}

std::string join_errors(const std::vector<std::string> & errors)
{
  std::string joined;
  for (const auto & error : errors)
  {
    joined += error;
    joined += '\n';
  }
  return joined;
}

void collect_pure_dual_entry(
  jtac_test::PureCoreGoalRunner & runner,
  std::vector<DualEntryCycle> & cycles)
{
  int cycle = 0;
  while (!runner.finished() && cycle < 600)
  {
    ASSERT_EQ(runner.step(), moon_jtac_controller::CycleStatus::Ok);
    ++cycle;
  }
  ASSERT_TRUE(runner.finished());
  for (const auto & record : runner.records())
  {
    cycles.push_back(dual_entry_from_pure(record));
  }
}
}  // namespace

TEST(MoonJtacControllerTest, pure_core_and_ros_entry_produce_same_cancel_sequence)
{
  // 同一组规范化输入（起点、轨迹、反馈跟随命令、取消周期）分别驱动纯核心和
  // ROS 封装。对齐后要求剩余周期数完全相同，并逐周期比较状态、来源、
  // 提交标记与每一次命令尝试（内容 + 接受结果）。
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 2;
  options.start_positions = {0.1, 0.2};
  options.position_delta = 0.4;
  options.duration = 2.0;
  options.controller_defaults = true;
  options.cancel_cycle = 20;
  jtac_test::PureCoreGoalRunner pure(options);
  ASSERT_TRUE(pure.setup()) << pure.setup_error();
  std::vector<DualEntryCycle> pure_cycles;
  collect_pure_dual_entry(pure, pure_cycles);
  const auto pure_result = pure.result();

  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  std::vector<DualEntryCycle> ros_cycles;
  collect_ros_dual_entry(rig, 20, -1, ros_cycles);

  auto * ros_context = rig.controller.ready_context_for_test();
  ASSERT_NE(ros_context, nullptr);
  // RealtimeBuffer 交接允许取消请求晚一个周期生效；其余偏移不接受。
  const auto errors = compare_dual_entry(
    pure_cycles, ros_cycles, 1, true, pure_result.outcome, pure_result.reason,
    ros_context->outcome, ros_context->original_reason);
  EXPECT_TRUE(errors.empty()) << join_errors(errors);
  EXPECT_LT(first_stopping_index(pure_cycles), pure_cycles.size());
  EXPECT_LT(first_stopping_index(ros_cycles), ros_cycles.size());
}

TEST(MoonJtacControllerTest, pure_core_and_ros_entry_match_with_real_admittance)
{
  // 两端都走真实导纳运行层（非 FakeAdmittanceInput）。FT 力为零，避免宿主
  // 运动学差异污染结构对照；滤波/积分/提交仍真实执行。
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 2;
  options.start_positions = {0.1, 0.2};
  options.position_delta = 0.4;
  options.duration = 2.0;
  options.controller_defaults = true;
  options.enable_admittance = true;
  options.wrench_raw = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  options.cancel_cycle = 20;
  jtac_test::PureCoreGoalRunner pure(options);
  ASSERT_TRUE(pure.setup()) << pure.setup_error();
  std::vector<DualEntryCycle> pure_cycles;
  collect_pure_dual_entry(pure, pure_cycles);
  const auto pure_result = pure.result();
  EXPECT_EQ(pure_result.outcome, moon_jtac_controller::GoalOutcome::Cancelled);
  EXPECT_GT(pure_result.admittance_prepares, 0);
  EXPECT_GT(pure_result.admittance_commits, 0);

  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup_with_real_admittance(
    adapter_test_parameters(false, 0.0)));
  auto * admittance_input = rig.controller.admittance_input_for_test();
  ASSERT_NE(admittance_input, nullptr);
  // 生产适配器配置了真实 FT 名称；FakeAdmittanceInput 的默认为空。
  EXPECT_FALSE(admittance_input->ft_sensor_name().empty());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  std::vector<DualEntryCycle> ros_cycles;
  collect_ros_dual_entry(rig, 20, -1, ros_cycles);

  auto * ros_context = rig.controller.ready_context_for_test();
  ASSERT_NE(ros_context, nullptr);
  const auto errors = compare_dual_entry(
    pure_cycles, ros_cycles, 1, false, pure_result.outcome, pure_result.reason,
    ros_context->outcome, ros_context->original_reason);
  EXPECT_TRUE(errors.empty()) << join_errors(errors);
}

TEST(MoonJtacControllerTest, pure_core_and_ros_entry_match_write_fallback)
{
  // 正常候选写入被拒后，同一周期必须继续尝试停止命令。对照包含每次尝试
  // 的内容、类型与接受结果。
  jtac_test::PureCoreGoalOptions options;
  options.joint_count = 2;
  options.start_positions = {0.1, 0.2};
  options.position_delta = 0.4;
  options.duration = 2.0;
  options.controller_defaults = true;
  options.fail_normal_write_cycle = 10;
  jtac_test::PureCoreGoalRunner pure(options);
  ASSERT_TRUE(pure.setup()) << pure.setup_error();
  std::vector<DualEntryCycle> pure_cycles;
  collect_pure_dual_entry(pure, pure_cycles);
  const auto pure_result = pure.result();
  EXPECT_EQ(pure_result.outcome, moon_jtac_controller::GoalOutcome::Aborted);
  EXPECT_EQ(pure_result.reason, admittance_controller::StopReason::WriteFailure);

  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  std::vector<DualEntryCycle> ros_cycles;
  collect_ros_dual_entry(rig, -1, 10, ros_cycles);

  auto * ros_context = rig.controller.ready_context_for_test();
  ASSERT_NE(ros_context, nullptr);
  const auto errors = compare_dual_entry(
    pure_cycles, ros_cycles, 0, true, pure_result.outcome, pure_result.reason,
    ros_context->outcome, ros_context->original_reason);
  EXPECT_TRUE(errors.empty()) << join_errors(errors);

  // 注入周期必须真的出现“正常候选拒绝 → 停止接受”两次尝试。
  bool saw_fallback = false;
  for (const auto & cycle : pure_cycles)
  {
    if (
      cycle.attempt_count >= 2 && cycle.attempts[0].require_normal_tracking &&
      !cycle.attempts[0].accepted &&
      !cycle.attempts[1].require_normal_tracking &&
      cycle.attempts[1].accepted)
    {
      saw_fallback = true;
    }
  }
  EXPECT_TRUE(saw_fallback);
}

TEST(MoonJtacControllerTest, dual_entry_comparison_rejects_structural_changes)
{
  // 对照器自身的变异检查：增加停止周期、遗漏回退尝试或改变提交时点都必须
  // 被发现，避免“只比较公共前缀”看起来通过。
  DualEntryCycle running;
  running.state =
    static_cast<int>(admittance_controller::ExecutionState::Running);
  running.source = static_cast<int>(moon_jtac_controller::OutputSource::Trajectory);
  running.write_attempted = true;
  running.write_ok = true;
  running.committed = true;
  running.committed_after = 0.1;
  running.attempt_count = 1;
  running.attempts[0].require_normal_tracking = true;
  running.attempts[0].accepted = true;
  running.attempts[0].joint_count = 2;
  running.attempts[0].positions[0] = 0.1;
  running.attempts[0].positions[1] = 0.2;

  DualEntryCycle stopping = running;
  stopping.state =
    static_cast<int>(admittance_controller::ExecutionState::Stopping);
  stopping.source = static_cast<int>(moon_jtac_controller::OutputSource::Stopping);
  stopping.committed = false;
  stopping.attempt_count = 2;
  stopping.attempts[1].require_normal_tracking = false;
  stopping.attempts[1].accepted = true;
  stopping.attempts[1].joint_count = 2;

  const std::vector<DualEntryCycle> pure{running, stopping};
  const std::vector<DualEntryCycle> same = pure;
  const auto baseline_errors = compare_dual_entry(
    pure, same, 0, true, moon_jtac_controller::GoalOutcome::Cancelled,
    admittance_controller::StopReason::Cancel, moon_jtac_controller::GoalOutcome::Cancelled,
    admittance_controller::StopReason::Cancel);
  EXPECT_TRUE(baseline_errors.empty()) << join_errors(baseline_errors);

  auto extra_cycle = same;
  extra_cycle.push_back(stopping);
  const auto extra_errors = compare_dual_entry(
    pure, extra_cycle, 0, true, moon_jtac_controller::GoalOutcome::Cancelled,
    admittance_controller::StopReason::Cancel, moon_jtac_controller::GoalOutcome::Cancelled,
    admittance_controller::StopReason::Cancel);
  EXPECT_FALSE(extra_errors.empty());

  auto missing_attempt = same;
  missing_attempt[1].attempt_count = 1;
  const auto attempt_errors = compare_dual_entry(
    pure, missing_attempt, 0, true, moon_jtac_controller::GoalOutcome::Cancelled,
    admittance_controller::StopReason::Cancel, moon_jtac_controller::GoalOutcome::Cancelled,
    admittance_controller::StopReason::Cancel);
  EXPECT_FALSE(attempt_errors.empty());

  auto commit_changed = same;
  commit_changed[0].committed_after += 0.01;
  const auto commit_errors = compare_dual_entry(
    pure, commit_changed, 0, true, moon_jtac_controller::GoalOutcome::Cancelled,
    admittance_controller::StopReason::Cancel, moon_jtac_controller::GoalOutcome::Cancelled,
    admittance_controller::StopReason::Cancel);
  EXPECT_FALSE(commit_errors.empty());
}



TEST(BaselineReplay, invalid_period_hold)
{
  EXPECT_TRUE(run_replay_scenario("invalid_period_hold", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    if (!session.rig.setup()) {
      return false;
    }
    // 非法周期：不推进状态，不产生结果，但仍录制本周期诊断。
    const auto result = session.step_raw(0.0);
    return result == controller_interface::return_type::ERROR &&
           session.rig.controller.ready_result_count() == 0u;
  }));
}

TEST(BaselineReplay, endpoint_wait_timeout)
{
  EXPECT_TRUE(run_replay_scenario("endpoint_wait_timeout", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    // 路径/跟随容差放宽；目标容差严格；完成等待上限 0.05 s。
    if (!session.rig.setup(
        0.05, 0.0, 0.0, false, 0.001, 0.0, 10.0, 10.0, 0.001, 0.0))
    {
      return false;
    }
    session.rig.feedback_follows_command = false;
    if (!session.rig.controller.inject_running_goal()) {
      return false;
    }
    if (!session.run_until_result(450, true)) {
      return false;
    }
    auto * context = session.rig.controller.ready_context_for_test();
    return context != nullptr &&
           context->outcome == moon_jtac_controller::GoalOutcome::Aborted &&
           context->original_reason ==
           admittance_controller::StopReason::GoalCompletionTimeout;
  }));
}

TEST(BaselineReplay, second_goal_after_cancel)
{
  EXPECT_TRUE(run_replay_scenario("second_goal_after_cancel", [](jtac_replay::Capture & capture) {
    ReplaySession session(capture, "single");
    if (!session.rig.setup()) {
      return false;
    }
    if (!session.rig.controller.inject_running_goal()) {
      return false;
    }
    for (int cycle = 0; cycle < 5; ++cycle) {
      if (!session.step()) {
        return false;
      }
    }
    session.rig.controller.enqueue_cancel_for_test(true);
    if (!session.run_until_result(300, true)) {
      return false;
    }
    // 旧结果仍留在账本；新目标从当前状态重新接管并完成。
    const size_t ready_before = session.rig.controller.ready_result_count();
    if (!session.rig.controller.inject_running_goal()) {
      return false;
    }
    for (int cycle = 0; cycle < 500; ++cycle) {
      if (session.rig.controller.ready_result_count() > ready_before) {
        return true;
      }
      if (!session.step()) {
        return false;
      }
    }
    return false;
  }));
}



TEST(MoonJtacControllerTest, ros_full_update_latency_is_reported_separately)
{
  MoonControllerRig rig;
  ASSERT_TRUE(rig.setup());
  rig.feedback_follows_command = true;
  ASSERT_TRUE(rig.controller.inject_running_goal());
  const auto period = rclcpp::Duration::from_seconds(0.01);
  // 固定预热与实际测量使用同一输入（含正常轨迹、导纳关闭）；不把保持空转
  // 当作完整 update 的代表。
  for (int cycle = 0; cycle < 50; ++cycle)
  {
    ASSERT_EQ(
      rig.step(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  std::vector<double> samples_us;
  samples_us.reserve(200);
  size_t overruns = 0;
  for (int cycle = 0; cycle < 200; ++cycle)
  {
    const auto start = std::chrono::steady_clock::now();
    const auto result = rig.step(rclcpp::Time(0), period);
    const auto finish = std::chrono::steady_clock::now();
    ASSERT_EQ(result, controller_interface::return_type::OK);
    const double elapsed_us =
      std::chrono::duration<double, std::micro>(finish - start).count();
    samples_us.push_back(elapsed_us);
    if (elapsed_us > period.seconds() * 1e6)
    {
      ++overruns;
    }
  }
  const double mean = std::accumulate(
    samples_us.begin(), samples_us.end(), 0.0) /
    static_cast<double>(samples_us.size());
  std::sort(samples_us.begin(), samples_us.end());
  const double p50 = samples_us[samples_us.size() / 2];
  const double p99 = samples_us[
    static_cast<size_t>(0.99 * static_cast<double>(samples_us.size() - 1))];
  const double max = samples_us.back();
  std::cerr << "[ros-rt] full_update n=" << samples_us.size()
            << " mean_us=" << mean
            << " p50_us=" << p50 << " p99_us=" << p99
            << " max_us=" << max << " overruns=" << overruns << std::endl;
  // 与核心测量同样使用宽松上限；整周期预算仍是 10 ms。
  EXPECT_LE(p99, 5000.0);
  EXPECT_LE(max, 20000.0);
  EXPECT_EQ(overruns, 0u);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  g_count_allocations = true;
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
