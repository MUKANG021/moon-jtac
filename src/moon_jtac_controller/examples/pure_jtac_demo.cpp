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

// 非 ROS 完整 JTAC 示例：配置、假运动学、目标提交、周期输入、命令出口、
// 非零速度取消、故障停止和多周期结果确认。用真实 AdmittanceRuntimeAdapter，
// 不复制滤波/积分算法。

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "admittance_controller/admittance_runtime.hpp"
#include "admittance_controller/kinematics_contract.hpp"
#include "moon_jtac_controller/admittance_runtime_adapter.hpp"
#include "moon_jtac_controller/goal_ledger.hpp"
#include "moon_jtac_controller/jtac_core.hpp"
#include "moon_jtac_controller/trajectory_tolerances.hpp"
#include "moon_jtac_controller/types/cycle_clock.hpp"
#include "moon_jtac_controller/types/jtac_configuration.hpp"
#include "moon_jtac_controller/types/trajectory_request.hpp"

namespace
{
using admittance_controller::CoreStatus;
using admittance_controller::KinematicsFrameId;
using admittance_controller::KinematicsFrameSet;
using admittance_controller::KinematicsModel;
using admittance_controller::KinematicsModelIdentity;
using admittance_controller::StopReason;
using moon_jtac_controller::CommandSink;
using moon_jtac_controller::CycleInput;
using moon_jtac_controller::CycleInputSource;
using moon_jtac_controller::CycleStatus;
using moon_jtac_controller::GoalOutcome;
using moon_jtac_controller::GoalPhase;
using moon_jtac_controller::JtacCore;

/// 示例宿主运动学：一致的 6 维映射，不模拟真实机器人。
class DemoKinematics final : public KinematicsModel
{
public:
  DemoKinematics()
  {
    frames_.ft = "ft";
    frames_.tip = "tip";
    frames_.control = "control";
    frames_.cog = "cog";
    frames_.world_base = "world";
  }

  bool ready() const override { return true; }
  const KinematicsFrameSet & frames() const override { return frames_; }
  const KinematicsModelIdentity & identity() const override { return identity_; }

  bool calculate_frame(
    KinematicsFrameId /*frame*/, const Eigen::VectorXd & /*positions*/,
    Eigen::Isometry3d & transform) override
  {
    transform = Eigen::Isometry3d::Identity();
    return true;
  }

  bool cartesian_to_joint(
    const Eigen::VectorXd & positions,
    const admittance_controller::Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) override
  {
    if (positions.size() == 0)
    {
      return false;
    }
    joint_deltas.setZero(positions.size());
    joint_deltas = 0.5 * cartesian_deltas.head(positions.size());
    return true;
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd & positions, const Eigen::VectorXd & joint_deltas,
    admittance_controller::Vector6d & cartesian_deltas) override
  {
    if (positions.size() == 0 || joint_deltas.size() != positions.size())
    {
      return false;
    }
    cartesian_deltas.setZero();
    cartesian_deltas.head(positions.size()) = 2.0 * joint_deltas;
    return true;
  }

private:
  KinematicsFrameSet frames_;
  KinematicsModelIdentity identity_;
};

/// 示例输入源：有限 FT 元数据与零力；不需要外部变换。
class DemoInputSource final : public CycleInputSource
{
public:
  bool read_joint_feedback(moon_jtac_controller::JointFeedbackView &) override
  {
    return false;
  }

  bool read_ft_metadata(moon_jtac_controller::FtMetadataView & view) override
  {
    view = moon_jtac_controller::FtMetadataView{};
    view.valid_present = true;
    view.age_present = true;
    view.sequence_present = true;
    view.valid = 1.0;
    view.age_seconds = 0.0;
    view.sequence = static_cast<double>(sequence_++);
    view.values_finite = true;
    return true;
  }

  bool read_wrench(moon_jtac_controller::WrenchView & view) override
  {
    view = moon_jtac_controller::WrenchView{};
    view.raw_valid = true;
    return true;
  }

  bool read_transform(moon_jtac_controller::TransformView & view) override
  {
    view = moon_jtac_controller::TransformView{};
    return true;
  }

private:
  double sequence_ = 1.0;
};

/// 示例命令出口：记录最后命令；始终接受。
class DemoCommandSink final : public CommandSink
{
public:
  moon_jtac_controller::WriteResult write(
    const admittance_controller::JointCommandView & command) noexcept override
  {
    ++calls;
    if (command.position.data != nullptr)
    {
      last_positions.assign(
        command.position.data, command.position.data + command.position.size);
    }
    if (command.velocity.data != nullptr)
    {
      last_velocities.assign(
        command.velocity.data, command.velocity.data + command.velocity.size);
    }
    moon_jtac_controller::WriteResult result;
    result.outcome = moon_jtac_controller::WriteOutcome::Accepted;
    return result;
  }

  int calls = 0;
  std::vector<double> last_positions;
  std::vector<double> last_velocities;
};

struct ScenarioResult
{
  bool ok = false;
  GoalOutcome outcome = GoalOutcome::None;
  StopReason reason = StopReason::None;
  StopReason stop_failure = StopReason::None;
  int cancel_cycle = -1;
  int stop_cycles = 0;
  double cancel_velocity = 0.0;
};

moon_jtac_controller::JtacConfiguration make_configuration(
  size_t joint_count, bool stop_configured)
{
  moon_jtac_controller::JtacConfigurationInput input;
  for (size_t joint = 0; joint < joint_count; ++joint)
  {
    input.joints.push_back("joint_" + std::to_string(joint + 1));
  }
  input.command_interfaces = {"position"};
  input.state_interfaces = {"position"};
  input.action_name = "follow_joint_trajectory";
  input.enable_admittance = true;
  input.admittance_parameters_external = true;
  input.max_trajectory_points = 100;
  input.max_trajectory_duration = 60.0;
  input.position_min.assign(joint_count, -3.0);
  input.position_max.assign(joint_count, 3.0);
  input.max_velocity.assign(joint_count, 1.0);
  input.max_acceleration.assign(joint_count, 2.0);
  input.start_position_tolerance = 0.1;
  input.start_velocity_tolerance = 0.1;
  input.goal_start_lateness_tolerance = 0.1;
  input.control_period_min = 0.0;
  input.control_period_max = 0.0;
  input.goal_completion_timeout = 1.0;
  input.default_path_position_tolerance = 0.1;
  input.default_goal_position_tolerance = 0.01;
  input.default_goal_velocity_tolerance = 0.01;
  input.following_position_tolerance = 0.1;
  input.completion_position_tolerance = 0.02;
  input.completion_velocity_tolerance = 0.01;
  input.endpoint_velocity_tolerance = 1e-3;
  input.stop_settle_duration = 0.0;
  input.stop_timeout = 1.0;
  if (stop_configured)
  {
    input.stop_deceleration.assign(joint_count, 1.9);
    input.stopped_velocity_tolerance.assign(joint_count, 1e-3);
    input.stop_position_tolerance.assign(joint_count, 1e-3);
    input.stop_following_error.assign(joint_count, 0.1);
  }
  moon_jtac_controller::JtacConfiguration configuration;
  moon_jtac_controller::ConfigurationError error;
  if (!moon_jtac_controller::build_jtac_configuration(input, configuration, error))
  {
    std::cerr << "configuration failed: " << error.field << ": " << error.reason
              << std::endl;
    return {};
  }
  return configuration;
}

admittance_controller::AdmittanceRuntimeParameters make_admittance_parameters()
{
  admittance_controller::AdmittanceRuntimeParameters parameters;
  parameters.core.mass_inv << 0.2, 0.16, 0.14, 1.2, 1.1, 1.0;
  parameters.core.damping << 11.0, 13.2, 15.4, 1.6, 1.8, 2.0;
  parameters.core.stiffness << 214.1, 214.2, 214.3, 21.4, 21.5, 21.6;
  parameters.core.selected_axes << 1.0, 1.0, 1.0, 1.0, 1.0, 1.0;
  parameters.core.joint_damping = 5.0;
  parameters.wrench.filter_coefficient = 0.5;
  parameters.limits.position_offset_enabled = false;
  parameters.limits.velocity_offset_enabled = false;
  parameters.limits.acceleration_offset_enabled = false;
  return parameters;
}

bool build_trajectory(
  JtacCore & core, const std::vector<double> & start,
  moon_jtac_controller::PreparedTrajectory & prepared,
  moon_jtac_controller::TrajectoryRequest & request)
{
  const size_t joint_count = core.joint_names_.size();
  request = moon_jtac_controller::TrajectoryRequest{};
  request.joint_names = core.joint_names_;
  moon_jtac_controller::TrajectoryPoint first;
  first.time_from_start = moon_jtac_controller::TrajectoryTime{};
  first.positions = start;
  first.velocities.assign(joint_count, 0.0);
  first.positions_provided = true;
  first.velocities_provided = true;
  moon_jtac_controller::TrajectoryPoint last = first;
  for (double & position : last.positions)
  {
    position += 0.4;
  }
  moon_jtac_controller::make_trajectory_time_from_nanoseconds(
    2'000'000'000, moon_jtac_controller::TrajectoryTimeKind::Duration,
    last.time_from_start);
  request.points = {first, last};
  moon_jtac_controller::TrajectoryValidationError error;
  if (!core.validator_.validate(
        request, core.joint_names_, core.limits_, prepared, error))
  {
    std::cerr << "trajectory validation failed: " << error.field << ": "
              << error.reason << std::endl;
    return false;
  }
  return true;
}

ScenarioResult run_scenario(bool stop_configured, int cancel_cycle)
{
  const size_t joint_count = 6;
  const double dt = 0.01;
  DemoKinematics kinematics;
  JtacCore core;
  core.set_admittance_input(
    std::make_unique<moon_jtac_controller::AdmittanceRuntimeAdapter>(
      make_admittance_parameters(), kinematics, "ft_link"));
  const auto configuration = make_configuration(joint_count, stop_configured);
  if (!core.configure(configuration).ok())
  {
    std::cerr << "core configure failed" << std::endl;
    return {};
  }

  std::vector<double> start = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
  moon_jtac_controller::JointFeedbackSample feedback;
  feedback.positions = start;
  feedback.velocities.assign(joint_count, 0.0);
  feedback.positions_available = true;
  feedback.velocities_available = true;
  feedback.positions_finite = true;
  feedback.velocities_finite = true;
  feedback.has_receive_time = true;
  feedback.receive_time_ns = 0;
  feedback.freshness = moon_jtac_controller::FreshnessEvidence::Hardware;
  if (!core.activate(feedback).ok())
  {
    std::cerr << "core activate failed" << std::endl;
    return {};
  }

  moon_jtac_controller::PreparedTrajectory prepared;
  moon_jtac_controller::TrajectoryRequest request;
  if (!build_trajectory(core, start, prepared, request))
  {
    return {};
  }

  moon_jtac_controller::GoalContext context;
  context.goal_id = 1;
  context.execution_generation = 1;
  context.trajectory_slot = 1;
  context.phase = GoalPhase::Pending;
  context.prepared_execution_state = static_cast<int32_t>(
    admittance_controller::ExecutionState::Hold);
  context.start_position = start;
  context.start_velocity.assign(joint_count, 0.0);
  context.trajectory = prepared;
  core.capture_parameter_versions(context);
  moon_jtac_controller::TrajectoryValidationError tolerance_error;
  if (!moon_jtac_controller::build_tolerance_snapshot(
        request, core.joint_names_, core.tolerance_defaults_,
        core.continuous_joints_, context.tolerances, tolerance_error))
  {
    std::cerr << "tolerance snapshot failed" << std::endl;
    return {};
  }
  const size_t slot = core.goal_ledger_.admit(context);
  if (
    slot == moon_jtac_controller::GoalLedger::kInvalidSlot ||
    !core.goal_ledger_.publish_pending(slot, 1))
  {
    std::cerr << "goal admit/publish failed" << std::endl;
    return {};
  }

  moon_jtac_controller::PendingGoal pending{slot, 1, 1, 1};
  moon_jtac_controller::PendingCancel cancel{slot, 1, 1, 2};
  DemoInputSource input_source;
  DemoCommandSink sink;
  ScenarioResult result;
  bool pending_available = true;
  for (int cycle = 0; cycle < 2000; ++cycle)
  {
    moon_jtac_controller::CycleClock clock;
    clock.dt_seconds = dt;
    clock.cycle_index = static_cast<uint64_t>(cycle + 1);
    clock.scheduled_now_ns = static_cast<int64_t>(std::llround(cycle * dt * 1e9));
    clock.monotonic_receive_ns = clock.scheduled_now_ns;

    moon_jtac_controller::ExecutionTrace trace;
    CycleInput input;
    input.joint_feedback = &feedback;
    input.pending_goal = pending_available ? &pending : nullptr;
    input.pending_cancel = cycle == cancel_cycle ? &cancel : nullptr;
    input.input_source = &input_source;
    input.trace = &trace;
    if (cycle == cancel_cycle)
    {
      result.cancel_cycle = cycle;
      result.cancel_velocity = sink.last_velocities.empty() ?
        0.0 : sink.last_velocities.front();
    }
    const CycleStatus status = core.update(clock, input, sink);
    // 故障保持命令也可能被最终检查拒绝；这仍应按“停止未确认”结案并
    // 产生结果，不能把它当作程序错误提前退出。
    if (status != CycleStatus::Ok && status != CycleStatus::CommandWriteFailed)
    {
      std::cerr << "core update failed: " << static_cast<int>(status)
                << " trace_reason=" << trace.reason << std::endl;
      return result;
    }
    if (core.current_goal_slot_ != moon_jtac_controller::GoalLedger::kInvalidSlot)
    {
      pending_available = false;
    }
    if (!sink.last_positions.empty())
    {
      feedback.positions = sink.last_positions;
      feedback.velocities = sink.last_velocities;
    }
    if (
      core.state_machine_.state() ==
      admittance_controller::ExecutionState::Stopping)
    {
      ++result.stop_cycles;
    }
    if (core.has_pending_results())
    {
      moon_jtac_controller::GoalLedger::ResultReceipt receipt;
      if (!core.goal_ledger_.take_ready(receipt))
      {
        break;
      }
      const auto * finished = core.goal_ledger_.context(receipt.slot);
      if (finished == nullptr)
      {
        break;
      }
      result.outcome = finished->outcome;
      result.reason = finished->original_reason;
      result.stop_failure = finished->stop_failure_reason;
      core.goal_ledger_.acknowledge_result(receipt);
      result.ok = true;
      break;
    }
  }
  return result;
}
}  // namespace

int main()
{
  bool ok = true;
  const auto normal = run_scenario(true, -1);
  std::cout << "normal outcome=" << static_cast<int>(normal.outcome)
            << " reason=" << static_cast<int>(normal.reason)
            << " sink_ok=" << normal.ok << std::endl;
  ok = ok && normal.ok && normal.outcome == GoalOutcome::Succeeded;

  const auto cancel = run_scenario(true, 30);
  std::cout << "cancel outcome=" << static_cast<int>(cancel.outcome)
            << " reason=" << static_cast<int>(cancel.reason)
            << " stop_cycles=" << cancel.stop_cycles
            << " cancel_velocity=" << cancel.cancel_velocity
            << " sink_ok=" << cancel.ok << std::endl;
  ok = ok && cancel.ok && cancel.outcome == GoalOutcome::Cancelled &&
    cancel.reason == StopReason::Cancel && cancel.stop_cycles > 1 &&
    std::abs(cancel.cancel_velocity) > 1e-4;

  const auto fault = run_scenario(false, 30);
  std::cout << "fault outcome=" << static_cast<int>(fault.outcome)
            << " reason=" << static_cast<int>(fault.reason)
            << " stop_failure=" << static_cast<int>(fault.stop_failure)
            << " sink_ok=" << fault.ok << std::endl;
  ok = ok && fault.ok && fault.outcome == GoalOutcome::Aborted &&
    fault.stop_failure != StopReason::None;

  if (!ok)
  {
    std::cerr << "pure JTAC demo failed" << std::endl;
    return 1;
  }
  std::cout << "pure JTAC demo passed" << std::endl;
  return 0;
}
