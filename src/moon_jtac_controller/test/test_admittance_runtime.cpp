// Copyright (c) 2026, MoonDynamics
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

// 纯 AdmittanceRuntime 测试：不初始化 ROS、不加载插件。
// 多周期对照使用独立的 AdmittanceCore/WrenchProcessor 实例与显式变换，
// 冻结公式本身由 test_admittance_equivalence 对照基线验证。

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <new>
#include <string>
#include <vector>

#include "admittance_controller/admittance_runtime.hpp"

namespace
{
// 仅用于限定区间的动态分配计数：运动学契约与 prepare() 的失败分支
// 不得在实时路径构造字符串或分配缓冲。
thread_local bool g_runtime_count_allocations = false;
thread_local size_t g_runtime_allocation_count = 0;
}  // namespace

void * operator new(std::size_t size)
{
  if (g_runtime_count_allocations)
  {
    ++g_runtime_allocation_count;
  }
  if (void * pointer = std::malloc(size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void * operator new[](std::size_t size)
{
  return ::operator new(size);
}

void operator delete(void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete[](void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete(void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

void operator delete[](void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

namespace admittance_controller
{
namespace test
{
namespace
{
constexpr double kTolerance = 1e-12;

Eigen::Isometry3d expected_frame_transform(
  KinematicsFrameId frame, const Eigen::VectorXd & q)
{
  const auto value = [&q](Eigen::Index index) {
      return index < q.size() ? q[index] : 0.0;
    };
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  switch (frame)
  {
    case KinematicsFrameId::Ft:
      transform.translation() = Eigen::Vector3d(
        0.10 + 0.01 * value(0), 0.20, 0.30);
      transform.linear() =
        Eigen::AngleAxisd(0.20 + 0.05 * value(0), Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
      break;
    case KinematicsFrameId::Tip:
      transform.translation() = Eigen::Vector3d(
        0.12 + 0.02 * value(0), 0.21, 0.32);
      transform.linear() =
        Eigen::AngleAxisd(0.10 + 0.03 * value(1), Eigen::Vector3d::UnitY())
          .toRotationMatrix();
      break;
    case KinematicsFrameId::Control:
      transform.linear() =
        Eigen::AngleAxisd(0.30 + 0.02 * value(2), Eigen::Vector3d::UnitX())
          .toRotationMatrix();
      break;
    case KinematicsFrameId::Cog:
      transform.translation() = Eigen::Vector3d(0.05, 0.02, 0.01);
      transform.linear() =
        Eigen::AngleAxisd(-0.10 + 0.03 * value(3), Eigen::Vector3d::UnitY())
          .toRotationMatrix();
      break;
    case KinematicsFrameId::WorldBase:
      transform.translation() = Eigen::Vector3d(0.0, 0.0, 0.50);
      transform.linear() =
        Eigen::AngleAxisd(0.40, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      break;
  }
  return transform;
}

class DeterministicKinematicsModel : public KinematicsModel
{
public:
  DeterministicKinematicsModel()
  {
    frames_.ft = "ft";
    frames_.tip = "tip";
    frames_.control = "control";
    frames_.cog = "cog";
    frames_.world_base = "world";
  }

  bool ready() const override { return ready_; }
  const KinematicsFrameSet & frames() const override { return frames_; }
  const KinematicsModelIdentity & identity() const override { return identity_; }

  bool calculate_frame(
    KinematicsFrameId frame, const Eigen::VectorXd & joint_positions,
    Eigen::Isometry3d & transform) override
  {
    if (!ready_ || fail_frame)
    {
      return false;
    }
    transform = expected_frame_transform(frame, joint_positions);
    if (invalid_transform)
    {
      // 数值有限但旋转非正交：用于区分 FrameFailure 与 InvalidTransform。
      transform.linear() = Eigen::Matrix3d::Zero();
    }
    return true;
  }

  bool cartesian_to_joint(
    const Eigen::VectorXd & joint_positions, const Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) override
  {
    if (!ready_ || fail_cartesian_to_joint)
    {
      return false;
    }
    if (joint_positions.size() < 6)
    {
      return false;
    }
    joint_deltas.setZero(joint_positions.size());
    joint_deltas.head<6>() = 0.7 * cartesian_deltas;
    return true;
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd & joint_positions, const Eigen::VectorXd & joint_deltas,
    Vector6d & cartesian_deltas) override
  {
    if (!ready_ || fail_joint_to_cartesian)
    {
      return false;
    }
    if (joint_positions.size() < 6 || joint_deltas.size() != joint_positions.size())
    {
      return false;
    }
    cartesian_deltas = (1.0 / 0.7) * joint_deltas.head<6>();
    return true;
  }

  bool ready_ = true;
  bool fail_frame = false;
  bool invalid_transform = false;
  bool fail_cartesian_to_joint = false;
  bool fail_joint_to_cartesian = false;

private:
  KinematicsFrameSet frames_;
  KinematicsModelIdentity identity_;
};

AdmittanceRuntimeParameters make_parameters(size_t num_joints)
{
  (void)num_joints;
  AdmittanceRuntimeParameters parameters;
  parameters.core.mass_inv << 0.2, 0.16, 0.14, 1.2, 1.1, 1.0;
  parameters.core.damping << 11.0, 13.2, 15.4, 1.6, 1.8, 2.0;
  parameters.core.stiffness << 214.1, 214.2, 214.3, 21.4, 21.5, 21.6;
  parameters.core.selected_axes << 1.0, 1.0, 1.0, 1.0, 1.0, 1.0;
  parameters.core.joint_damping = 5.0;

  parameters.wrench.end_effector_weight << 0.3, -0.2, -23.0;
  parameters.wrench.cog_pos << 0.1, 0.0, 0.05;
  parameters.wrench.filter_coefficient = 0.05;

  parameters.limits.max_position_offset_array.clear();
  parameters.limits.max_position_offset = 0.0;
  parameters.limits.max_velocity_offset_array.clear();
  parameters.limits.max_velocity_offset = 0.0;
  parameters.limits.max_acceleration_offset_array.clear();
  parameters.limits.max_acceleration_offset = 0.0;
  parameters.limits.position_offset_enabled = true;
  parameters.limits.velocity_offset_enabled = true;
  parameters.limits.acceleration_offset_enabled = true;

  parameters.min_control_period = 0.0;
  parameters.max_control_period = 0.0;
  return parameters;
}

void configure_runtime(
  AdmittanceRuntime & runtime, size_t num_joints,
  const AdmittanceRuntimeParameters & parameters)
{
  runtime.reset(num_joints);
  runtime.update_parameters(parameters, false);
}

AdmittanceRuntimeInput make_input(
  size_t num_joints, int cycle, Wrench6d measured)
{
  AdmittanceRuntimeInput input;
  const auto n = static_cast<Eigen::Index>(num_joints);
  input.current_joint_positions = Eigen::VectorXd::Zero(n);
  input.reference_joint_positions = Eigen::VectorXd::Zero(n);
  input.reference_joint_velocities = Eigen::VectorXd::Zero(n);
  input.reference_joint_accelerations = Eigen::VectorXd::Zero(n);
  for (Eigen::Index i = 0; i < n; ++i)
  {
    const double index = static_cast<double>(i);
    input.current_joint_positions[i] =
      0.01 * std::sin(0.03 * cycle + 0.2 * index);
    input.reference_joint_positions[i] =
      0.02 * std::sin(0.02 * cycle + 0.1 * index);
    input.reference_joint_velocities[i] =
      0.001 * std::cos(0.02 * cycle + 0.1 * index);
    input.reference_joint_accelerations[i] =
      -0.0001 * std::sin(0.02 * cycle + 0.1 * index);
  }
  input.measured_wrench = measured;
  return input;
}

struct ExpectedState
{
  WrenchProcessor wrench;
  AdmittanceMemory previous;
  AdmittanceOutput output;
  AdmittanceMemory next;
  AdmittanceOutput output_candidate;
  AdmittanceWorkspace workspace;
};

void configure_expected(
  ExpectedState & expected, size_t num_joints,
  const AdmittanceRuntimeParameters & parameters)
{
  expected.wrench.reset();
  expected.wrench.set_parameters(parameters.wrench);
  expected.previous.reset(num_joints);
  expected.next.reset(num_joints);
  expected.output.reset(num_joints);
  expected.output_candidate.reset(num_joints);
  expected.workspace.reset(num_joints);
}

void expectVector(
  int cycle, const char * name, const Eigen::VectorXd & actual,
  const Eigen::VectorXd & expected)
{
  ASSERT_EQ(actual.size(), expected.size()) << "cycle=" << cycle << " " << name;
  for (Eigen::Index i = 0; i < actual.size(); ++i)
  {
    ASSERT_TRUE(std::isfinite(actual[i]) && std::isfinite(expected[i]))
      << "cycle=" << cycle << " " << name << " component=" << i;
    ASSERT_LE(std::abs(actual[i] - expected[i]), kTolerance)
      << "cycle=" << cycle << " " << name << " component=" << i
      << " actual=" << actual[i] << " expected=" << expected[i];
  }
}

void expectWrench(
  int cycle, const char * name, const Vector6d & actual,
  const Vector6d & expected)
{
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    ASSERT_LE(std::abs(actual[i] - expected[i]), kTolerance)
      << "cycle=" << cycle << " " << name << " component=" << i;
  }
}

void expectTransform(
  int cycle, const char * name, const Eigen::Isometry3d & actual,
  const Eigen::Isometry3d & expected)
{
  ASSERT_TRUE(actual.matrix().isApprox(expected.matrix(), kTolerance))
    << "cycle=" << cycle << " " << name;
}

void run_multicycle_comparison(size_t num_joints)
{
  AdmittanceRuntime runtime;
  AdmittanceRuntimeParameters parameters = make_parameters(num_joints);
  configure_runtime(runtime, num_joints, parameters);

  ExpectedState expected;
  configure_expected(expected, num_joints, parameters);
  DeterministicKinematicsModel kinematics;

  const double dt = 0.01;
  Wrench6d measured = Wrench6d::Zero();
  for (int cycle = 1; cycle <= 800; ++cycle)
  {
    if (cycle == 200)
    {
      measured << 3.0, -1.0, 2.0, 0.2, -0.3, 0.1;
    }
    else if (cycle >= 350 && cycle < 500)
    {
      measured << 5.0, 1.0, -2.0, 0.0, 0.4, 0.0;
    }
    else if (cycle >= 500)
    {
      measured << 2.0 * std::sin(0.05 * cycle), 1.0, 0.5, 0.1, 0.0, 0.2;
    }

    if (cycle == 300)
    {
      parameters.core.mass_inv << 0.18, 0.15, 0.13, 1.3, 1.2, 1.1;
      parameters.core.damping << 12.0, 14.0, 16.0, 1.5, 1.7, 1.9;
      parameters.core.stiffness << 300.0, 280.0, 260.0, 30.0, 28.0, 26.0;
      parameters.core.joint_damping = 3.0;
      expected.wrench.set_parameters(parameters.wrench);
      const auto resolution = runtime.update_parameters(parameters, true);
      ASSERT_TRUE(resolution.valid);
    }

    const AdmittanceRuntimeInput input =
      make_input(num_joints, cycle, measured);

    // 独立计算期望变换。
    KinematicsTransforms transforms;
    ASSERT_TRUE(kinematics.calculate_frame(
      KinematicsFrameId::WorldBase, input.current_joint_positions,
      transforms.world_base));
    ASSERT_TRUE(kinematics.calculate_frame(
      KinematicsFrameId::Ft, input.reference_joint_positions,
      transforms.ref_base_ft));
    ASSERT_TRUE(kinematics.calculate_frame(
      KinematicsFrameId::Ft, input.current_joint_positions,
      transforms.base_ft));
    ASSERT_TRUE(kinematics.calculate_frame(
      KinematicsFrameId::Tip, input.current_joint_positions, transforms.base_tip));
    ASSERT_TRUE(kinematics.calculate_frame(
      KinematicsFrameId::Control, input.current_joint_positions,
      transforms.base_control));
    ASSERT_TRUE(kinematics.calculate_frame(
      KinematicsFrameId::Cog, input.current_joint_positions, transforms.base_cog));

    const Eigen::Matrix3d rot_world_sensor =
      transforms.world_base.rotation() * transforms.base_ft.rotation();
    const Eigen::Matrix3d rot_world_cog =
      transforms.world_base.rotation() * transforms.base_cog.rotation();
    ASSERT_TRUE(expected.wrench.process(
      input.measured_wrench, rot_world_sensor, rot_world_cog,
      transforms.world_base.rotation()));

    AdmittanceInput core_input;
    core_input.current_joint_positions = input.current_joint_positions;
    core_input.current_ft_transform = transforms.base_ft;
    core_input.reference_ft_transform = transforms.ref_base_ft;
    core_input.wrench_base = expected.wrench.wrench_base();
    core_input.rot_base_control = transforms.base_control.rotation();

    ASSERT_EQ(
      AdmittanceCore::step(
        parameters.core, core_input, expected.previous, kinematics, dt,
        expected.next, expected.output_candidate, expected.workspace),
      CoreStatus::Ok)
      << "cycle=" << cycle;

    AdmittanceCommandCandidate expected_command(
      num_joints);
    for (std::size_t i = 0; i < num_joints; ++i)
    {
      const auto idx = static_cast<Eigen::Index>(i);
      expected_command.positions[idx] =
        input.reference_joint_positions[idx] + expected.next.joint_position_offset[idx];
      expected_command.velocities[idx] =
        input.reference_joint_velocities[idx] + expected.next.joint_velocity_offset[idx];
      expected_command.accelerations[idx] =
        input.reference_joint_accelerations[idx] +
        expected.output_candidate.joint_acceleration_offset[idx];
    }

    ASSERT_EQ(runtime.prepare(input, dt, kinematics), StopReason::None)
      << "cycle=" << cycle;
    ASSERT_TRUE(runtime.candidate_ready());

    expectTransform(cycle, "world_base", runtime.transforms().world_base,
                    transforms.world_base);
    expectTransform(cycle, "ref_base_ft", runtime.transforms().ref_base_ft,
                    transforms.ref_base_ft);
    expectTransform(cycle, "base_ft", runtime.transforms().base_ft,
                    transforms.base_ft);
    expectTransform(cycle, "base_tip", runtime.transforms().base_tip,
                    transforms.base_tip);
    expectTransform(cycle, "base_control", runtime.transforms().base_control,
                    transforms.base_control);
    expectTransform(cycle, "base_cog", runtime.transforms().base_cog,
                    transforms.base_cog);

    expectWrench(cycle, "wrench_world", runtime.wrench_output().world_filtered,
                 expected.wrench.wrench_world());
    expectWrench(cycle, "wrench_world_raw", runtime.wrench_output().world_raw,
                 expected.wrench.wrench_world_raw());
    expectWrench(cycle, "wrench_base", runtime.wrench_output().base_filtered,
                 expected.wrench.wrench_base());
    expectWrench(cycle, "wrench_base_raw", runtime.wrench_output().base_raw,
                 expected.wrench.wrench_base_raw());

    expectVector(cycle, "candidate_position",
                 runtime.candidate_memory().joint_position_offset,
                 expected.next.joint_position_offset);
    expectVector(cycle, "candidate_velocity",
                 runtime.candidate_memory().joint_velocity_offset,
                 expected.next.joint_velocity_offset);
    expectVector(cycle, "candidate_acceleration",
                 runtime.candidate_output().joint_acceleration_offset,
                 expected.output_candidate.joint_acceleration_offset);
    expectVector(cycle, "candidate_command_position",
                 runtime.candidate_command().positions, expected_command.positions);
    expectVector(cycle, "candidate_command_velocity",
                 runtime.candidate_command().velocities, expected_command.velocities);
    expectVector(cycle, "candidate_command_acceleration",
                 runtime.candidate_command().accelerations,
                 expected_command.accelerations);

    ASSERT_TRUE(runtime.commit_candidate()) << "cycle=" << cycle;
    expected.previous = expected.next;
    expected.output = expected.output_candidate;

    expectVector(cycle, "committed_position",
                 runtime.committed_memory().joint_position_offset,
                 expected.previous.joint_position_offset);
    expectVector(cycle, "committed_velocity",
                 runtime.committed_memory().joint_velocity_offset,
                 expected.previous.joint_velocity_offset);
    expectVector(cycle, "committed_acceleration",
                 runtime.committed_output().joint_acceleration_offset,
                 expected.output.joint_acceleration_offset);
  }
}

}  // namespace

TEST(AdmittanceRuntimeTest, six_joint_multicycle_matches_component_pipeline)
{
  run_multicycle_comparison(6);
}

TEST(AdmittanceRuntimeTest, seven_joint_multicycle_matches_component_pipeline)
{
  run_multicycle_comparison(7);
}

TEST(AdmittanceRuntimeTest, transform_failure_does_not_advance_filter_or_integration)
{
  const size_t num_joints = 6;
  AdmittanceRuntime runtime;
  const AdmittanceRuntimeParameters parameters = make_parameters(num_joints);
  configure_runtime(runtime, num_joints, parameters);
  DeterministicKinematicsModel kinematics;

  Wrench6d measured;
  measured << 3.0, -1.0, 2.0, 0.2, -0.3, 0.1;
  ASSERT_EQ(
    runtime.prepare(make_input(num_joints, 1, measured), 0.01, kinematics),
    StopReason::None);
  ASSERT_TRUE(runtime.commit_candidate());
  const Wrench6d filtered_before = runtime.wrench_output().world_filtered;
  const AdmittanceMemory committed_before = runtime.committed_memory();
  const uint64_t filter_cycle_before = runtime.filter_success_cycle();
  const uint64_t integration_cycle_before = runtime.integration_commit_cycle();

  kinematics.fail_frame = true;
  const StopReason reason =
    runtime.prepare(make_input(num_joints, 2, measured), 0.01, kinematics);
  EXPECT_EQ(reason, StopReason::KinematicsFailure);
  EXPECT_FALSE(runtime.candidate_valid());
  EXPECT_FALSE(runtime.candidate_ready());
  EXPECT_EQ(runtime.filter_success_cycle(), filter_cycle_before);
  EXPECT_EQ(runtime.integration_commit_cycle(), integration_cycle_before);
  expectWrench(2, "filter_memory_unchanged", runtime.wrench_output().world_filtered,
               filtered_before);
  expectVector(2, "committed_position_unchanged",
               runtime.committed_memory().joint_position_offset,
               committed_before.joint_position_offset);
  expectVector(2, "committed_velocity_unchanged",
               runtime.committed_memory().joint_velocity_offset,
               committed_before.joint_velocity_offset);
}

TEST(AdmittanceRuntimeTest, core_failure_keeps_filter_but_not_integration)
{
  const size_t num_joints = 6;
  AdmittanceRuntime runtime;
  const AdmittanceRuntimeParameters parameters = make_parameters(num_joints);
  configure_runtime(runtime, num_joints, parameters);
  DeterministicKinematicsModel kinematics;

  Wrench6d measured;
  measured << 4.0, 0.5, -1.0, 0.1, 0.2, -0.1;
  ASSERT_EQ(
    runtime.prepare(make_input(num_joints, 1, measured), 0.01, kinematics),
    StopReason::None);
  ASSERT_TRUE(runtime.commit_candidate());
  const AdmittanceMemory committed_before = runtime.committed_memory();
  const uint64_t integration_cycle_before = runtime.integration_commit_cycle();

  kinematics.fail_cartesian_to_joint = true;
  const StopReason reason =
    runtime.prepare(make_input(num_joints, 2, measured), 0.01, kinematics);
  EXPECT_EQ(reason, StopReason::KinematicsFailure);
  EXPECT_FALSE(runtime.candidate_valid());
  EXPECT_EQ(runtime.filter_success_cycle(), runtime.current_cycle());
  EXPECT_EQ(runtime.integration_commit_cycle(), integration_cycle_before);
  expectVector(2, "committed_position_unchanged",
               runtime.committed_memory().joint_position_offset,
               committed_before.joint_position_offset);
  expectVector(2, "committed_velocity_unchanged",
               runtime.committed_memory().joint_velocity_offset,
               committed_before.joint_velocity_offset);
}

TEST(AdmittanceRuntimeTest, command_rejection_discards_integration_candidate)
{
  const size_t num_joints = 6;
  AdmittanceRuntime runtime;
  AdmittanceRuntimeParameters parameters = make_parameters(num_joints);
  configure_runtime(runtime, num_joints, parameters);
  DeterministicKinematicsModel kinematics;

  Wrench6d measured;
  measured << 6.0, 1.0, -2.0, 0.2, -0.1, 0.3;
  ASSERT_EQ(
    runtime.prepare(make_input(num_joints, 1, measured), 0.01, kinematics),
    StopReason::None);
  ASSERT_TRUE(runtime.commit_candidate());
  const AdmittanceMemory committed_before = runtime.committed_memory();
  const uint64_t integration_cycle_before = runtime.integration_commit_cycle();

  // 位置修正限值极小：候选在限值检查阶段被拒绝。
  parameters.limits.max_position_offset_array.assign(num_joints, 1e-9);
  const auto resolution = runtime.update_parameters(parameters, true);
  ASSERT_TRUE(resolution.valid);

  const StopReason reason =
    runtime.prepare(make_input(num_joints, 2, measured), 0.01, kinematics);
  EXPECT_EQ(reason, StopReason::AdmittanceLimit);
  const auto & fault = runtime.last_fault_detail();
  EXPECT_EQ(fault.reason, StopReason::AdmittanceLimit);
  EXPECT_EQ(fault.status, CheckStatus::ConstraintViolation);
  EXPECT_EQ(fault.constraint, ConstraintType::OffsetPosition);
  EXPECT_DOUBLE_EQ(fault.limit, 1e-9);
  EXPECT_FALSE(runtime.candidate_valid());
  EXPECT_EQ(runtime.filter_success_cycle(), runtime.current_cycle());
  EXPECT_EQ(runtime.integration_commit_cycle(), integration_cycle_before);
  expectVector(2, "committed_position_unchanged",
               runtime.committed_memory().joint_position_offset,
               committed_before.joint_position_offset);
  expectVector(2, "committed_velocity_unchanged",
               runtime.committed_memory().joint_velocity_offset,
               committed_before.joint_velocity_offset);

  // 关闭位置修正检查后，同一超限候选不再被拒绝；开关必须真正生效。
  parameters.limits.position_offset_enabled = false;
  ASSERT_TRUE(runtime.update_parameters(parameters, true).valid);
  EXPECT_EQ(
    runtime.prepare(make_input(num_joints, 3, measured), 0.01, kinematics),
    StopReason::None);
  EXPECT_TRUE(runtime.candidate_ready());
}

TEST(AdmittanceRuntimeTest, candidate_lifecycle_rejects_stale_duplicate_version_and_reset)
{
  const size_t num_joints = 6;
  AdmittanceRuntime runtime;
  AdmittanceRuntimeParameters parameters = make_parameters(num_joints);
  configure_runtime(runtime, num_joints, parameters);
  DeterministicKinematicsModel kinematics;

  Wrench6d measured;
  measured << 2.0, -1.0, 0.5, 0.1, 0.0, 0.2;

  // 重复提交：第一次成功，第二次没有候选。
  ASSERT_EQ(
    runtime.prepare(make_input(num_joints, 1, measured), 0.01, kinematics),
    StopReason::None);
  ASSERT_TRUE(runtime.commit_candidate());
  EXPECT_FALSE(runtime.commit_candidate());

  // 丢弃候选后不得提交。
  ASSERT_EQ(
    runtime.prepare(make_input(num_joints, 2, measured), 0.01, kinematics),
    StopReason::None);
  runtime.discard_candidate();
  EXPECT_FALSE(runtime.commit_candidate());

  // 跨参数版本提交被拒绝，且正式状态不变。
  ASSERT_EQ(
    runtime.prepare(make_input(num_joints, 3, measured), 0.01, kinematics),
    StopReason::None);
  const AdmittanceMemory committed_before = runtime.committed_memory();
  parameters.core.joint_damping = 2.5;
  ASSERT_TRUE(runtime.update_parameters(parameters, true).valid);
  EXPECT_FALSE(runtime.candidate_valid());
  EXPECT_FALSE(runtime.commit_candidate());
  expectVector(3, "version_reject_position",
               runtime.committed_memory().joint_position_offset,
               committed_before.joint_position_offset);

  // 上一周期候选不能跨周期提交。
  ASSERT_EQ(
    runtime.prepare(make_input(num_joints, 4, measured), 0.01, kinematics),
    StopReason::None);
  ASSERT_EQ(
    runtime.prepare(make_input(num_joints, 5, measured), 0.01, kinematics),
    StopReason::None);
  EXPECT_TRUE(runtime.commit_candidate());

  // reset_for_hold 清除候选与正式积分，不允许提交旧候选。
  std::vector<double> hold(num_joints, 0.0);
  ASSERT_TRUE(runtime.reset_for_hold(hold));
  EXPECT_FALSE(runtime.candidate_valid());
  EXPECT_FALSE(runtime.commit_candidate());
  for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(num_joints); ++i)
  {
    EXPECT_DOUBLE_EQ(runtime.committed_memory().joint_position_offset[i], 0.0);
    EXPECT_DOUBLE_EQ(runtime.committed_memory().joint_velocity_offset[i], 0.0);
  }
}

TEST(AdmittanceRuntimeTest, limit_resolution_priority_enable_and_scalar_fallback)
{
  AdmittanceLimitInput input;
  input.max_position_offset_array = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  input.max_position_offset = 9.0;
  input.max_velocity_offset_array = {};
  input.max_velocity_offset = 0.25;
  input.max_acceleration_offset_array = {};
  input.max_acceleration_offset = 0.0;
  input.acceleration_offset_enabled = false;

  AdmittanceLimitSnapshot snapshot;
  AdmittanceLimitResolution resolution;
  ASSERT_TRUE(resolve_admittance_limits(input, 6, snapshot, resolution));
  EXPECT_EQ(
    snapshot.max_position_offset,
    (std::vector<double>{0.1, 0.2, 0.3, 0.4, 0.5, 0.6}));
  EXPECT_EQ(
    snapshot.max_velocity_offset,
    (std::vector<double>{0.25, 0.25, 0.25, 0.25, 0.25, 0.25}));
  EXPECT_EQ(
    snapshot.max_acceleration_offset,
    (std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}));
  EXPECT_TRUE(snapshot.position_offset_enabled);
  EXPECT_TRUE(snapshot.velocity_offset_enabled);
  EXPECT_FALSE(snapshot.acceleration_offset_enabled);

  // 数组长度不匹配：整份拒绝，记录原参数名。
  input.max_velocity_offset_array = {0.1, 0.2};
  EXPECT_FALSE(resolve_admittance_limits(input, 6, snapshot, resolution));
  EXPECT_TRUE(resolution.size_mismatch);
  EXPECT_EQ(resolution.field, "admittance.max_joint_velocity_offset_array");

  // 非有限/非正数组项同样整份拒绝。
  input.max_velocity_offset_array = {0.1, 0.2, 0.0, 0.4, 0.5, 0.6};
  EXPECT_FALSE(resolve_admittance_limits(input, 6, snapshot, resolution));
  EXPECT_FALSE(resolution.size_mismatch);
  EXPECT_EQ(resolution.index, 2u);
  EXPECT_DOUBLE_EQ(resolution.value, 0.0);

  // 无效限值进入运行层后，本周期按输入错误拒绝，不能继续使用旧快照。
  AdmittanceRuntime runtime;
  const AdmittanceRuntimeParameters parameters = make_parameters(6);
  configure_runtime(runtime, 6, parameters);
  DeterministicKinematicsModel kinematics;
  AdmittanceRuntimeParameters invalid = parameters;
  invalid.limits.max_velocity_offset_array = {0.1, 0.2};
  const auto update = runtime.update_parameters(invalid, true);
  EXPECT_FALSE(update.valid);
  EXPECT_FALSE(runtime.limit_parameters_valid());
  const StopReason reason =
    runtime.prepare(make_input(6, 1, Wrench6d::Zero()), 0.01, kinematics);
  EXPECT_EQ(reason, StopReason::InvalidInput);
  EXPECT_FALSE(runtime.commit_candidate());
}

TEST(AdmittanceRuntimeTest, correction_limit_rule_rejects_zero_and_keeps_old_snapshot)
{
  AdmittanceLimitInput input;
  input.max_position_offset_array = {0.1, 0.2};
  input.max_velocity_offset_array = {0.3, 0.4};
  input.max_acceleration_offset_array = {0.5, 0.6};
  AdmittanceLimitSnapshot snapshot;
  AdmittanceLimitResolution resolution;
  ASSERT_TRUE(resolve_admittance_limits(input, 2, snapshot, resolution));
  EXPECT_EQ(snapshot.max_position_offset, (std::vector<double>{0.1, 0.2}));
  EXPECT_EQ(snapshot.max_velocity_offset, (std::vector<double>{0.3, 0.4}));
  EXPECT_EQ(snapshot.max_acceleration_offset, (std::vector<double>{0.5, 0.6}));

  // 非空数组每项必须有限且严格大于零；数组长度必须等于关节数。
  for (const std::vector<double> & values : {
      std::vector<double>{0.1, 0.0},
      std::vector<double>{0.1, -0.1},
      std::vector<double>{0.1, std::numeric_limits<double>::quiet_NaN()},
      std::vector<double>{0.1, std::numeric_limits<double>::infinity()},
      std::vector<double>{0.1}})
  {
    AdmittanceLimitInput candidate = input;
    candidate.max_position_offset_array = values;
    AdmittanceLimitSnapshot unchanged = snapshot;
    EXPECT_FALSE(resolve_admittance_limits(candidate, 2, unchanged, resolution));
    EXPECT_EQ(unchanged.max_position_offset, snapshot.max_position_offset);
    EXPECT_EQ(unchanged.max_velocity_offset, snapshot.max_velocity_offset);
    EXPECT_EQ(unchanged.max_acceleration_offset, snapshot.max_acceleration_offset);
  }
  // 关闭保护不改变合法性。
  {
    AdmittanceLimitInput candidate = input;
    candidate.position_offset_enabled = false;
    candidate.max_position_offset_array = {0.1, 0.0};
    AdmittanceLimitSnapshot unchanged = snapshot;
    EXPECT_FALSE(resolve_admittance_limits(candidate, 2, unchanged, resolution));
  }
  // 空数组：正标量展开，零标量表示不施加数值限制，负标量统一拒绝。
  {
    AdmittanceLimitInput candidate;
    candidate.max_position_offset = 0.25;
    AdmittanceLimitSnapshot resolved;
    EXPECT_TRUE(resolve_admittance_limits(candidate, 2, resolved, resolution));
    EXPECT_EQ(resolved.max_position_offset, (std::vector<double>{0.25, 0.25}));
    EXPECT_EQ(resolved.max_velocity_offset, (std::vector<double>{0.0, 0.0}));
  }
  {
    AdmittanceLimitInput candidate;
    candidate.max_position_offset = -0.1;
    AdmittanceLimitSnapshot unchanged = snapshot;
    EXPECT_FALSE(resolve_admittance_limits(candidate, 2, unchanged, resolution));
    EXPECT_EQ(unchanged.max_position_offset, snapshot.max_position_offset);
  }

  // 运行层：非法更新不覆盖上一份有效快照。
  AdmittanceRuntime runtime;
  AdmittanceRuntimeParameters parameters = make_parameters(2);
  parameters.limits = input;
  configure_runtime(runtime, 2, parameters);
  const auto expected_position = runtime.limit_snapshot().max_position_offset;
  const auto expected_velocity = runtime.limit_snapshot().max_velocity_offset;
  const auto expected_acceleration =
    runtime.limit_snapshot().max_acceleration_offset;
  ASSERT_TRUE(runtime.limit_parameters_valid());

  AdmittanceRuntimeParameters invalid = parameters;
  invalid.limits.max_velocity_offset_array = {0.3, 0.0};
  const auto update = runtime.update_parameters(invalid, true);
  EXPECT_FALSE(update.valid);
  EXPECT_FALSE(runtime.limit_parameters_valid());
  EXPECT_EQ(runtime.limit_snapshot().max_position_offset, expected_position);
  EXPECT_EQ(runtime.limit_snapshot().max_velocity_offset, expected_velocity);
  EXPECT_EQ(
    runtime.limit_snapshot().max_acceleration_offset, expected_acceleration);

  AdmittanceRuntimeParameters negative = parameters;
  negative.limits.max_position_offset_array.clear();
  negative.limits.max_position_offset = -0.1;
  EXPECT_FALSE(runtime.update_parameters(negative, true).valid);
  EXPECT_EQ(runtime.limit_snapshot().max_position_offset, expected_position);
  EXPECT_EQ(runtime.limit_snapshot().max_velocity_offset, expected_velocity);
}

TEST(AdmittanceRuntimeTest, reset_for_hold_zeroes_only_runtime_state)
{
  AdmittanceRuntime runtime;
  AdmittanceRuntimeParameters parameters = make_parameters(6);
  parameters.wrench.end_effector_weight.setZero();
  parameters.wrench.cog_pos.setZero();
  parameters.wrench.filter_coefficient = 1.0;
  configure_runtime(runtime, 6, parameters);
  DeterministicKinematicsModel kinematics;

  Wrench6d measured;
  measured << 4.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  for (int cycle = 1; cycle <= 50; ++cycle)
  {
    ASSERT_EQ(
      runtime.prepare(make_input(6, cycle, measured), 0.01, kinematics),
      StopReason::None);
    ASSERT_TRUE(runtime.commit_candidate());
  }
  ASSERT_GT(runtime.committed_memory().joint_position_offset.norm(), 1e-6);
  const uint64_t version_before = runtime.parameter_version();
  const uint64_t cycle_before = runtime.current_cycle();

  std::vector<double> hold = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  ASSERT_TRUE(runtime.reset_for_hold(hold));
  EXPECT_EQ(runtime.parameter_version(), version_before);
  EXPECT_EQ(runtime.current_cycle(), cycle_before);
  EXPECT_DOUBLE_EQ(runtime.committed_memory().joint_position_offset.norm(), 0.0);
  EXPECT_DOUBLE_EQ(runtime.committed_memory().joint_velocity_offset.norm(), 0.0);
  EXPECT_DOUBLE_EQ(runtime.committed_memory().admittance_velocity.norm(), 0.0);
  EXPECT_DOUBLE_EQ(runtime.wrench_output().world_filtered.norm(), 0.0);
  for (size_t i = 0; i < hold.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(runtime.hold_reference()[static_cast<Eigen::Index>(i)], hold[i]);
  }

  AdmittanceRuntimeInput input = make_input(6, 51, Wrench6d::Zero());
  for (size_t i = 0; i < hold.size(); ++i)
  {
    input.current_joint_positions[static_cast<Eigen::Index>(i)] = hold[i];
    input.reference_joint_positions[static_cast<Eigen::Index>(i)] = hold[i];
    input.reference_joint_velocities[static_cast<Eigen::Index>(i)] = 0.0;
    input.reference_joint_accelerations[static_cast<Eigen::Index>(i)] = 0.0;
  }
  ASSERT_EQ(runtime.prepare(input, 0.01, kinematics), StopReason::None);
  for (size_t i = 0; i < hold.size(); ++i)
  {
    EXPECT_NEAR(
      runtime.candidate_command().positions[static_cast<Eigen::Index>(i)],
      hold[i], 1e-12);
  }
}

TEST(AdmittanceRuntimeTest, instances_do_not_share_state)
{
  const AdmittanceRuntimeParameters parameters = make_parameters(6);
  AdmittanceRuntime runtime_a;
  AdmittanceRuntime runtime_b;
  configure_runtime(runtime_a, 6, parameters);
  configure_runtime(runtime_b, 6, parameters);
  DeterministicKinematicsModel kinematics;

  Wrench6d force_a;
  force_a << 5.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  Wrench6d force_b;
  force_b << 0.0, -3.0, 0.0, 0.0, 0.0, 0.0;
  for (int cycle = 1; cycle <= 100; ++cycle)
  {
    ASSERT_EQ(
      runtime_a.prepare(make_input(6, cycle, force_a), 0.01, kinematics),
      StopReason::None);
    ASSERT_EQ(
      runtime_b.prepare(make_input(6, cycle, force_b), 0.01, kinematics),
      StopReason::None);
    ASSERT_TRUE(runtime_a.commit_candidate());
    ASSERT_TRUE(runtime_b.commit_candidate());
  }
  EXPECT_FALSE(runtime_a.committed_memory().joint_position_offset.isApprox(
    runtime_b.committed_memory().joint_position_offset));
}

/// 只在计数区外执行断言；被测调用本身不得产生动态分配。
template <typename Call>
auto run_without_allocation(Call && call) -> decltype(call())
{
  g_runtime_allocation_count = 0;
  g_runtime_count_allocations = true;
  const auto result = call();
  g_runtime_count_allocations = false;
  EXPECT_EQ(g_runtime_allocation_count, 0u)
    << "实时路径发生了动态分配";
  return result;
}

TEST(AdmittanceRuntimeTest, kinematics_contract_failures_do_not_allocate)
{
  DeterministicKinematicsModel kinematics;
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  const Eigen::VectorXd q_ref = Eigen::VectorXd::Zero(6);
  KinematicsTransforms transforms;
  KinematicsContractError error;

  // 预热：模型/表达式缓存的一次性分配不进入统计区。
  ASSERT_TRUE(compute_kinematics_transforms(
    kinematics, q, q_ref, false, Eigen::Isometry3d::Identity(), transforms, error));

  EXPECT_TRUE(run_without_allocation([&]() {
    return compute_kinematics_transforms(
      kinematics, q, q_ref, false, Eigen::Isometry3d::Identity(), transforms, error);
  }));

  kinematics.ready_ = false;
  EXPECT_FALSE(run_without_allocation([&]() {
    return compute_kinematics_transforms(
      kinematics, q, q_ref, false, Eigen::Isometry3d::Identity(), transforms, error);
  }));
  EXPECT_EQ(error.stage, KinematicsContractStage::NotReady);
  EXPECT_TRUE(error.frame == KinematicsFrameId::Ft);
  kinematics.ready_ = true;

  Eigen::VectorXd invalid = q;
  invalid[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(run_without_allocation([&]() {
    return compute_kinematics_transforms(
      kinematics, invalid, q_ref, false, Eigen::Isometry3d::Identity(), transforms,
      error);
  }));
  EXPECT_EQ(error.stage, KinematicsContractStage::InvalidInput);

  kinematics.fail_frame = true;
  EXPECT_FALSE(run_without_allocation([&]() {
    return compute_kinematics_transforms(
      kinematics, q, q_ref, false, Eigen::Isometry3d::Identity(), transforms, error);
  }));
  EXPECT_EQ(error.stage, KinematicsContractStage::FrameFailure);
  kinematics.fail_frame = false;

  kinematics.invalid_transform = true;
  EXPECT_FALSE(run_without_allocation([&]() {
    return compute_kinematics_transforms(
      kinematics, q, q_ref, false, Eigen::Isometry3d::Identity(), transforms, error);
  }));
  EXPECT_EQ(error.stage, KinematicsContractStage::InvalidTransform);
  kinematics.invalid_transform = false;

  EXPECT_EQ(
    std::string(kinematics_contract_error_text(
      KinematicsContractStage::InvalidTransform)),
    "变换非有限或旋转不正交");
}

TEST(AdmittanceRuntimeTest, prepare_failures_do_not_allocate)
{
  AdmittanceRuntime runtime;
  const auto parameters = make_parameters(6);
  configure_runtime(runtime, 6, parameters);
  DeterministicKinematicsModel kinematics;

  Wrench6d wrench = Wrench6d::Zero();
  wrench[0] = 2.0;
  const auto input_ok = make_input(6, 2, wrench);
  const auto input_missing_model = make_input(6, 3, wrench);
  const auto input_failed_frame = make_input(6, 5, wrench);
  const auto input_invalid_transform = make_input(6, 6, wrench);
  AdmittanceRuntimeInput input_invalid_positions = make_input(6, 4, wrench);
  input_invalid_positions.current_joint_positions[1] =
    std::numeric_limits<double>::quiet_NaN();
  Wrench6d bad_wrench = wrench;
  bad_wrench[2] = std::numeric_limits<double>::infinity();
  const auto input_nonfinite_wrench = make_input(6, 7, bad_wrench);

  // 预热正常路径。
  ASSERT_EQ(
    runtime.prepare(make_input(6, 1, wrench), 0.01, kinematics),
    StopReason::None);

  EXPECT_EQ(
    run_without_allocation([&]() {
      return runtime.prepare(input_ok, 0.01, kinematics);
    }),
    StopReason::None);

  kinematics.ready_ = false;
  EXPECT_EQ(
    run_without_allocation([&]() {
      return runtime.prepare(input_missing_model, 0.01, kinematics);
    }),
    StopReason::KinematicsFailure);
  kinematics.ready_ = true;

  EXPECT_EQ(
    run_without_allocation([&]() {
      return runtime.prepare(input_invalid_positions, 0.01, kinematics);
    }),
    StopReason::InvalidInput);

  kinematics.fail_frame = true;
  EXPECT_EQ(
    run_without_allocation([&]() {
      return runtime.prepare(input_failed_frame, 0.01, kinematics);
    }),
    StopReason::KinematicsFailure);
  kinematics.fail_frame = false;

  kinematics.invalid_transform = true;
  EXPECT_EQ(
    run_without_allocation([&]() {
      return runtime.prepare(input_invalid_transform, 0.01, kinematics);
    }),
    StopReason::InvalidInput);
  kinematics.invalid_transform = false;

  EXPECT_EQ(
    run_without_allocation([&]() {
      return runtime.prepare(input_nonfinite_wrench, 0.01, kinematics);
    }),
    StopReason::InvalidInput);
}

}  // namespace test
}  // namespace admittance_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
