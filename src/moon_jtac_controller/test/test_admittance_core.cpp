// Copyright (c) 2025 ros2_control Development Team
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

#define _USE_MATH_DEFINES

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <vector>

#include "admittance_controller/admittance_core.hpp"
#include "test_core_harness.hpp"
#include "admittance_controller/wrench_processor.hpp"

namespace
{
// 仅用于 T11：在指定区间内统计动态分配次数。
std::atomic<bool> g_count_allocations{false};
std::atomic<size_t> g_allocation_count{0};
}  // namespace

void * operator new(std::size_t size)
{
  if (g_count_allocations.load(std::memory_order_relaxed))
  {
    g_allocation_count.fetch_add(1, std::memory_order_relaxed);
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

/// 不依赖插件、ROS 或平台的确定性运动学：关节增量与笛卡尔增量相同。
class FakeKinematics : public DifferentialKinematics
{
public:
  bool fail_cartesian_to_joint = false;
  bool fail_joint_to_cartesian = false;
  // 按调用次数失败：1 表示第一次调用失败，2 表示第二次调用失败；-1 表示不启用。
  // 核心每周期连续调用两次 joint_to_cartesian（速度、加速度），用于覆盖第二次失败。
  int fail_joint_to_cartesian_call = -1;
  int joint_to_cartesian_call_count = 0;
  // false 时模拟“失败且不写输出”，用于验证核心不会读取/提交无效结果。
  bool write_output_on_failure = true;
  // 模拟“插件返回成功但输出无效”。
  bool write_nonfinite_joint_output = false;
  bool resize_joint_output = false;
  bool write_nonfinite_cartesian_output = false;
  double nonfinite_value = std::numeric_limits<double>::quiet_NaN();

  void reset_call_counters() { joint_to_cartesian_call_count = 0; }
  // 模拟不同雅可比：关节增量 = scale × 笛卡尔增量，反向映射用另一组比例。
  double cartesian_to_joint_scale = 1.0;
  double joint_to_cartesian_scale = 1.0;
  // 记录本周期送入笛卡尔 -> 关节映射的输入，便于断言阻尼项来源。
  Vector6d last_cartesian_delta = Vector6d::Zero();

  bool cartesian_to_joint(
    const Eigen::VectorXd &, const Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) override
  {
    last_cartesian_delta = cartesian_deltas;
    if (!fail_cartesian_to_joint || write_output_on_failure)
    {
      if (resize_joint_output)
      {
        joint_deltas.resize(cartesian_deltas.size() + 1);
        joint_deltas.setZero();
      }
      else
      {
        joint_deltas = cartesian_to_joint_scale * cartesian_deltas;
      }
      if (write_nonfinite_joint_output)
      {
        joint_deltas.setConstant(nonfinite_value);
      }
    }
    return !fail_cartesian_to_joint;
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd &, const Eigen::VectorXd & joint_deltas,
    Vector6d & cartesian_deltas) override
  {
    ++joint_to_cartesian_call_count;
    const bool fail =
      fail_joint_to_cartesian || (fail_joint_to_cartesian_call == joint_to_cartesian_call_count);
    if (!fail || write_output_on_failure)
    {
      cartesian_deltas = joint_to_cartesian_scale * joint_deltas.head<6>();
      if (write_nonfinite_cartesian_output)
      {
        cartesian_deltas.setConstant(nonfinite_value);
      }
    }
    return !fail;
  }
};

constexpr double DEFAULT_DT = 0.01;
constexpr double DEFAULT_MASS = 1.0;
constexpr double HIGH_MASS = 100.0;
constexpr double DEFAULT_STIFFNESS = 50.0;
constexpr double DEFAULT_DAMPING = 10.0;
constexpr double DEFAULT_FORCE = 5.0;
constexpr double DEFAULT_ROT_VALUE = 0.1;
constexpr double JOINT_DAMPING = 5.0;

Vector6d createTranslationalParameters(double x, double y, double z)
{
  Vector6d params;
  params << x, y, z, DEFAULT_ROT_VALUE, DEFAULT_ROT_VALUE, DEFAULT_ROT_VALUE;
  return params;
}

AdmittanceParameters createCoreParameters(
  const Vector6d & mass, const Vector6d & stiffness, const Vector6d & damping)
{
  AdmittanceParameters parameters;
  parameters.stiffness = stiffness;
  parameters.damping = damping;
  parameters.selected_axes = Vector6d::Ones();
  parameters.joint_damping = JOINT_DAMPING;
  parameters.mass_inv = mass.cwiseInverse();
  return parameters;
}

AdmittanceInput createCoreInput(
  const Eigen::Matrix3d & rot_base_control, const Vector6d & wrench)
{
  AdmittanceInput input;
  input.current_joint_positions = Eigen::VectorXd::Zero(6);
  input.current_ft_transform = Eigen::Isometry3d::Identity();
  input.reference_ft_transform = Eigen::Isometry3d::Identity();
  input.wrench_base = wrench;
  input.rot_base_control = rot_base_control;
  return input;
}

// 90 degree rotation around Y axis: control z -> base x
Eigen::Matrix3d getControlFrameRotation()
{
  return Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
}

void expectClose(double actual, double expected)
{
  EXPECT_NEAR(actual, expected, 1e-12 + 1e-10 * std::abs(expected));
}

void expectMemoryEqual(const AdmittanceMemory & actual, const AdmittanceMemory & expected)
{
  EXPECT_TRUE(actual.joint_position_offset.isApprox(expected.joint_position_offset));
  EXPECT_TRUE(actual.joint_velocity_offset.isApprox(expected.joint_velocity_offset));
  EXPECT_TRUE(actual.admittance_velocity.isApprox(expected.admittance_velocity));
}

void expectOutputEqual(const AdmittanceOutput & actual, const AdmittanceOutput & expected)
{
  EXPECT_TRUE(actual.joint_acceleration_offset.isApprox(expected.joint_acceleration_offset));
  EXPECT_TRUE(actual.admittance_acceleration.isApprox(expected.admittance_acceleration));
  EXPECT_TRUE(actual.admittance_position.matrix().isApprox(expected.admittance_position.matrix()));
}

TEST(AdmittanceCoreTest, initializes_state_to_zero)
{
  CoreHarness core(6);

  EXPECT_EQ(core.memory().joint_position_offset.size(), 6);
  EXPECT_EQ(core.memory().joint_position_offset.norm(), 0.0);
  EXPECT_EQ(core.memory().joint_velocity_offset.norm(), 0.0);
  EXPECT_EQ(core.output().joint_acceleration_offset.norm(), 0.0);
  EXPECT_EQ(core.memory().admittance_velocity.norm(), 0.0);
  EXPECT_EQ(core.output().admittance_acceleration.norm(), 0.0);
  EXPECT_TRUE(
    core.output().admittance_position.matrix().isApprox(Eigen::Isometry3d::Identity().matrix()));
}

TEST(AdmittanceCoreTest, mass_matrix_transformation_consistency)
{
  const Eigen::Matrix3d rot_base_control = getControlFrameRotation();
  const Vector6d mass = createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, HIGH_MASS);
  const Vector6d stiffness =
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS);
  const Vector6d damping =
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING);

  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;

  CoreHarness core(6);
  core.set_parameters(createCoreParameters(mass, stiffness, damping));
  FakeKinematics kinematics;

  const auto status =
    core.update(createCoreInput(rot_base_control, wrench), kinematics, DEFAULT_DT);

  EXPECT_EQ(status, CoreStatus::Ok);
  EXPECT_GT(core.memory().joint_position_offset.norm(), 0.0);
}

TEST(AdmittanceCoreTest, updates_admittance_position_from_relative_transform)
{
  Eigen::Isometry3d reference_transform = Eigen::Isometry3d::Identity();
  reference_transform.translation() = Eigen::Vector3d(-0.4, 0.5, 0.2);
  reference_transform.linear() =
    Eigen::AngleAxisd(-M_PI / 6.0, Eigen::Vector3d::UnitY()).toRotationMatrix();

  Eigen::Isometry3d desired_transform = Eigen::Isometry3d::Identity();
  desired_transform.translation() = Eigen::Vector3d(0.1, -0.2, 0.3);
  desired_transform.linear() =
    Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  Eigen::Isometry3d expected_relative_transform = Eigen::Isometry3d::Identity();
  expected_relative_transform.translation() =
    desired_transform.translation() - reference_transform.translation();
  expected_relative_transform.linear() =
    desired_transform.rotation() * reference_transform.rotation().transpose();

  CoreHarness core(6);
  core.set_parameters(
    createCoreParameters(Vector6d::Ones(), Vector6d::Zero(), Vector6d::Zero()));
  FakeKinematics kinematics;
  AdmittanceInput input = createCoreInput(Eigen::Matrix3d::Identity(), Vector6d::Zero());
  input.current_ft_transform = desired_transform;
  input.reference_ft_transform = reference_transform;

  EXPECT_EQ(core.memory().joint_position_offset.norm(), 0.0);
  EXPECT_EQ(core.memory().joint_velocity_offset.norm(), 0.0);
  EXPECT_EQ(core.memory().admittance_velocity.norm(), 0.0);

  ASSERT_EQ(
    core.update(input, kinematics, DEFAULT_DT),
    CoreStatus::Ok);
  EXPECT_TRUE(
    core.output().admittance_position.matrix().isApprox(expected_relative_transform.matrix()));
  // 位姿误差来自正运动学，不是由关节修正量代替；本用例关节修正量保持为零。
  EXPECT_EQ(core.memory().joint_position_offset.norm(), 0.0);
  EXPECT_EQ(core.memory().joint_velocity_offset.norm(), 0.0);
  EXPECT_EQ(core.memory().admittance_velocity.norm(), 0.0);
}

TEST(AdmittanceCoreTest, damping_uses_previous_cartesian_velocity)
{
  AdmittanceParameters parameters;
  parameters.mass_inv = Vector6d::Ones();
  parameters.damping = 2.0 * Vector6d::Ones();
  parameters.stiffness.setZero();
  parameters.selected_axes = Vector6d::Ones();
  parameters.joint_damping = 0.0;

  CoreHarness core(6);
  core.set_parameters(parameters);
  FakeKinematics kinematics;
  const Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
  const Vector6d no_force = Vector6d::Zero();

  Vector6d force;
  force << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  ASSERT_EQ(core.update(createCoreInput(rot, force), kinematics, DEFAULT_DT),
            CoreStatus::Ok);
  expectClose(core.memory().joint_velocity_offset[0], 0.01);
  expectClose(core.memory().admittance_velocity[0], 0.01);

  // 第二周期雅可比变为 2I（逆映射 0.5I），但阻尼仍使用上一周期保存的笛卡尔速度。
  kinematics.cartesian_to_joint_scale = 0.5;
  kinematics.joint_to_cartesian_scale = 2.0;
  ASSERT_EQ(core.update(createCoreInput(rot, no_force), kinematics, DEFAULT_DT),
            CoreStatus::Ok);
  expectClose(kinematics.last_cartesian_delta[0], -0.02);
  expectClose(core.output().joint_acceleration_offset[0], -0.01);
  expectClose(core.memory().joint_velocity_offset[0], 0.0099);
}

TEST(AdmittanceCoreTest, selected_axes_only_mask_external_force)
{
  AdmittanceParameters parameters;
  parameters.mass_inv = Vector6d::Ones();
  parameters.damping = 2.0 * Vector6d::Ones();
  parameters.stiffness.setZero();
  parameters.selected_axes = Vector6d::Ones();
  parameters.joint_damping = 0.0;

  CoreHarness core(6);
  core.set_parameters(parameters);
  FakeKinematics kinematics;
  const Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
  Vector6d force;
  force << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0;

  ASSERT_EQ(core.update(createCoreInput(rot, force), kinematics, DEFAULT_DT),
            CoreStatus::Ok);
  expectClose(core.memory().joint_velocity_offset[0], 0.01);

  // 继续施加 1 N，但关闭 x 轴：外力贡献被屏蔽，已有位置/速度不被清零。
  const double position_before = core.memory().joint_position_offset[0];
  parameters.selected_axes[0] = 0.0;
  core.set_parameters(parameters);
  ASSERT_EQ(core.update(createCoreInput(rot, force), kinematics, DEFAULT_DT),
            CoreStatus::Ok);
  expectClose(kinematics.last_cartesian_delta[0], -0.02);
  expectClose(core.output().joint_acceleration_offset[0], -0.02);
  expectClose(core.memory().joint_velocity_offset[0], 0.0098);
  EXPECT_GT(core.memory().joint_position_offset[0], position_before);

  // 关闭轴不屏蔽弹簧项：非零刚度 + 非零位姿误差仍产生加速度。
  AdmittanceParameters spring_parameters;
  spring_parameters.mass_inv = Vector6d::Ones();
  spring_parameters.damping.setZero();
  spring_parameters.stiffness.setZero();
  spring_parameters.stiffness[0] = 100.0;
  spring_parameters.selected_axes = Vector6d::Ones();
  spring_parameters.selected_axes[0] = 0.0;
  spring_parameters.joint_damping = 0.0;

  CoreHarness spring_core(6);
  spring_core.set_parameters(spring_parameters);
  FakeKinematics spring_kinematics;
  AdmittanceInput spring_input = createCoreInput(rot, Vector6d::Zero());
  spring_input.current_ft_transform.translation() = Eigen::Vector3d(0.1, 0.0, 0.0);
  ASSERT_EQ(
    spring_core.update(spring_input, spring_kinematics, DEFAULT_DT), CoreStatus::Ok);
  expectClose(spring_kinematics.last_cartesian_delta[0], -10.0);
}

TEST(AdmittanceCoreTest, joint_damping_applied_every_cycle)
{
  AdmittanceParameters parameters;
  parameters.mass_inv = Vector6d::Ones();
  parameters.damping.setZero();
  parameters.stiffness.setZero();
  parameters.selected_axes = Vector6d::Ones();
  parameters.joint_damping = 5.0;

  CoreHarness core(6);
  core.set_parameters(parameters);
  FakeKinematics kinematics;
  const Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();

  Vector6d force;
  force << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  ASSERT_EQ(core.update(createCoreInput(rot, force), kinematics, DEFAULT_DT),
            CoreStatus::Ok);
  expectClose(core.memory().joint_velocity_offset[0], 0.01);

  ASSERT_EQ(
    core.update(createCoreInput(rot, Vector6d::Zero()), kinematics, DEFAULT_DT),
    CoreStatus::Ok);
  expectClose(core.output().joint_acceleration_offset[0], -0.05);
  expectClose(core.memory().joint_velocity_offset[0], 0.0095);
}

TEST(AdmittanceCoreTest, integrates_velocity_before_position)
{
  AdmittanceParameters parameters;
  parameters.mass_inv = 0.5 * Vector6d::Ones();
  parameters.damping.setZero();
  parameters.stiffness.setZero();
  parameters.selected_axes = Vector6d::Ones();
  parameters.joint_damping = 0.0;

  CoreHarness core(6);
  core.set_parameters(parameters);
  FakeKinematics kinematics;
  const Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
  Vector6d force;
  force << 4.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  constexpr double dt = 0.004;

  ASSERT_EQ(core.update(createCoreInput(rot, force), kinematics, dt),
            CoreStatus::Ok);
  expectClose(core.output().joint_acceleration_offset[0], 2.0);
  expectClose(core.memory().joint_velocity_offset[0], 0.008);
  expectClose(core.memory().joint_position_offset[0], 0.000032);

  ASSERT_EQ(core.update(createCoreInput(rot, force), kinematics, dt),
            CoreStatus::Ok);
  expectClose(core.memory().joint_velocity_offset[0], 0.016);
  expectClose(core.memory().joint_position_offset[0], 0.000096);
}

TEST(AdmittanceCoreTest, mass_inverse_is_applied_per_component)
{
  auto run = [](double mass_z, double & accel_x, double & velocity_x, double & position_x)
  {
    AdmittanceParameters parameters;
    Vector6d mass;
    mass << 1.0, 1.0, mass_z, 0.1, 0.1, 0.1;
    parameters.mass_inv = mass.cwiseInverse();
    parameters.damping.setZero();
    parameters.stiffness.setZero();
    parameters.selected_axes = Vector6d::Ones();
    parameters.joint_damping = 0.0;

    CoreHarness core(6);
    core.set_parameters(parameters);
    FakeKinematics kinematics;
    Vector6d force;
    force << 5.0, 0.0, 0.0, 0.0, 0.0, 0.0;
      EXPECT_EQ(
      core.update(createCoreInput(getControlFrameRotation(), force), kinematics, DEFAULT_DT),
      CoreStatus::Ok);
    accel_x = core.output().joint_acceleration_offset[0];
    velocity_x = core.memory().joint_velocity_offset[0];
    position_x = core.memory().joint_position_offset[0];
  };

  double accel_a = 0.0;
  double velocity_a = 0.0;
  double position_a = 0.0;
  double accel_b = 0.0;
  double velocity_b = 0.0;
  double position_b = 0.0;
  run(100.0, accel_a, velocity_a, position_a);
  run(7.0, accel_b, velocity_b, position_b);

  expectClose(accel_a, 5.0);
  expectClose(velocity_a, 0.05);
  expectClose(position_a, 0.0005);
  expectClose(accel_b, accel_a);
  expectClose(velocity_b, velocity_a);
  expectClose(position_b, position_a);
}

TEST(AdmittanceCoreTest, mass_affects_motion_in_rotated_frame)
{
  const Eigen::Matrix3d rot_base_control = getControlFrameRotation();
  const Vector6d stiffness =
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS);
  const Vector6d damping =
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING);

  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;

  CoreHarness core_low(6);
  core_low.set_parameters(createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS), stiffness, damping));
  CoreHarness core_high(6);
  core_high.set_parameters(createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, HIGH_MASS), stiffness, damping));

  FakeKinematics kinematics;
  ASSERT_EQ(
    core_low.update(
      createCoreInput(rot_base_control, wrench), kinematics, DEFAULT_DT),
    CoreStatus::Ok);
  ASSERT_EQ(
    core_high.update(
      createCoreInput(rot_base_control, wrench), kinematics, DEFAULT_DT),
    CoreStatus::Ok);

  EXPECT_GT(core_low.memory().joint_position_offset.norm(), 0.0);
  EXPECT_GT(core_high.memory().joint_position_offset.norm(), 0.0);
}

TEST(AdmittanceCoreTest, returns_failure_codes_without_ros)
{
  CoreHarness core(6);
  core.set_parameters(
    createCoreParameters(Vector6d::Ones(), Vector6d::Ones(), Vector6d::Ones()));
  FakeKinematics kinematics;
  kinematics.write_output_on_failure = false;
  kinematics.fail_cartesian_to_joint = true;
  const AdmittanceInput input =
    createCoreInput(Eigen::Matrix3d::Identity(), Vector6d::Zero());

  EXPECT_EQ(
    core.update(input, kinematics, DEFAULT_DT), CoreStatus::KinematicsFailure);
  EXPECT_EQ(core.memory().joint_position_offset.norm(), 0.0);
  EXPECT_EQ(core.memory().admittance_velocity.norm(), 0.0);
  EXPECT_TRUE(
    core.output().admittance_position.matrix().isApprox(Eigen::Isometry3d::Identity().matrix()));

  // 关节数不匹配：InvalidInput，且不修改状态。
  AdmittanceInput bad_input = input;
  bad_input.current_joint_positions = Eigen::VectorXd::Zero(5);
  EXPECT_EQ(
    core.update(bad_input, kinematics, DEFAULT_DT), CoreStatus::InvalidInput);
}

TEST(AdmittanceCoreTest, kinematics_failure_does_not_modify_existing_state)
{
  CoreHarness core(6);
  core.set_parameters(createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, HIGH_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING)));

  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);
  input.current_ft_transform.translation() = Eigen::Vector3d(0.1, 0.0, 0.0);

  FakeKinematics kinematics;
  ASSERT_EQ(core.update(input, kinematics, DEFAULT_DT), CoreStatus::Ok);

  const Eigen::VectorXd position = core.memory().joint_position_offset;
  const Eigen::VectorXd velocity = core.memory().joint_velocity_offset;
  const Eigen::VectorXd acceleration = core.output().joint_acceleration_offset;
  const Vector6d admittance_velocity = core.memory().admittance_velocity;
  const Vector6d admittance_acceleration = core.output().admittance_acceleration;
  const Eigen::Isometry3d admittance_position = core.output().admittance_position;

  // 两个映射失败点都必须在“失败且不写输出”时保持状态不变。
  // 正运动学失败属于上层适配层职责，核心只接收已算好的 FT 位姿。
  kinematics.write_output_on_failure = false;
  for (int stage = 0; stage < 2; ++stage)
  {
    kinematics.fail_cartesian_to_joint = (stage == 0);
    kinematics.fail_joint_to_cartesian = (stage == 1);

    EXPECT_EQ(
      core.update(input, kinematics, DEFAULT_DT), CoreStatus::KinematicsFailure);
    EXPECT_TRUE(core.memory().joint_position_offset.isApprox(position));
    EXPECT_TRUE(core.memory().joint_velocity_offset.isApprox(velocity));
    EXPECT_TRUE(core.output().joint_acceleration_offset.isApprox(acceleration));
    EXPECT_TRUE(core.memory().admittance_velocity.isApprox(admittance_velocity));
    EXPECT_TRUE(core.output().admittance_acceleration.isApprox(admittance_acceleration));
    EXPECT_TRUE(core.output().admittance_position.matrix().isApprox(admittance_position.matrix()));
  }
}

TEST(AdmittanceCoreTest, failure_does_not_write_next_or_output)
{
  AdmittanceParameters parameters = createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING));
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  const AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);

  AdmittanceMemory previous(6);
  AdmittanceMemory next(6);
  AdmittanceOutput output(6);
  AdmittanceWorkspace workspace(6);
  FakeKinematics kinematics;

  // 先成功一步，建立非零的 previous 基线。
  ASSERT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::Ok);
  previous = next;

  const AdmittanceMemory previous_snapshot = previous;

  // 给 next/output 设置可辨认的哨兵值；失败后必须保持原样。
  next.joint_position_offset.setConstant(101.0);
  next.joint_velocity_offset.setConstant(102.0);
  next.admittance_velocity.setConstant(103.0);
  output.joint_acceleration_offset.setConstant(201.0);
  output.admittance_acceleration.setConstant(202.0);
  output.admittance_position.translation() = Eigen::Vector3d(203.0, 204.0, 205.0);
  output.admittance_position.linear() =
    Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const AdmittanceMemory next_snapshot = next;
  const AdmittanceOutput output_snapshot = output;

  // 失败点 A：笛卡尔 -> 关节映射失败。
  kinematics.write_output_on_failure = false;
  kinematics.fail_cartesian_to_joint = true;
  kinematics.reset_call_counters();
  ASSERT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::KinematicsFailure);
  expectMemoryEqual(previous, previous_snapshot);
  expectMemoryEqual(next, next_snapshot);
  expectOutputEqual(output, output_snapshot);

  // 失败点 B：第一次关节 -> 笛卡尔（速度）成功，第二次（加速度）失败。
  kinematics.fail_cartesian_to_joint = false;
  kinematics.fail_joint_to_cartesian_call = 2;
  kinematics.reset_call_counters();
  ASSERT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::KinematicsFailure);
  EXPECT_EQ(kinematics.joint_to_cartesian_call_count, 2);
  expectMemoryEqual(previous, previous_snapshot);
  expectMemoryEqual(next, next_snapshot);
  expectOutputEqual(output, output_snapshot);
}

/// 三个映射调用点分别失败：正式积分、候选缓冲和正式输出都不得改变。
TEST(AdmittanceCoreTest, three_mapping_failures_leave_formal_state_untouched)
{
  AdmittanceParameters parameters = createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING));
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  const AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);

  AdmittanceMemory previous(6);
  AdmittanceMemory next(6);
  AdmittanceOutput output(6);
  AdmittanceWorkspace workspace(6);
  FakeKinematics baseline_kinematics;
  ASSERT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, baseline_kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::Ok);
  previous = next;
  workspace.reset(6);

  next.joint_position_offset.setConstant(101.0);
  next.joint_velocity_offset.setConstant(102.0);
  next.admittance_velocity.setConstant(103.0);
  output.joint_acceleration_offset.setConstant(201.0);
  output.admittance_acceleration.setConstant(202.0);
  const AdmittanceMemory previous_snapshot = previous;
  const AdmittanceMemory next_snapshot = next;
  const AdmittanceOutput output_snapshot = output;

  for (int call_point = 0; call_point < 3; ++call_point)
  {
    workspace.reset(6);
    FakeKinematics kinematics;
    kinematics.write_output_on_failure = false;
    if (call_point == 0)
    {
      kinematics.fail_cartesian_to_joint = true;
    }
    else
    {
      kinematics.fail_joint_to_cartesian_call = call_point;
    }

    EXPECT_EQ(
      AdmittanceCore::step(
        parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
      CoreStatus::KinematicsFailure);
    if (call_point > 0)
    {
      EXPECT_EQ(kinematics.joint_to_cartesian_call_count, call_point);
    }
    expectMemoryEqual(previous, previous_snapshot);
    expectMemoryEqual(next, next_snapshot);
    expectOutputEqual(output, output_snapshot);
  }
}

/// 提交顺序约定：有效测量的滤波先独立提交；随后核心失败时积分与正式输出都不推进。
TEST(AdmittanceCoreTest, valid_measurement_filter_commits_even_if_core_fails)
{
  WrenchProcessor processor;
  WrenchProcessorParameters wrench_parameters;
  wrench_parameters.filter_coefficient = 0.5;
  processor.set_parameters(wrench_parameters);
  processor.reset();

  // 有效测量：滤波成功并提交 memory_.world_filtered。
  Wrench6d measured = Wrench6d::Zero();
  measured[0] = 10.0;
  ASSERT_TRUE(processor.process(
    measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
    Eigen::Matrix3d::Identity()));
  expectClose(processor.wrench_world()[0], 5.0);

  AdmittanceParameters parameters = createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING));
  AdmittanceInput input =
    createCoreInput(Eigen::Matrix3d::Identity(), processor.wrench_base());

  AdmittanceMemory previous(6);
  AdmittanceMemory next(6);
  AdmittanceOutput output(6);
  AdmittanceWorkspace workspace(6);

  // 先成功一步，建立非零正式积分，再在下一周期注入核心失败。
  FakeKinematics success_kinematics;
  ASSERT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, success_kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::Ok);
  previous = next;
  workspace.reset(6);
  const AdmittanceMemory previous_snapshot = previous;
  const AdmittanceOutput output_snapshot = output;

  // 第二个有效测量继续推进滤波：0.5×10 + 0.5×5 = 7.5。
  ASSERT_TRUE(processor.process(
    measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
    Eigen::Matrix3d::Identity()));
  expectClose(processor.wrench_world()[0], 7.5);
  input.wrench_base = processor.wrench_base();

  // 运动学失败：核心不写候选缓冲，正式积分与输出快照保持原值。
  FakeKinematics kinematics;
  kinematics.fail_cartesian_to_joint = true;
  EXPECT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::KinematicsFailure);
  expectMemoryEqual(previous, previous_snapshot);
  expectOutputEqual(output, output_snapshot);

  // 滤波记忆仍为本周期已提交的值：滤波推进不以积分成功为前提。
  expectClose(processor.memory().world_filtered[0], 7.5);
  expectClose(processor.wrench_world()[0], 7.5);
}

/// 插件返回成功但输出非有限或尺寸错误时，核心必须在继续使用前拒绝。
TEST(AdmittanceCoreTest, invalid_mapping_output_is_rejected_before_commit)
{
  AdmittanceParameters parameters = createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING));
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  const AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);

  AdmittanceMemory previous(6);
  AdmittanceMemory next(6);
  AdmittanceOutput output(6);
  AdmittanceWorkspace workspace(6);
  FakeKinematics kinematics;

  // 先成功一步，建立非零正式积分基线，避免全零状态掩盖提交错误。
  ASSERT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::Ok);
  previous = next;
  workspace.reset(6);

  // 哨兵值：任一步失败后 next/output 都不得被改写。
  next.joint_position_offset.setConstant(101.0);
  next.joint_velocity_offset.setConstant(102.0);
  next.admittance_velocity.setConstant(103.0);
  output.joint_acceleration_offset.setConstant(201.0);
  output.admittance_acceleration.setConstant(202.0);
  output.admittance_position.translation() = Eigen::Vector3d(203.0, 204.0, 205.0);
  const AdmittanceMemory previous_snapshot = previous;
  const AdmittanceMemory next_snapshot = next;
  const AdmittanceOutput output_snapshot = output;

  const auto expect_rejected = [&]()
  {
    expectMemoryEqual(previous, previous_snapshot);
    expectMemoryEqual(next, next_snapshot);
    expectOutputEqual(output, output_snapshot);
  };

  // 笛卡尔 -> 关节：返回成功，但输出为 NaN。
  kinematics.write_nonfinite_joint_output = true;
  EXPECT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::KinematicsInvalidOutput);
  expect_rejected();

  // 笛卡尔 -> 关节：返回成功，但输出为 Inf。
  kinematics.nonfinite_value = std::numeric_limits<double>::infinity();
  workspace.reset(6);
  EXPECT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::KinematicsInvalidOutput);
  expect_rejected();

  // 笛卡尔 -> 关节：返回成功，但输出尺寸被插件改写。
  kinematics.write_nonfinite_joint_output = false;
  kinematics.nonfinite_value = std::numeric_limits<double>::quiet_NaN();
  kinematics.resize_joint_output = true;
  workspace.reset(6);
  EXPECT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::KinematicsInvalidOutput);
  expect_rejected();

  // 关节 -> 笛卡尔：返回成功，但输出为 NaN。
  kinematics.resize_joint_output = false;
  kinematics.write_nonfinite_cartesian_output = true;
  workspace.reset(6);
  EXPECT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::KinematicsInvalidOutput);
  expect_rejected();
}

/// dt 有限但过大导致积分溢出时，核心返回 NumericalFailure 且不写候选。
TEST(AdmittanceCoreTest, nonfinite_integration_returns_numerical_failure)
{
  AdmittanceParameters parameters = createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING));
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  const AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);

  AdmittanceMemory previous(6);
  AdmittanceMemory next(6);
  AdmittanceOutput output(6);
  AdmittanceWorkspace workspace(6);
  FakeKinematics kinematics;
  next.joint_position_offset.setConstant(101.0);
  output.joint_acceleration_offset.setConstant(201.0);
  const AdmittanceMemory next_snapshot = next;
  const AdmittanceOutput output_snapshot = output;

  EXPECT_EQ(
    AdmittanceCore::step(parameters, input, previous, kinematics, 1e308, next, output, workspace),
    CoreStatus::NumericalFailure);
  expectMemoryEqual(next, next_snapshot);
  expectOutputEqual(output, output_snapshot);
}

/// 周期必须有限且大于 0，否则在计算前拒绝。
TEST(AdmittanceCoreTest, invalid_period_returns_invalid_input)
{
  AdmittanceParameters parameters = createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING));
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  const AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);

  AdmittanceMemory previous(6);
  AdmittanceMemory next(6);
  AdmittanceOutput output(6);
  AdmittanceWorkspace workspace(6);
  FakeKinematics kinematics;

  const double invalid_periods[] = {
    0.0, -0.01, std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity()};
  for (const double dt : invalid_periods)
  {
    EXPECT_EQ(
      AdmittanceCore::step(parameters, input, previous, kinematics, dt, next, output, workspace),
      CoreStatus::InvalidInput);
  }
}

/// 核心自身中间结果溢出时返回 NumericalFailure，不应误报为插件失败。
TEST(AdmittanceCoreTest, nonfinite_core_intermediate_returns_numerical_failure)
{
  AdmittanceParameters parameters = createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING));
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  const AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);

  AdmittanceMemory previous(6);
  // 有限但极大的上一周期速度使 D·v 溢出。
  previous.admittance_velocity.setConstant(1e308);
  AdmittanceMemory next(6);
  AdmittanceOutput output(6);
  AdmittanceWorkspace workspace(6);
  FakeKinematics kinematics;
  next.joint_position_offset.setConstant(101.0);
  output.joint_acceleration_offset.setConstant(201.0);
  const AdmittanceMemory next_snapshot = next;
  const AdmittanceOutput output_snapshot = output;

  EXPECT_EQ(
    AdmittanceCore::step(
      parameters, input, previous, kinematics, DEFAULT_DT, next, output, workspace),
    CoreStatus::NumericalFailure);
  expectMemoryEqual(next, next_snapshot);
  expectOutputEqual(output, output_snapshot);
}

TEST(WrenchProcessorTest, compensates_tool_gravity_force_only)
{
  WrenchProcessor processor;
  WrenchProcessorParameters parameters;
  parameters.end_effector_weight << 0.0, 0.0, -10.0;
  parameters.cog_pos.setZero();
  parameters.filter_coefficient = 0.5;
  processor.set_parameters(parameters);
  processor.reset();

  // 仅工具重力：传感器读数等于重力，补偿后应为零。
  Wrench6d measured;
  measured << 0.0, 0.0, -10.0, 0.0, 0.0, 0.0;
  for (int cycle = 0; cycle < 3; ++cycle)
  {
    processor.process(
      measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
      Eigen::Matrix3d::Identity());
    for (Eigen::Index i = 0; i < 6; ++i)
    {
      EXPECT_NEAR(processor.wrench_world_raw()[i], 0.0, 1e-12);
      EXPECT_NEAR(processor.wrench_world()[i], 0.0, 1e-12);
    }
  }
}

TEST(WrenchProcessorTest, gravity_compensation_precedes_filtering_with_cog_torque)
{
  WrenchProcessor processor;
  WrenchProcessorParameters parameters;
  parameters.end_effector_weight << 0.0, 0.0, -10.0;
  parameters.cog_pos << 0.1, 0.0, 0.0;
  parameters.filter_coefficient = 0.5;
  processor.set_parameters(parameters);
  processor.reset();

  // 工具静态重力与重力矩：力矩 = r × W = [0, 1, 0]。
  Wrench6d measured;
  measured << 0.0, 0.0, -10.0, 0.0, 1.0, 0.0;

  for (int cycle = 0; cycle < 5; ++cycle)
  {
    processor.process(
      measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
      Eigen::Matrix3d::Identity());
    for (Eigen::Index i = 0; i < 6; ++i)
    {
      EXPECT_NEAR(processor.wrench_world_raw()[i], 0.0, 1e-12);
      EXPECT_NEAR(processor.wrench_world()[i], 0.0, 1e-12);
      EXPECT_NEAR(processor.wrench_base_raw()[i], 0.0, 1e-12);
      EXPECT_NEAR(processor.wrench_base()[i], 0.0, 1e-12);
    }
  }
}

TEST(WrenchProcessorTest, filter_recursion_over_multiple_cycles)
{
  WrenchProcessor processor;
  WrenchProcessorParameters parameters;
  parameters.filter_coefficient = 0.5;
  processor.set_parameters(parameters);
  processor.reset();

  // 零重力、单位旋转：逐周期验证 w_f,k = 0.5·w_k + 0.5·w_f,k−1。
  const double inputs[4] = {10.0, 10.0, 0.0, 0.0};
  const double expected[4] = {5.0, 7.5, 3.75, 1.875};
  for (int cycle = 0; cycle < 4; ++cycle)
  {
    Wrench6d measured = Wrench6d::Zero();
    measured[0] = inputs[cycle];
    processor.process(
      measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
      Eigen::Matrix3d::Identity());
    expectClose(processor.wrench_world()[0], expected[cycle]);
    expectClose(processor.wrench_base()[0], expected[cycle]);
  }
}

TEST(WrenchProcessorTest, filter_memory_is_in_world_and_output_rotates_to_base)
{
  WrenchProcessor processor;
  WrenchProcessorParameters parameters;
  parameters.filter_coefficient = 0.5;
  processor.set_parameters(parameters);
  processor.reset();

  Wrench6d measured = Wrench6d::Zero();
  measured[0] = 10.0;
  processor.process(
    measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
    Eigen::Matrix3d::Identity());
  expectClose(processor.wrench_world()[0], 5.0);
  expectClose(processor.wrench_base()[0], 5.0);

  // rot_world_base：base -> world 绕 z 轴 +90°；转置后 world x 变成 base -y。
  const Eigen::Matrix3d rot_world_base =
    Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  processor.process(
    Wrench6d::Zero(), Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(), rot_world_base);
  expectClose(processor.wrench_world()[0], 2.5);
  expectClose(processor.wrench_base()[0], 0.0);
  expectClose(processor.wrench_base()[1], -2.5);
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    EXPECT_NEAR(processor.wrench_world_raw()[i], 0.0, 1e-12);
    EXPECT_NEAR(processor.wrench_base_raw()[i], 0.0, 1e-12);
  }
}

/// 输入检查失败时不得提交滤波记忆：输出与记忆保持上一次成功值。
TEST(WrenchProcessorTest, invalid_measurement_does_not_commit_filter_memory)
{
  WrenchProcessor processor;
  WrenchProcessorParameters parameters;
  parameters.filter_coefficient = 0.5;
  processor.set_parameters(parameters);
  processor.reset();

  Wrench6d measured = Wrench6d::Zero();
  measured[0] = 10.0;
  ASSERT_TRUE(processor.process(
    measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
    Eigen::Matrix3d::Identity()));
  const Wrench6d memory_before = processor.memory().world_filtered;
  const Wrench6d output_before = processor.wrench_world();

  // NaN 测量：返回 false，记忆与输出都不被改写。
  measured[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(processor.process(
    measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
    Eigen::Matrix3d::Identity()));
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    EXPECT_DOUBLE_EQ(processor.memory().world_filtered[i], memory_before[i]);
    EXPECT_DOUBLE_EQ(processor.wrench_world()[i], output_before[i]);
  }

  // 非有限旋转同样拒绝，滤波记忆保持。
  measured[0] = 10.0;
  Eigen::Matrix3d bad_rotation = Eigen::Matrix3d::Identity();
  bad_rotation(0, 0) = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(processor.process(
    measured, bad_rotation, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()));
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    EXPECT_DOUBLE_EQ(processor.memory().world_filtered[i], memory_before[i]);
    EXPECT_DOUBLE_EQ(processor.wrench_world()[i], output_before[i]);
  }

  // 无效周期之后的第一个有效测量从原记忆继续：0.5×0 + 0.5×5 = 2.5。
  measured[0] = 0.0;
  ASSERT_TRUE(processor.process(
    measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
    Eigen::Matrix3d::Identity()));
  expectClose(processor.wrench_world()[0], 2.5);
  expectClose(processor.memory().world_filtered[0], 2.5);
}

/// 输入本身有限，但补偿/滤波/旋转的中间结果溢出时也必须整周期拒绝。
TEST(WrenchProcessorTest, nonfinite_output_does_not_commit_filter_memory)
{
  WrenchProcessor processor;
  WrenchProcessorParameters parameters;
  parameters.filter_coefficient = 0.5;
  processor.set_parameters(parameters);
  processor.reset();

  Wrench6d measured = Wrench6d::Zero();
  measured[0] = 10.0;
  ASSERT_TRUE(processor.process(
    measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
    Eigen::Matrix3d::Identity()));
  const Wrench6d memory_before = processor.memory().world_filtered;
  const WrenchProcessorOutput output_before = processor.output();

  // 滤波系数本身有限；α·w 与 (1−α)·记忆 的中间乘法溢出为 Inf/NaN。
  parameters.filter_coefficient = 1e308;
  processor.set_parameters(parameters);
  EXPECT_FALSE(processor.process(
    measured, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(),
    Eigen::Matrix3d::Identity()));

  for (Eigen::Index i = 0; i < 6; ++i)
  {
    EXPECT_DOUBLE_EQ(processor.memory().world_filtered[i], memory_before[i]);
    EXPECT_DOUBLE_EQ(processor.wrench_world_raw()[i], output_before.world_raw[i]);
    EXPECT_DOUBLE_EQ(processor.wrench_world()[i], output_before.world_filtered[i]);
    EXPECT_DOUBLE_EQ(processor.wrench_base_raw()[i], output_before.base_raw[i]);
    EXPECT_DOUBLE_EQ(processor.wrench_base()[i], output_before.base_filtered[i]);
  }
}

TEST(AdmittanceCoreTest, update_does_not_allocate)
{
  CoreHarness core(6);
  core.set_parameters(createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING)));
  FakeKinematics kinematics;
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  const AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);

  // 预热：确保插件/表达式缓存等一次性分配发生在统计区间之外。
  ASSERT_EQ(core.update(input, kinematics, DEFAULT_DT), CoreStatus::Ok);
  ASSERT_EQ(core.update(input, kinematics, DEFAULT_DT), CoreStatus::Ok);

  g_allocation_count.store(0);
  g_count_allocations.store(true);
  bool all_ok = true;
  for (int cycle = 0; cycle < 100; ++cycle)
  {
    all_ok &= core.update(input, kinematics, DEFAULT_DT) == CoreStatus::Ok;
  }
  g_count_allocations.store(false);

  EXPECT_TRUE(all_ok);
  EXPECT_EQ(g_allocation_count.load(), 0u)
    << "核心更新期间发生了动态分配，工作区未完全预分配";
}

TEST(AdmittanceCoreTest, update_latency_stays_within_cycle_budget)
{
  CoreHarness core(6);
  core.set_parameters(createCoreParameters(
    createTranslationalParameters(DEFAULT_MASS, DEFAULT_MASS, DEFAULT_MASS),
    createTranslationalParameters(DEFAULT_STIFFNESS, DEFAULT_STIFFNESS, DEFAULT_STIFFNESS),
    createTranslationalParameters(DEFAULT_DAMPING, DEFAULT_DAMPING, DEFAULT_DAMPING)));
  FakeKinematics kinematics;
  Vector6d wrench;
  wrench << DEFAULT_FORCE, 0.0, 0.0, 0.0, 0.0, 0.0;
  const AdmittanceInput input = createCoreInput(getControlFrameRotation(), wrench);

  ASSERT_EQ(core.update(input, kinematics, DEFAULT_DT), CoreStatus::Ok);

  constexpr int kCycles = 20000;
  constexpr double kBudgetUs = 4000.0;  // 250 Hz
  std::vector<double> samples_us;
  samples_us.reserve(kCycles);
  size_t over_budget = 0;
  for (int cycle = 0; cycle < kCycles; ++cycle)
  {
    const auto start = std::chrono::steady_clock::now();
    const auto status = core.update(input, kinematics, DEFAULT_DT);
    const auto stop = std::chrono::steady_clock::now();
    ASSERT_EQ(status, CoreStatus::Ok);
    const double elapsed_us =
      std::chrono::duration<double, std::micro>(stop - start).count();
    samples_us.push_back(elapsed_us);
    if (elapsed_us > kBudgetUs)
    {
      ++over_budget;
    }
  }

  std::sort(samples_us.begin(), samples_us.end());
  const double max_us = samples_us.back();
  const double p99_us = samples_us[static_cast<size_t>(kCycles * 0.99)];
  double sum_us = 0.0;
  for (const double sample : samples_us)
  {
    sum_us += sample;
  }
  const double mean_us = sum_us / static_cast<double>(kCycles);
  std::cout << "[ latency ] core update: mean=" << mean_us << " us, p99=" << p99_us
            << " us, max=" << max_us << " us, over_budget=" << over_budget << "/" << kCycles
            << " (budget " << kBudgetUs << " us)\n";

  EXPECT_LT(mean_us, kBudgetUs);
}

}  // namespace test
}  // namespace admittance_controller

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
