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

#ifndef ADMITTANCE_CONTROLLER__ADMITTANCE_CORE_HPP_
#define ADMITTANCE_CONTROLLER__ADMITTANCE_CORE_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>

namespace admittance_controller
{
using Vector6d = Eigen::Matrix<double, 6, 1>;

/// 普通数值状态码，不返回 ROS 控制器类型。
enum class CoreStatus : int
{
  Ok = 0,
  InvalidInput = 1,
  KinematicsFailure = 2,        // 运动学插件返回失败
  KinematicsInvalidOutput = 3,  // 插件返回成功，但输出尺寸或数值无效
  NumericalFailure = 4,         // 积分或最终候选结果非有限
};

/// 核心使用的运动学接口：只做瞬时增量映射。
/// 正运动学由上层适配层完成并放入 AdmittanceInput，核心不重复查询同一变换。
///
/// 数值契约（适配器实现者必须遵守）：
/// - 关节向量顺序必须与配置的运动学链一致，长度等于该链的关节数。
/// - 六维量顺序固定为平移 x,y,z 在前，旋转 rx,ry,rz 在后。
/// - 笛卡尔量表达在配置的运动学 base 系，作用点为配置的 FT frame；
///   本接口不接收 frame 名称，实现者只能使用初始化时绑定的 frame。
/// - 输入尺寸由调用方保证与链关节数一致；输出缓冲由调用方预分配，
///   实现不得调整其尺寸，也不得依赖缓冲中的初值。
/// - 返回 false 时，输出可能未写入或只写入了部分分量，调用方不得使用。
/// - 本接口是瞬时雅可比映射；用于加速度修正时不自动包含 J̇·q̇ 项。
class DifferentialKinematics
{
public:
  virtual ~DifferentialKinematics() = default;

  /// 笛卡尔增量 -> 关节增量。输出缓冲由调用方预分配，实现不得 resize。
  virtual bool cartesian_to_joint(
    const Eigen::VectorXd & joint_positions, const Vector6d & cartesian_deltas,
    Eigen::VectorXd & joint_deltas) = 0;

  /// 关节增量 -> 笛卡尔增量。输出缓冲为固定尺寸 Vector6d。
  virtual bool joint_to_cartesian(
    const Eigen::VectorXd & joint_positions, const Eigen::VectorXd & joint_deltas,
    Vector6d & cartesian_deltas) = 0;
};

/// 参数：由 AdmittanceRule 从 ROS 参数转换，参数变化时更新；核心只读。
struct AdmittanceParameters
{
  Vector6d mass_inv = Vector6d::Ones();
  Vector6d damping = Vector6d::Zero();
  Vector6d stiffness = Vector6d::Zero();
  Vector6d selected_axes = Vector6d::Zero();
  double joint_damping = 0.0;
};

/// 输入：由 AdmittanceRule 每周期填写；核心只读。
struct AdmittanceInput
{
  Eigen::VectorXd current_joint_positions;
  Eigen::Isometry3d current_ft_transform = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d reference_ft_transform = Eigen::Isometry3d::Identity();
  Eigen::Matrix3d rot_base_control = Eigen::Matrix3d::Identity();
  Vector6d wrench_base = Vector6d::Zero();
};

/// 记忆：跨周期保留的物理状态。同一份积分状态只保存在这里。
struct AdmittanceMemory
{
  Eigen::VectorXd joint_position_offset;
  Eigen::VectorXd joint_velocity_offset;
  Vector6d admittance_velocity = Vector6d::Zero();

  AdmittanceMemory() = default;
  explicit AdmittanceMemory(size_t num_joints) { reset(num_joints); }

  void reset(size_t num_joints)
  {
    const auto n = static_cast<Eigen::Index>(num_joints);
    joint_position_offset = Eigen::VectorXd::Zero(n);
    joint_velocity_offset = Eigen::VectorXd::Zero(n);
    admittance_velocity.setZero();
  }
};

/// 输出：本周期生成的结果。仅在 step 返回 Ok 时有效。
struct AdmittanceOutput
{
  Eigen::VectorXd joint_acceleration_offset;
  Vector6d admittance_acceleration = Vector6d::Zero();
  Eigen::Isometry3d admittance_position = Eigen::Isometry3d::Identity();

  AdmittanceOutput() = default;
  explicit AdmittanceOutput(size_t num_joints) { reset(num_joints); }

  void reset(size_t num_joints)
  {
    joint_acceleration_offset = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_joints));
    admittance_acceleration.setZero();
    admittance_position.setIdentity();
  }
};

/// 工作区：预分配的计算中间量，复用内存，不是物理状态。
struct AdmittanceWorkspace
{
  Eigen::Matrix<double, 6, 6> stiffness_matrix = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 6> damping_matrix = Eigen::Matrix<double, 6, 6>::Zero();
  Vector6d pose_error = Vector6d::Zero();
  Vector6d force_base = Vector6d::Zero();
  Vector6d cartesian_acceleration = Vector6d::Zero();
  Eigen::VectorXd joint_acceleration_candidate;
  Eigen::VectorXd joint_velocity_candidate;
  Eigen::VectorXd joint_position_candidate;
  Vector6d admittance_velocity_candidate = Vector6d::Zero();
  Vector6d admittance_acceleration_candidate = Vector6d::Zero();
  Eigen::Isometry3d admittance_position_candidate = Eigen::Isometry3d::Identity();

  AdmittanceWorkspace() = default;
  explicit AdmittanceWorkspace(size_t num_joints) { reset(num_joints); }

  void reset(size_t num_joints)
  {
    const auto n = static_cast<Eigen::Index>(num_joints);
    stiffness_matrix.setZero();
    damping_matrix.setZero();
    pose_error.setZero();
    force_base.setZero();
    cartesian_acceleration.setZero();
    joint_acceleration_candidate = Eigen::VectorXd::Zero(n);
    joint_velocity_candidate = Eigen::VectorXd::Zero(n);
    joint_position_candidate = Eigen::VectorXd::Zero(n);
    admittance_velocity_candidate.setZero();
    admittance_acceleration_candidate.setZero();
    admittance_position_candidate.setIdentity();
  }
};

/// 导纳核心：无内部状态，按显式输入/输出执行一个控制周期。
/// 不包含 rclcpp、ROS 消息、参数监听器、pluginlib 或任何 I/O；
/// 不决定保持、停止或回退到参考轨迹。
class AdmittanceCore
{
public:
  /// 执行一步导纳计算。
  /// - previous：只读的上一周期记忆。
  /// - next：预分配的本周期候选记忆缓冲；仅在本函数返回 Ok 时有效。
  /// - output：预分配的本周期候选结果；仅在本函数返回 Ok 时有效。
  /// - workspace：预分配的临时空间，返回后内容无意义。
  /// 失败时 previous 保持不变，next/output 不写入（调用方也不得使用）。
  /// 状态码区分：InvalidInput（输入/参数/周期无效）、KinematicsFailure（插件返回失败）、
  /// KinematicsInvalidOutput（插件成功但输出尺寸/数值无效）、NumericalFailure（核心数值结果无效）。
  /// 本函数只生成候选，不提交正式状态：调用方还需做有限性/超限检查，
  /// 接受后才把 next/output 提交为下一周期的正式记忆与输出快照。
  static CoreStatus step(
    const AdmittanceParameters & parameters, const AdmittanceInput & input,
    const AdmittanceMemory & previous, DifferentialKinematics & kinematics, double dt,
    AdmittanceMemory & next, AdmittanceOutput & output, AdmittanceWorkspace & workspace);
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__ADMITTANCE_CORE_HPP_
