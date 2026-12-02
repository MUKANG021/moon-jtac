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

#include "admittance_controller/admittance_core.hpp"

#include <cmath>

namespace admittance_controller
{

CoreStatus AdmittanceCore::step(
  const AdmittanceParameters & parameters, const AdmittanceInput & input,
  const AdmittanceMemory & previous, DifferentialKinematics & kinematics, double dt,
  AdmittanceMemory & next, AdmittanceOutput & output, AdmittanceWorkspace & workspace)
{
  const Eigen::Index n = input.current_joint_positions.size();
  if (
    n == 0 || previous.joint_position_offset.size() != n ||
    previous.joint_velocity_offset.size() != n || next.joint_position_offset.size() != n ||
    next.joint_velocity_offset.size() != n || output.joint_acceleration_offset.size() != n ||
    workspace.joint_acceleration_candidate.size() != n ||
    workspace.joint_velocity_candidate.size() != n ||
    workspace.joint_position_candidate.size() != n)
  {
    return CoreStatus::InvalidInput;
  }

  // 计算前检查数值输入：非法周期、非有限输入或参数直接拒绝。
  if (
    !std::isfinite(dt) || dt <= 0.0 || !input.current_joint_positions.allFinite() ||
    !input.wrench_base.allFinite() || !input.rot_base_control.allFinite() ||
    !input.current_ft_transform.matrix().allFinite() ||
    !input.reference_ft_transform.matrix().allFinite() ||
    !parameters.mass_inv.allFinite() || !parameters.damping.allFinite() ||
    !parameters.stiffness.allFinite() || !parameters.selected_axes.allFinite() ||
    !std::isfinite(parameters.joint_damping))
  {
    return CoreStatus::InvalidInput;
  }

  // 1) 根据控制坐标系旋转，构造 base 系刚度和阻尼矩阵。
  const Eigen::Matrix3d & rot_base_control = input.rot_base_control;
  Eigen::Matrix3d K_pos = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d K_rot = Eigen::Matrix3d::Zero();
  K_pos.diagonal() = parameters.stiffness.head<3>();
  K_rot.diagonal() = parameters.stiffness.tail<3>();
  K_pos = rot_base_control * K_pos * rot_base_control.transpose();
  K_rot = rot_base_control * K_rot * rot_base_control.transpose();
  workspace.stiffness_matrix.setZero();
  workspace.stiffness_matrix.block<3, 3>(0, 0) = K_pos;
  workspace.stiffness_matrix.block<3, 3>(3, 3) = K_rot;

  Eigen::Matrix3d D_pos = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d D_rot = Eigen::Matrix3d::Zero();
  D_pos.diagonal() = parameters.damping.head<3>();
  D_rot.diagonal() = parameters.damping.tail<3>();
  D_pos = rot_base_control * D_pos * rot_base_control.transpose();
  D_rot = rot_base_control * D_rot * rot_base_control.transpose();
  workspace.damping_matrix.setZero();
  workspace.damping_matrix.block<3, 3>(0, 0) = D_pos;
  workspace.damping_matrix.block<3, 3>(3, 3) = D_rot;

  // 2) 使用当前/参考 FT 位姿计算平移与旋转误差。
  Vector6d & pose_error = workspace.pose_error;
  pose_error.head<3>() =
    input.current_ft_transform.translation() - input.reference_ft_transform.translation();
  const Eigen::Matrix3d R_ref = input.reference_ft_transform.rotation();
  const Eigen::Matrix3d R_desired = input.current_ft_transform.rotation();
  const Eigen::Matrix3d R = R_desired * R_ref.transpose();

  workspace.admittance_position_candidate.setIdentity();
  workspace.admittance_position_candidate.translation() = pose_error.head<3>();
  workspace.admittance_position_candidate.linear() = R;

  const Eigen::AngleAxisd angle_axis(R);
  pose_error.tail<3>() = angle_axis.angle() * angle_axis.axis();

  // 3) 读取 previous 中保存的笛卡尔修正速度；4) 外力转入控制系，应用轴选择，再转回 base。
  workspace.force_base = input.wrench_base;
  Vector6d force_control;
  force_control.head<3>() = rot_base_control.transpose() * workspace.force_base.head<3>();
  force_control.tail<3>() = rot_base_control.transpose() * workspace.force_base.tail<3>();
  force_control = force_control.cwiseProduct(parameters.selected_axes);
  workspace.force_base.head<3>() = rot_base_control * force_control.head<3>();
  workspace.force_base.tail<3>() = rot_base_control * force_control.tail<3>();

  // 5) a_a = M^-1 (F - D v_a - K e)
  workspace.cartesian_acceleration = parameters.mass_inv.cwiseProduct(
    workspace.force_base - workspace.damping_matrix * previous.admittance_velocity -
    workspace.stiffness_matrix * pose_error);

  // 6) 调用现有运动学映射得到关节加速度修正。
  // 进入插件前先确认核心自身的中间结果有限，避免把数值错误误判为插件输出错误。
  if (
    !workspace.stiffness_matrix.allFinite() || !workspace.damping_matrix.allFinite() ||
    !workspace.pose_error.allFinite() || !workspace.force_base.allFinite() ||
    !workspace.cartesian_acceleration.allFinite())
  {
    return CoreStatus::NumericalFailure;
  }
  if (!kinematics.cartesian_to_joint(
        input.current_joint_positions, workspace.cartesian_acceleration,
        workspace.joint_acceleration_candidate))
  {
    return CoreStatus::KinematicsFailure;
  }
  // 插件返回成功后，先检查输出尺寸与有限性，再继续使用。
  if (
    workspace.joint_acceleration_candidate.size() != n ||
    !workspace.joint_acceleration_candidate.allFinite())
  {
    return CoreStatus::KinematicsInvalidOutput;
  }

  // 7) 加入现有关节阻尼，使用 previous 的关节速度修正。
  for (Eigen::Index i = 0; i < workspace.joint_acceleration_candidate.size(); ++i)
  {
    workspace.joint_acceleration_candidate[i] -=
      parameters.joint_damping * previous.joint_velocity_offset[i];
  }
  if (!workspace.joint_acceleration_candidate.allFinite())
  {
    return CoreStatus::NumericalFailure;
  }

  // 8) 先积分速度，再积分位置。
  workspace.joint_velocity_candidate =
    previous.joint_velocity_offset + workspace.joint_acceleration_candidate * dt;
  workspace.joint_position_candidate =
    previous.joint_position_offset + workspace.joint_velocity_candidate * dt;
  if (
    !workspace.joint_velocity_candidate.allFinite() ||
    !workspace.joint_position_candidate.allFinite())
  {
    return CoreStatus::NumericalFailure;
  }

  // 9) 映射得到新的笛卡尔修正速度与近似修正加速度。
  if (!kinematics.joint_to_cartesian(
        input.current_joint_positions, workspace.joint_velocity_candidate,
        workspace.admittance_velocity_candidate))
  {
    return CoreStatus::KinematicsFailure;
  }
  if (!workspace.admittance_velocity_candidate.allFinite())
  {
    return CoreStatus::KinematicsInvalidOutput;
  }
  if (!kinematics.joint_to_cartesian(
        input.current_joint_positions, workspace.joint_acceleration_candidate,
        workspace.admittance_acceleration_candidate))
  {
    return CoreStatus::KinematicsFailure;
  }
  if (!workspace.admittance_acceleration_candidate.allFinite())
  {
    return CoreStatus::KinematicsInvalidOutput;
  }

  // 10) 所有结果完整有效后才写入 next/output。
  if (
    !workspace.joint_position_candidate.allFinite() ||
    !workspace.joint_velocity_candidate.allFinite() ||
    !workspace.joint_acceleration_candidate.allFinite() || !workspace.pose_error.allFinite() ||
    !workspace.admittance_velocity_candidate.allFinite() ||
    !workspace.admittance_acceleration_candidate.allFinite() ||
    !workspace.admittance_position_candidate.matrix().allFinite())
  {
    return CoreStatus::NumericalFailure;
  }
  next.joint_position_offset = workspace.joint_position_candidate;
  next.joint_velocity_offset = workspace.joint_velocity_candidate;
  next.admittance_velocity = workspace.admittance_velocity_candidate;

  output.joint_acceleration_offset = workspace.joint_acceleration_candidate;
  output.admittance_acceleration = workspace.admittance_acceleration_candidate;
  output.admittance_position = workspace.admittance_position_candidate;

  return CoreStatus::Ok;
}

}  // namespace admittance_controller
