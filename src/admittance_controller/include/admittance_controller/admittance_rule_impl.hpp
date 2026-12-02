// Copyright (c) 2022, PickNik, Inc.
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
//
/// \authors: Denis Stogl, Andy Zelenak, Paul Gesel

#ifndef ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_IMPL_HPP_
#define ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_IMPL_HPP_

#include "admittance_controller/admittance_rule.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "rclcpp/duration.hpp"
#include "rclcpp/utilities.hpp"

namespace admittance_controller
{

constexpr auto NUM_CARTESIAN_DOF = 6;  // (3 translation + 3 rotation)

/// 变换结构检查：矩阵有限、旋转部分正交且行列式为 +1。
inline bool is_valid_transform(const Eigen::Isometry3d & transform)
{
  if (!transform.matrix().allFinite())
  {
    return false;
  }
  const Eigen::Matrix3d & rotation = transform.rotation();
  const Eigen::Matrix3d orthogonality_error =
    rotation.transpose() * rotation - Eigen::Matrix3d::Identity();
  return orthogonality_error.norm() < 1e-6 && std::abs(rotation.determinant() - 1.0) < 1e-6;
}

/// Configure admittance rule memory for num joints and load kinematics interface
controller_interface::return_type AdmittanceRule::configure(
  const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const size_t num_joints)
{
  num_joints_ = num_joints;

  // initialize memory and values to zero  (non-realtime function)
  reset(num_joints);

  if (parameters_.kinematics.plugin_name.empty())
  {
    RCLCPP_ERROR(
      rclcpp::get_logger("AdmittanceRule"),
      "A differential IK plugin name was not specified in the config file.");
    return controller_interface::return_type::ERROR;
  }

  kinematics_ = std::make_unique<KinematicsAdapter>();
  if (!kinematics_->initialize(
        node->get_node_parameters_interface(), parameters_.kinematics.plugin_package,
        parameters_.kinematics.plugin_name, parameters_.kinematics.tip,
        parameters_.ft_sensor.frame.id))
  {
    RCLCPP_ERROR(
      rclcpp::get_logger("AdmittanceRule"), "Exception while loading the IK plugin '%s': '%s'",
      parameters_.kinematics.plugin_name.c_str(), kinematics_->error_message().c_str());
    return controller_interface::return_type::ERROR;
  }
  // 非实时配置阶段缓存 frame 名称，并预分配状态消息中的字符串容量。
  configured_ft_frame_name_ = kinematics_->ft_frame();
  state_message_.ft_sensor_frame.data = configured_ft_frame_name_;

  return controller_interface::return_type::OK;
}

bool AdmittanceRule::reset_runtime_state_for_hold(const std::vector<double> & hold_reference)
{
  const auto n = static_cast<Eigen::Index>(num_joints_);
  if (
    n <= 0 || hold_reference.size() != num_joints_ ||
    !std::all_of(hold_reference.begin(), hold_reference.end(), [](double value) {
      return std::isfinite(value);
    }) ||
    core_previous_.joint_position_offset.size() != n ||
    core_previous_.joint_velocity_offset.size() != n ||
    core_next_.joint_position_offset.size() != n || core_next_.joint_velocity_offset.size() != n ||
    core_output_.joint_acceleration_offset.size() != n ||
    core_output_candidate_.joint_acceleration_offset.size() != n ||
    core_workspace_.joint_position_candidate.size() != n ||
    core_workspace_.joint_velocity_candidate.size() != n ||
    core_workspace_.joint_acceleration_candidate.size() != n ||
    core_input_.current_joint_positions.size() != n ||
    reference_joint_positions_.size() != n)
  {
    return false;
  }

  // 只清运行状态，不碰参数快照、参数版本或已分配缓冲的尺寸。
  core_previous_.joint_position_offset.setZero();
  core_previous_.joint_velocity_offset.setZero();
  core_previous_.admittance_velocity.setZero();
  core_next_.joint_position_offset.setZero();
  core_next_.joint_velocity_offset.setZero();
  core_next_.admittance_velocity.setZero();
  core_output_.joint_acceleration_offset.setZero();
  core_output_.admittance_acceleration.setZero();
  core_output_.admittance_position.setIdentity();
  core_output_candidate_.joint_acceleration_offset.setZero();
  core_output_candidate_.admittance_acceleration.setZero();
  core_output_candidate_.admittance_position.setIdentity();
  core_workspace_.joint_position_candidate.setZero();
  core_workspace_.joint_velocity_candidate.setZero();
  core_workspace_.joint_acceleration_candidate.setZero();
  core_workspace_.admittance_position_candidate.setIdentity();
  core_input_.current_joint_positions.setZero();
  core_input_.current_ft_transform.setIdentity();
  core_input_.reference_ft_transform.setIdentity();
  core_input_.rot_base_control.setIdentity();
  core_input_.wrench_base.setZero();
  // 名义参考与保持终点一致；积分修正为零，所以恢复后的第一份候选就是 q_hold。
  for (size_t i = 0; i < num_joints_; ++i)
  {
    reference_joint_positions_[static_cast<Eigen::Index>(i)] = hold_reference[i];
  }
  wrench_processor_.reset();

  candidate_valid_ = false;
  candidate_cycle_ = 0;
  filter_success_cycle_ = 0;
  integration_commit_cycle_ = 0;
  last_fault_reason_ = StopReason::None;
  last_fault_detail_ = FaultDetail{};
  return true;
}

controller_interface::return_type AdmittanceRule::reset(const size_t num_joints)
{
  // reset state message fields
  state_message_.joint_state.name.assign(num_joints, "");
  state_message_.joint_state.position.assign(num_joints, 0);
  state_message_.joint_state.velocity.assign(num_joints, 0);
  state_message_.joint_state.effort.assign(num_joints, 0);
  for (size_t i = 0; i < parameters_.joints.size(); ++i)
  {
    state_message_.joint_state.name = parameters_.joints;
  }
  state_message_.mass.data.resize(NUM_CARTESIAN_DOF, 0.0);
  state_message_.selected_axes.data.resize(NUM_CARTESIAN_DOF, 0);
  state_message_.damping.data.resize(NUM_CARTESIAN_DOF, 0);
  state_message_.stiffness.data.resize(NUM_CARTESIAN_DOF, 0);
  state_message_.wrench_base.header.frame_id = parameters_.kinematics.base;
  state_message_.admittance_velocity.header.frame_id = parameters_.kinematics.base;
  state_message_.admittance_acceleration.header.frame_id = parameters_.kinematics.base;

  // reset core and force processing state
  core_previous_.reset(num_joints);
  core_next_.reset(num_joints);
  core_output_.reset(num_joints);
  core_output_candidate_.reset(num_joints);
  core_workspace_.reset(num_joints);
  wrench_processor_.reset();
  last_fault_reason_ = StopReason::None;
  last_fault_detail_ = FaultDetail{};
  candidate_valid_ = false;
  candidate_cycle_ = 0;
  cycle_counter_ = 0;
  filter_success_cycle_ = 0;
  integration_commit_cycle_ = 0;
  parameter_version_ = 0;
  core_input_ = AdmittanceInput();
  core_input_.current_joint_positions =
    Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_joints));
  reference_joint_positions_ = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(num_joints));

  // reset transforms and rotations（Eigen 默认构造不置零，显式设为 identity）
  admittance_transforms_ = AdmittanceTransforms();
  admittance_transforms_.ref_base_ft_.setIdentity();
  admittance_transforms_.base_ft_.setIdentity();
  admittance_transforms_.base_control_.setIdentity();
  admittance_transforms_.base_tip_.setIdentity();
  admittance_transforms_.base_cog_.setIdentity();
  admittance_transforms_.world_base_.setIdentity();

  // load/initialize Eigen types from parameters
  apply_parameters_update();

  return controller_interface::return_type::OK;
}

void AdmittanceRule::apply_parameters_update()
{
  if (parameter_handler_->is_old(parameters_))
  {
    parameters_ = parameter_handler_->get_params();
    ++parameter_version_;
    // 参数版本变化：旧候选不得跨版本提交；正式积分/输出与滤波记忆保持不变。
    candidate_valid_ = false;
    candidate_cycle_ = 0;
  }

  // ROS 参数 -> 核心数值参数
  AdmittanceParameters core_parameters;
  vec_to_eigen(parameters_.admittance.stiffness, core_parameters.stiffness);
  vec_to_eigen(parameters_.admittance.selected_axes, core_parameters.selected_axes);
  for (size_t i = 0; i < NUM_CARTESIAN_DOF; ++i)
  {
    auto idx = static_cast<Eigen::Index>(i);
    core_parameters.mass_inv[idx] = 1.0 / parameters_.admittance.mass[i];
    // D_i = 2 ζ_i sqrt(M_i K_i)，沿用既有参数换算。
    core_parameters.damping[idx] =
      parameters_.admittance.damping_ratio[i] * 2 *
      sqrt(parameters_.admittance.mass[i] * core_parameters.stiffness[idx]);
  }
  core_parameters.joint_damping = parameters_.admittance.joint_damping;

  // 参数更新只替换数值参数，不触碰 core_previous_、core_next_、
  // core_output_、core_output_candidate_ 或 WrenchProcessor 的滤波记忆。
  // 参数更新 != 积分/滤波状态重置。
  core_parameters_ = core_parameters;

  // 候选接受阈值：数组非空时优先使用数组；为空时把旧标量展开到全部关节。
  // 数组长度、有限性与符号在配置阶段由控制器校验；运行中参数变化同样整份接受或拒绝，
  // 不会出现部分关节使用新值、部分关节仍用旧值的情况。
  if (limit_snapshot_.max_position_offset.size() != num_joints_)
  {
    limit_snapshot_.max_position_offset.assign(num_joints_, 0.0);
    limit_snapshot_.max_velocity_offset.assign(num_joints_, 0.0);
    limit_snapshot_.max_acceleration_offset.assign(num_joints_, 0.0);
  }
  limit_snapshot_.position_offset_enabled =
    parameters_.admittance.enable_joint_position_offset_limit;
  limit_snapshot_.velocity_offset_enabled =
    parameters_.admittance.enable_joint_velocity_offset_limit;
  limit_snapshot_.acceleration_offset_enabled =
    parameters_.admittance.enable_joint_acceleration_offset_limit;

  const auto resolve_joint_limit = [&](const std::vector<double> & array, double scalar,
                                       std::vector<double> & resolved,
                                       const char * parameter_name) -> bool {
    if (!array.empty())
    {
      if (array.size() != num_joints_)
      {
        if (!joint_limit_error_logged_)
        {
          RCLCPP_ERROR(
            rclcpp::get_logger("AdmittanceRule"),
            "参数 '%s' 长度为 %zu，但受控关节数为 %zu；整份限值参数不予使用",
            parameter_name, array.size(), num_joints_);
        }
        return false;
      }
      for (size_t i = 0; i < array.size(); ++i)
      {
        if (!std::isfinite(array[i]) || array[i] <= 0.0)
        {
          if (!joint_limit_error_logged_)
          {
            RCLCPP_ERROR(
              rclcpp::get_logger("AdmittanceRule"),
              "参数 '%s' 第 %zu 项必须为有限正数（当前 %g）；整份限值参数不予使用",
              parameter_name, i, array[i]);
          }
          return false;
        }
      }
      std::copy(array.begin(), array.end(), resolved.begin());
      return true;
    }
    const double value = scalar > 0.0 ? scalar : 0.0;
    std::fill(resolved.begin(), resolved.end(), value);
    return true;
  };

  joint_limit_parameters_valid_ =
    resolve_joint_limit(
      parameters_.admittance.max_joint_position_offset_array,
      parameters_.admittance.max_joint_position_offset,
      limit_snapshot_.max_position_offset,
      "admittance.max_joint_position_offset_array") &&
    resolve_joint_limit(
      parameters_.admittance.max_joint_velocity_offset_array,
      parameters_.admittance.max_joint_velocity_offset,
      limit_snapshot_.max_velocity_offset,
      "admittance.max_joint_velocity_offset_array") &&
    resolve_joint_limit(
      parameters_.admittance.max_joint_acceleration_offset_array,
      parameters_.admittance.max_joint_acceleration_offset,
      limit_snapshot_.max_acceleration_offset,
      "admittance.max_joint_acceleration_offset_array");
  if (joint_limit_parameters_valid_)
  {
    joint_limit_error_logged_ = false;
  }
  else
  {
    joint_limit_error_logged_ = true;
  }
  // 控制周期范围：0 表示不启用对应边界。
  min_control_period_ = parameters_.control_period.min;
  max_control_period_ = parameters_.control_period.max;

  // ROS 参数 -> 力处理数值参数
  WrenchProcessorParameters wrench_parameters;
  wrench_parameters.end_effector_weight.setZero();
  wrench_parameters.end_effector_weight[2] = -parameters_.gravity_compensation.CoG.force;
  vec_to_eigen(parameters_.gravity_compensation.CoG.pos, wrench_parameters.cog_pos);
  wrench_parameters.filter_coefficient = parameters_.ft_sensor.filter_coefficient;
  wrench_processor_.set_parameters(wrench_parameters);

  // ft_sensor.frame.id 是结构参数：仅在 configure()/重新配置时传给适配器。
  // 运行中改它不会热更新映射坐标系；需要重新配置控制器。
}

bool AdmittanceRule::get_all_transforms(
  const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
  const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state)
{
  if (!kinematics_ || !kinematics_->ready())
  {
    return false;
  }

  // 正运动学与增量映射必须使用同一个配置期 FT frame。
  const std::string & ft_frame = kinematics_->ft_frame();

  vec_to_eigen(current_joint_state.positions, core_input_.current_joint_positions);
  vec_to_eigen(reference_joint_state.positions, reference_joint_positions_);

  // get reference transforms
  bool success = kinematics_->calculate_link_transform(
    ft_frame, reference_joint_positions_, admittance_transforms_.ref_base_ft_);

  // get transforms at current configuration
  success &= kinematics_->calculate_link_transform(
    ft_frame, core_input_.current_joint_positions, admittance_transforms_.base_ft_);
  success &= kinematics_->calculate_link_transform(
    parameters_.kinematics.tip, core_input_.current_joint_positions,
    admittance_transforms_.base_tip_);
  // 模型根不是 base_link 时，KDL 链内查不到 fixed_world_frame；
  // 此时使用外部节点发布的 T_world_base（base_link ← 模型根）。
  if (use_external_world_transform_)
  {
    admittance_transforms_.world_base_ = external_world_transform_;
  }
  else
  {
    success &= kinematics_->calculate_link_transform(
      parameters_.fixed_world_frame.frame.id, core_input_.current_joint_positions,
      admittance_transforms_.world_base_);
  }
  success &= kinematics_->calculate_link_transform(
    parameters_.gravity_compensation.frame.id, core_input_.current_joint_positions,
    admittance_transforms_.base_cog_);
  success &= kinematics_->calculate_link_transform(
    parameters_.control.frame.id, core_input_.current_joint_positions,
    admittance_transforms_.base_control_);

  return success;
}

// 准备本周期候选：变换、滤波、核心计算与候选命令组装。不提交正式状态。
StopReason AdmittanceRule::prepare_candidate(
  const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
  const geometry_msgs::msg::Wrench & measured_wrench,
  const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state,
  const rclcpp::Duration & period,
  trajectory_msgs::msg::JointTrajectoryPoint & candidate_joint_states)
{
  const double dt = period.seconds();

  // 新周期开始：上一周期候选立即失效；本周期候选必须在完整计算成功后才能重新置位。
  ++cycle_counter_;
  candidate_valid_ = false;
  candidate_cycle_ = 0;

  // 每个周期都先清除上周期的故障原因与细节；失败路径会重新记录本周期内容。
  last_fault_reason_ = StopReason::None;
  last_fault_detail_ = FaultDetail{};

  // 参数刷新由控制器每周期显式调用 apply_parameters_update() 一次，确保正常、停止、
  // 恢复分支使用同一份快照；准备候选本身不再隐式刷新参数。

  // A1：周期必须有限且大于 0；配置的范围 0 表示不启用。
  if (
    !std::isfinite(dt) || dt <= 0.0 || (min_control_period_ > 0.0 && dt < min_control_period_) ||
    (max_control_period_ > 0.0 && dt > max_control_period_))
  {
    double limit = 0.0;
    if (min_control_period_ > 0.0 && dt < min_control_period_)
    {
      limit = min_control_period_;
    }
    else if (max_control_period_ > 0.0 && dt > max_control_period_)
    {
      limit = max_control_period_;
    }
    return record_fault(StopReason::PeriodAnomaly, -1, -1, dt, limit);
  }

  // A5：参数在每周期开始时校验一次；本周期准备与提交使用同一份快照。
  if (!joint_limit_parameters_valid_)
  {
    return record_fault(StopReason::InvalidInput);
  }
  if (
    !core_parameters_.mass_inv.allFinite() || !core_parameters_.damping.allFinite() ||
    !core_parameters_.stiffness.allFinite() || !core_parameters_.selected_axes.allFinite() ||
    !(core_parameters_.mass_inv.array() > 0.0).all() ||
    !std::isfinite(core_parameters_.joint_damping))
  {
    return record_fault(StopReason::InvalidInput);
  }

  // A2：核心实际需要的是当前关节位置和参考位置/速度/加速度；尺寸与有限性必须正确。
  // 未配置的可选状态接口不在这里判为故障。
  if (
    current_joint_state.positions.size() != num_joints_ ||
    reference_joint_state.positions.size() != num_joints_ ||
    reference_joint_state.velocities.size() != num_joints_ ||
    reference_joint_state.accelerations.size() != num_joints_)
  {
    return record_fault(StopReason::InvalidInput);
  }
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (!std::isfinite(current_joint_state.positions[i]))
    {
      return record_fault(
        StopReason::InvalidInput, static_cast<int>(i), -1, current_joint_state.positions[i]);
    }
    if (!std::isfinite(reference_joint_state.positions[i]))
    {
      return record_fault(
        StopReason::InvalidInput, static_cast<int>(i), -1, reference_joint_state.positions[i]);
    }
    if (!std::isfinite(reference_joint_state.velocities[i]))
    {
      return record_fault(
        StopReason::InvalidInput, static_cast<int>(i), -1, reference_joint_state.velocities[i]);
    }
    if (!std::isfinite(reference_joint_state.accelerations[i]))
    {
      return record_fault(
        StopReason::InvalidInput, static_cast<int>(i), -1, reference_joint_state.accelerations[i]);
    }
  }

  // A3：原始 FT 六维量必须有限；不能依赖后续零力替换。
  Vector6d measured;
  measured << measured_wrench.force.x, measured_wrench.force.y, measured_wrench.force.z,
    measured_wrench.torque.x, measured_wrench.torque.y, measured_wrench.torque.z;
  for (Eigen::Index component = 0; component < 6; ++component)
  {
    if (!std::isfinite(measured[component]))
    {
      return record_fault(
        StopReason::InvalidInput, -1, static_cast<int>(component), measured[component]);
    }
  }

  // 变换失败时立即停止本周期：不处理力、不更新滤波记忆、不调用核心。
  // 保持还是减速由外层执行策略决定；记录原因不等于机械臂已经停止。
  // 失败时不写候选命令；buffer 中残留的旧值一律不可用。
  if (!get_all_transforms(current_joint_state, reference_joint_state))
  {
    return record_fault(StopReason::KinematicsFailure);
  }

  // A4：变换数值与旋转结构必须有效，不能只相信查询成功。
  if (
    !is_valid_transform(admittance_transforms_.ref_base_ft_) ||
    !is_valid_transform(admittance_transforms_.base_ft_) ||
    !is_valid_transform(admittance_transforms_.base_tip_) ||
    !is_valid_transform(admittance_transforms_.base_cog_) ||
    !is_valid_transform(admittance_transforms_.base_control_) ||
    !is_valid_transform(admittance_transforms_.world_base_))
  {
    return record_fault(StopReason::InvalidInput);
  }

  // 传感器系 -> world 系旋转，以及 CoG 系 -> world 系旋转。
  const Eigen::Matrix3d rot_world_sensor =
    admittance_transforms_.world_base_.rotation() * admittance_transforms_.base_ft_.rotation();
  const Eigen::Matrix3d rot_world_cog =
    admittance_transforms_.world_base_.rotation() * admittance_transforms_.base_cog_.rotation();

  // world_base_.rotation() 是 base -> world；处理器内部转置得到 world -> base。
  // 测量/变换非有限时不提交滤波记忆，本周期不进入积分。
  if (!wrench_processor_.process(
        measured, rot_world_sensor, rot_world_cog, admittance_transforms_.world_base_.rotation()))
  {
    return record_fault(StopReason::InvalidInput);
  }
  // 滤波提交独立于积分提交；记录它所属的周期，便于诊断两者来自不同最后成功周期。
  filter_success_cycle_ = cycle_counter_;

  // 当前/参考 FT 位姿由 get_all_transforms() 已经算好，核心不再重复查询同一变换。
  core_input_.current_ft_transform = admittance_transforms_.base_ft_;
  core_input_.reference_ft_transform = admittance_transforms_.ref_base_ft_;
  core_input_.wrench_base = wrench_processor_.wrench_base();
  core_input_.rot_base_control = admittance_transforms_.base_control_.rotation();

  // 核心只写候选缓冲 core_next_ / core_output_candidate_；正式 core_previous_ 只读。
  const CoreStatus core_status = AdmittanceCore::step(
    core_parameters_, core_input_, core_previous_, *kinematics_, dt, core_next_,
    core_output_candidate_, core_workspace_);

  // 核心失败时不使用候选缓冲，也不提交积分状态；滤波记忆保持本周期已推进的值。
  // 状态码区分“插件返回失败”“插件成功但输出无效”和“核心数值结果无效”。
  if (core_status != CoreStatus::Ok)
  {
    switch (core_status)
    {
      case CoreStatus::InvalidInput:
        return record_fault(StopReason::InvalidInput);
      case CoreStatus::KinematicsFailure:
        return record_fault(StopReason::KinematicsFailure);
      case CoreStatus::KinematicsInvalidOutput:
        return record_fault(StopReason::KinematicsInvalidOutput);
      case CoreStatus::NumericalFailure:
        return record_fault(StopReason::NumericalFailure);
      case CoreStatus::Ok:
        break;
    }
  }

  // 候选计算完整成功：记录有效性及所属周期。此时仍未提交，正式状态保持不变。
  candidate_valid_ = true;
  candidate_cycle_ = cycle_counter_;

  // 候选接受检查：只拒绝，不裁剪。失败时正式积分状态与输出快照都保持不变。
  const FaultDetail candidate_detail =
    evaluate_candidate(core_next_, core_output_candidate_, dt, limit_snapshot_);
  if (candidate_detail.reason != StopReason::None)
  {
    // 丢弃候选：正式状态不变，候选有效性立即清除。
    candidate_valid_ = false;
    candidate_cycle_ = 0;
    last_fault_detail_ = candidate_detail;
    last_fault_reason_ = candidate_detail.reason;
    return last_fault_reason_;
  }

  // 组装候选命令：只读取本周期候选缓冲，不读取正式 core_previous_/core_output_。
  // 失败时不执行到这里，候选命令保持调用方原值并视为不可用。
  for (size_t i = 0; i < num_joints_; ++i)
  {
    auto idx = static_cast<Eigen::Index>(i);
    candidate_joint_states.positions[i] =
      reference_joint_state.positions[i] + core_next_.joint_position_offset[idx];
    candidate_joint_states.velocities[i] =
      reference_joint_state.velocities[i] + core_next_.joint_velocity_offset[idx];
    candidate_joint_states.accelerations[i] =
      reference_joint_state.accelerations[i] +
      core_output_candidate_.joint_acceleration_offset[idx];
  }

  // C1：组装后的候选命令也必须有限；否则整周期拒绝。
  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (
      !std::isfinite(candidate_joint_states.positions[i]) ||
      !std::isfinite(candidate_joint_states.velocities[i]) ||
      !std::isfinite(candidate_joint_states.accelerations[i]))
    {
      candidate_valid_ = false;
      candidate_cycle_ = 0;
      double value = candidate_joint_states.positions[i];
      if (!std::isfinite(candidate_joint_states.velocities[i]))
      {
        value = candidate_joint_states.velocities[i];
      }
      if (!std::isfinite(candidate_joint_states.accelerations[i]))
      {
        value = candidate_joint_states.accelerations[i];
      }
      return record_fault(StopReason::InvalidInput, static_cast<int>(i), -1, value);
    }
  }

  return StopReason::None;
}

void AdmittanceRule::discard_candidate()
{
  // 只清除候选有效标记；core_previous_ / core_output_ 保持不变。
  candidate_valid_ = false;
  candidate_cycle_ = 0;
}

FaultDetail AdmittanceRule::evaluate_candidate(
  const AdmittanceMemory & candidate, const AdmittanceOutput & output, double dt,
  const AdmittanceLimitSnapshot & limits) const
{
  // 检查入口只读：不修改 candidate/output，不提交积分，不写命令历史。
  // 输入类错误的 status=InputError；约束违反的 status=ConstraintViolation，
  // 并记录关节、约束类型、实际值与允许范围。
  const auto input_error = [](int joint, int component, double value) {
    FaultDetail detail{StopReason::InvalidInput, joint, component, value, 0.0};
    detail.status = CheckStatus::InputError;
    return detail;
  };
  const auto constraint_violation =
    [](ConstraintType type, int joint, double value, double limit) {
      FaultDetail detail{StopReason::AdmittanceLimit, joint, -1, value, limit};
      detail.status = CheckStatus::ConstraintViolation;
      detail.constraint = type;
      detail.allowed_lower = -limit;
      detail.allowed_upper = limit;
      return detail;
    };

  // dt 由调用方显式传入；本轮接受/拒绝不依赖其数值，A1 已在准备阶段校验。
  // 这里仍拒绝非有限或非正的 dt，避免直接调用检查接口时静默接受无效周期。
  if (!std::isfinite(dt) || dt <= 0.0)
  {
    return input_error(-1, -1, dt);
  }

  // 尺寸必须与受控关节数和六维量一致，否则按输入错误拒绝。
  if (
    limits.max_position_offset.size() != num_joints_ ||
    limits.max_velocity_offset.size() != num_joints_ ||
    limits.max_acceleration_offset.size() != num_joints_ ||
    candidate.joint_position_offset.size() != static_cast<Eigen::Index>(num_joints_) ||
    candidate.joint_velocity_offset.size() != static_cast<Eigen::Index>(num_joints_) ||
    output.joint_acceleration_offset.size() != static_cast<Eigen::Index>(num_joints_) ||
    candidate.admittance_velocity.size() != NUM_CARTESIAN_DOF ||
    output.admittance_acceleration.size() != NUM_CARTESIAN_DOF)
  {
    return input_error(-1, -1, 0.0);
  }

  // 非有限候选一律拒绝：不把 NaN/Inf 写入正式状态或命令，并记录首个出错位置。
  for (Eigen::Index i = 0; i < candidate.joint_position_offset.size(); ++i)
  {
    if (!std::isfinite(candidate.joint_position_offset[i]))
    {
      return input_error(static_cast<int>(i), -1, candidate.joint_position_offset[i]);
    }
  }
  for (Eigen::Index i = 0; i < candidate.joint_velocity_offset.size(); ++i)
  {
    if (!std::isfinite(candidate.joint_velocity_offset[i]))
    {
      return input_error(static_cast<int>(i), -1, candidate.joint_velocity_offset[i]);
    }
  }
  for (Eigen::Index i = 0; i < candidate.admittance_velocity.size(); ++i)
  {
    if (!std::isfinite(candidate.admittance_velocity[i]))
    {
      return input_error(-1, static_cast<int>(i), candidate.admittance_velocity[i]);
    }
  }
  for (Eigen::Index i = 0; i < output.joint_acceleration_offset.size(); ++i)
  {
    if (!std::isfinite(output.joint_acceleration_offset[i]))
    {
      return input_error(static_cast<int>(i), -1, output.joint_acceleration_offset[i]);
    }
  }
  for (Eigen::Index i = 0; i < output.admittance_acceleration.size(); ++i)
  {
    if (!std::isfinite(output.admittance_acceleration[i]))
    {
      return input_error(-1, static_cast<int>(i), output.admittance_acceleration[i]);
    }
  }
  if (!output.admittance_position.matrix().allFinite())
  {
    return input_error(-1, -1, 0.0);
  }

  // 固定优先级：OffsetPosition → OffsetVelocity → OffsetAcceleration；
  // 同一类内按关节索引升序，保证多项违反时结果可复现。
  // 超限拒绝：整周期不接受候选，不裁剪、不做抗积分饱和。
  if (limits.position_offset_enabled)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      const double limit = limits.max_position_offset[i];
      if (limit <= 0.0)
      {
        continue;
      }
      const double value =
        std::abs(candidate.joint_position_offset[static_cast<Eigen::Index>(i)]);
      if (value > limit)
      {
        return constraint_violation(ConstraintType::OffsetPosition, static_cast<int>(i), value,
                                    limit);
      }
    }
  }
  if (limits.velocity_offset_enabled)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      const double limit = limits.max_velocity_offset[i];
      if (limit <= 0.0)
      {
        continue;
      }
      const double value =
        std::abs(candidate.joint_velocity_offset[static_cast<Eigen::Index>(i)]);
      if (value > limit)
      {
        return constraint_violation(ConstraintType::OffsetVelocity, static_cast<int>(i), value,
                                    limit);
      }
    }
  }
  if (limits.acceleration_offset_enabled)
  {
    for (size_t i = 0; i < num_joints_; ++i)
    {
      const double limit = limits.max_acceleration_offset[i];
      if (limit <= 0.0)
      {
        continue;
      }
      const double value =
        std::abs(output.joint_acceleration_offset[static_cast<Eigen::Index>(i)]);
      if (value > limit)
      {
        return constraint_violation(ConstraintType::OffsetAcceleration, static_cast<int>(i),
                                    value, limit);
      }
    }
  }

  return FaultDetail{};
}

StopReason AdmittanceRule::record_fault(
  StopReason reason, int joint, int component, double value, double limit)
{
  last_fault_detail_ = FaultDetail{};
  last_fault_detail_.reason = reason;
  last_fault_detail_.joint = joint;
  last_fault_detail_.component = component;
  last_fault_detail_.value = value;
  last_fault_detail_.limit = limit;
  last_fault_detail_.status = check_status_for_reason(reason);
  // 周期范围类约束：把允许范围记录在上下界中，便于诊断。
  if (reason == StopReason::PeriodAnomaly && limit > 0.0)
  {
    last_fault_detail_.allowed_lower = 0.0;
    last_fault_detail_.allowed_upper = limit;
  }
  last_fault_reason_ = reason;
  return reason;
}

bool AdmittanceRule::commit_candidate()
{
  // 只接受本周期刚完成计算且尚未清除的候选。
  if (!candidate_valid_ || candidate_cycle_ != cycle_counter_)
  {
    return false;
  }

  core_previous_ = core_next_;
  core_output_ = core_output_candidate_;
  integration_commit_cycle_ = cycle_counter_;

  // 提交后候选不再是“待提交”状态。
  candidate_valid_ = false;
  candidate_cycle_ = 0;
  return true;
}

const control_msgs::msg::AdmittanceControllerState & AdmittanceRule::get_controller_state()
{
  // 只读取正式 core_previous_/core_output_；候选与临时缓冲不会进入状态消息。
  // 注意：滤波状态（WrenchProcessor）与运动积分状态可能分别来自不同的最后成功周期。
  // 以适配器配置期确定的 FT frame 为准；未配置时回退到当前参数。
  // 配置期已缓存；不再在控制周期内构造临时 std::string。
  const std::string & configured_ft_frame = configured_ft_frame_name_;
  const auto & core_parameters = core_parameters_;
  const auto & memory = core_previous_;
  const auto & output = core_output_;
  for (size_t i = 0; i < NUM_CARTESIAN_DOF; ++i)
  {
    auto idx = static_cast<Eigen::Index>(i);
    state_message_.stiffness.data[i] = core_parameters.stiffness[idx];
    state_message_.damping.data[i] = core_parameters.damping[idx];
    state_message_.selected_axes.data[i] = static_cast<bool>(core_parameters.selected_axes[idx]);
    state_message_.mass.data[i] = parameters_.admittance.mass[i];
  }

  for (size_t i = 0; i < parameters_.joints.size(); ++i)
  {
    auto idx = static_cast<Eigen::Index>(i);
    state_message_.joint_state.name[i] = parameters_.joints[i];
    state_message_.joint_state.position[i] = memory.joint_position_offset[idx];
    state_message_.joint_state.velocity[i] = memory.joint_velocity_offset[idx];
    state_message_.joint_state.effort[i] = output.joint_acceleration_offset[idx];
  }

  const Vector6d & wrench_base = wrench_processor_.wrench_base();
  state_message_.wrench_base.wrench.force.x = wrench_base[0];
  state_message_.wrench_base.wrench.force.y = wrench_base[1];
  state_message_.wrench_base.wrench.force.z = wrench_base[2];
  state_message_.wrench_base.wrench.torque.x = wrench_base[3];
  state_message_.wrench_base.wrench.torque.y = wrench_base[4];
  state_message_.wrench_base.wrench.torque.z = wrench_base[5];

  const Vector6d & admittance_velocity = memory.admittance_velocity;
  state_message_.admittance_velocity.twist.linear.x = admittance_velocity[0];
  state_message_.admittance_velocity.twist.linear.y = admittance_velocity[1];
  state_message_.admittance_velocity.twist.linear.z = admittance_velocity[2];
  state_message_.admittance_velocity.twist.angular.x = admittance_velocity[3];
  state_message_.admittance_velocity.twist.angular.y = admittance_velocity[4];
  state_message_.admittance_velocity.twist.angular.z = admittance_velocity[5];

  const Vector6d & admittance_acceleration = output.admittance_acceleration;
  state_message_.admittance_acceleration.twist.linear.x = admittance_acceleration[0];
  state_message_.admittance_acceleration.twist.linear.y = admittance_acceleration[1];
  state_message_.admittance_acceleration.twist.linear.z = admittance_acceleration[2];
  state_message_.admittance_acceleration.twist.angular.x = admittance_acceleration[3];
  state_message_.admittance_acceleration.twist.angular.y = admittance_acceleration[4];
  state_message_.admittance_acceleration.twist.angular.z = admittance_acceleration[5];

  state_message_.admittance_position = tf2::eigenToTransform(output.admittance_position);
  state_message_.admittance_position.header.frame_id = parameters_.kinematics.base;
  state_message_.admittance_position.child_frame_id = "admittance_offset";

  state_message_.ref_trans_base_ft = tf2::eigenToTransform(admittance_transforms_.ref_base_ft_);
  state_message_.ref_trans_base_ft.header.frame_id = parameters_.kinematics.base;
  state_message_.ref_trans_base_ft.child_frame_id = configured_ft_frame;

  Eigen::Quaterniond quat(admittance_transforms_.base_control_.rotation());
  state_message_.rot_base_control.w = quat.w();
  state_message_.rot_base_control.x = quat.x();
  state_message_.rot_base_control.y = quat.y();
  state_message_.rot_base_control.z = quat.z();

  // 字符串容量已在配置阶段预分配；稳态赋值不重新分配。
  state_message_.ft_sensor_frame.data = configured_ft_frame;

  return state_message_;
}

template <typename T1, typename T2>
void AdmittanceRule::vec_to_eigen(const std::vector<T1> & data, T2 & matrix)
{
  for (auto col = 0; col < matrix.cols(); col++)
  {
    for (auto row = 0; row < matrix.rows(); row++)
    {
      matrix(row, col) = data[static_cast<size_t>(row + col * matrix.rows())];
    }
  }
}

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_IMPL_HPP_
