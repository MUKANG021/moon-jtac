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
#include <string>
#include <vector>

#include "admittance_controller/kinematics_contract.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/utilities.hpp"

namespace admittance_controller
{
namespace
{
constexpr auto kNumCartesianDof = 6;

void copy_array(const std::vector<double> & source, std::vector<double> & destination)
{
  if (destination.size() != source.size())
  {
    destination.assign(source.begin(), source.end());
  }
  else
  {
    std::copy(source.begin(), source.end(), destination.begin());
  }
}

void fill_runtime_parameters(
  const admittance_controller::Params & parameters,
  AdmittanceRuntimeParameters & runtime_parameters)
{
  // ROS 参数 -> 核心数值参数
  for (std::size_t i = 0; i < kNumCartesianDof; ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    runtime_parameters.core.mass_inv[idx] = 1.0 / parameters.admittance.mass[i];
    runtime_parameters.core.stiffness[idx] = parameters.admittance.stiffness[i];
    runtime_parameters.core.damping[idx] =
      parameters.admittance.damping_ratio[i] * 2 *
      sqrt(parameters.admittance.mass[i] * runtime_parameters.core.stiffness[idx]);
    runtime_parameters.core.selected_axes[idx] =
      parameters.admittance.selected_axes[i] ? 1.0 : 0.0;
  }
  runtime_parameters.core.joint_damping = parameters.admittance.joint_damping;

  // ROS 参数 -> 修正限值原始输入；解析规则在纯运行层。
  copy_array(
    parameters.admittance.max_joint_position_offset_array,
    runtime_parameters.limits.max_position_offset_array);
  runtime_parameters.limits.max_position_offset =
    parameters.admittance.max_joint_position_offset;
  runtime_parameters.limits.position_offset_enabled =
    parameters.admittance.enable_joint_position_offset_limit;
  copy_array(
    parameters.admittance.max_joint_velocity_offset_array,
    runtime_parameters.limits.max_velocity_offset_array);
  runtime_parameters.limits.max_velocity_offset =
    parameters.admittance.max_joint_velocity_offset;
  runtime_parameters.limits.velocity_offset_enabled =
    parameters.admittance.enable_joint_velocity_offset_limit;
  copy_array(
    parameters.admittance.max_joint_acceleration_offset_array,
    runtime_parameters.limits.max_acceleration_offset_array);
  runtime_parameters.limits.max_acceleration_offset =
    parameters.admittance.max_joint_acceleration_offset;
  runtime_parameters.limits.acceleration_offset_enabled =
    parameters.admittance.enable_joint_acceleration_offset_limit;

  // ROS 参数 -> 力处理数值参数
  runtime_parameters.wrench.end_effector_weight.setZero();
  runtime_parameters.wrench.end_effector_weight[2] =
    -parameters.gravity_compensation.CoG.force;
  for (std::size_t i = 0; i < 3; ++i)
  {
    runtime_parameters.wrench.cog_pos[static_cast<Eigen::Index>(i)] =
      parameters.gravity_compensation.CoG.pos[i];
  }
  runtime_parameters.wrench.filter_coefficient =
    parameters.ft_sensor.filter_coefficient;

  runtime_parameters.min_control_period = parameters.control_period.min;
  runtime_parameters.max_control_period = parameters.control_period.max;
}
}  // namespace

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

  KinematicsFrameSet frames;
  frames.ft = parameters_.ft_sensor.frame.id;
  frames.tip = parameters_.kinematics.tip;
  frames.control = parameters_.control.frame.id;
  frames.cog = parameters_.gravity_compensation.frame.id;
  frames.world_base = parameters_.fixed_world_frame.frame.id;

  KinematicsModelIdentity identity;
  identity.plugin_package = parameters_.kinematics.plugin_package;
  identity.plugin_name = parameters_.kinematics.plugin_name;
  identity.inverse_strategy = "kdl";

  kinematics_ = std::make_unique<RosKdlKinematicsModel>();
  if (!kinematics_->initialize(
        node->get_node_parameters_interface(), frames, identity))
  {
    RCLCPP_ERROR(
      rclcpp::get_logger("AdmittanceRule"), "Exception while loading the IK plugin '%s': '%s'",
      parameters_.kinematics.plugin_name.c_str(), kinematics_->error_message().c_str());
    return controller_interface::return_type::ERROR;
  }
  // 非实时配置阶段缓存 frame 名称，并预分配状态消息中的字符串容量。
  configured_ft_frame_name_ = kinematics_->frames().ft;
  state_message_.ft_sensor_frame.data = configured_ft_frame_name_;

  return controller_interface::return_type::OK;
}

bool AdmittanceRule::reset_runtime_state_for_hold(
  const std::vector<double> & hold_reference)
{
  return runtime_.reset_for_hold(hold_reference);
}

controller_interface::return_type AdmittanceRule::reset(const size_t num_joints)
{
  num_joints_ = num_joints;

  // reset state message fields
  state_message_.joint_state.name.assign(num_joints, "");
  state_message_.joint_state.position.assign(num_joints, 0);
  state_message_.joint_state.velocity.assign(num_joints, 0);
  state_message_.joint_state.effort.assign(num_joints, 0);
  for (size_t i = 0; i < parameters_.joints.size(); ++i)
  {
    state_message_.joint_state.name = parameters_.joints;
  }
  state_message_.mass.data.resize(kNumCartesianDof, 0.0);
  state_message_.selected_axes.data.resize(kNumCartesianDof, 0);
  state_message_.damping.data.resize(kNumCartesianDof, 0);
  state_message_.stiffness.data.resize(kNumCartesianDof, 0);
  state_message_.wrench_base.header.frame_id = parameters_.kinematics.base;
  state_message_.admittance_velocity.header.frame_id = parameters_.kinematics.base;
  state_message_.admittance_acceleration.header.frame_id = parameters_.kinematics.base;

  // 纯运行层重新分配全部动态缓冲并清零。
  runtime_.reset(num_joints);

  runtime_parameters_ = AdmittanceRuntimeParameters();
  runtime_input_ = AdmittanceRuntimeInput();
  const auto n = static_cast<Eigen::Index>(num_joints);
  runtime_input_.current_joint_positions = Eigen::VectorXd::Zero(n);
  runtime_input_.reference_joint_positions = Eigen::VectorXd::Zero(n);
  runtime_input_.reference_joint_velocities = Eigen::VectorXd::Zero(n);
  runtime_input_.reference_joint_accelerations = Eigen::VectorXd::Zero(n);
  joint_limit_error_logged_ = false;

  // load/initialize numeric parameters from ROS params
  apply_parameters_update();

  return controller_interface::return_type::OK;
}

void AdmittanceRule::refresh_runtime_parameters()
{
  fill_runtime_parameters(parameters_, runtime_parameters_);
}

void AdmittanceRule::apply_parameters_update()
{
  bool new_version = false;
  if (parameter_handler_->is_old(parameters_))
  {
    parameters_ = parameter_handler_->get_params();
    new_version = true;
  }

  refresh_runtime_parameters();
  const AdmittanceLimitResolution resolution =
    runtime_.update_parameters(runtime_parameters_, new_version);
  if (!resolution.valid)
  {
    if (!joint_limit_error_logged_)
    {
      if (resolution.size_mismatch)
      {
        RCLCPP_ERROR(
          rclcpp::get_logger("AdmittanceRule"),
          "参数 '%s' 长度为 %zu，但受控关节数为 %zu；整份限值参数不予使用",
          resolution.field.c_str(), resolution.index,
          static_cast<size_t>(resolution.value));
      }
      else
      {
        RCLCPP_ERROR(
          rclcpp::get_logger("AdmittanceRule"),
          "参数 '%s' 第 %zu 项必须为有限正数（当前 %g）；整份限值参数不予使用",
          resolution.field.c_str(), resolution.index, resolution.value);
      }
    }
    joint_limit_error_logged_ = true;
  }
  else
  {
    joint_limit_error_logged_ = false;
  }

  // ft_sensor.frame.id / kinematics frames 是结构参数：仅在 configure()/重新配置时
  // 传给适配器；运行中改它们不会热更新映射坐标系。
}

bool AdmittanceRule::get_all_transforms(
  const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
  const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state)
{
  if (!kinematics_ || !kinematics_->ready())
  {
    return false;
  }
  const auto n = static_cast<Eigen::Index>(num_joints_);
  if (
    current_joint_state.positions.size() != num_joints_ ||
    reference_joint_state.positions.size() != num_joints_)
  {
    return false;
  }

  Eigen::VectorXd current = Eigen::Map<const Eigen::VectorXd>(
    current_joint_state.positions.data(), n);
  Eigen::VectorXd reference = Eigen::Map<const Eigen::VectorXd>(
    reference_joint_state.positions.data(), n);

  KinematicsTransforms transforms;
  KinematicsContractError error;
  return compute_kinematics_transforms(
    *kinematics_, current, reference, use_external_world_transform_,
    external_world_transform_, transforms, error);
}

StopReason AdmittanceRule::prepare_candidate(
  const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
  const geometry_msgs::msg::Wrench & measured_wrench,
  const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state,
  const rclcpp::Duration & period,
  trajectory_msgs::msg::JointTrajectoryPoint & candidate_joint_states)
{
  const auto n = static_cast<Eigen::Index>(num_joints_);
  runtime_input_.input_sizes_valid =
    current_joint_state.positions.size() == num_joints_ &&
    reference_joint_state.positions.size() == num_joints_ &&
    reference_joint_state.velocities.size() == num_joints_ &&
    reference_joint_state.accelerations.size() == num_joints_;
  if (runtime_input_.input_sizes_valid)
  {
    runtime_input_.current_joint_positions = Eigen::Map<const Eigen::VectorXd>(
      current_joint_state.positions.data(), n);
    runtime_input_.reference_joint_positions = Eigen::Map<const Eigen::VectorXd>(
      reference_joint_state.positions.data(), n);
    runtime_input_.reference_joint_velocities = Eigen::Map<const Eigen::VectorXd>(
      reference_joint_state.velocities.data(), n);
    runtime_input_.reference_joint_accelerations = Eigen::Map<const Eigen::VectorXd>(
      reference_joint_state.accelerations.data(), n);
  }
  runtime_input_.measured_wrench <<
    measured_wrench.force.x, measured_wrench.force.y, measured_wrench.force.z,
    measured_wrench.torque.x, measured_wrench.torque.y, measured_wrench.torque.z;
  runtime_input_.use_external_world_transform = use_external_world_transform_;
  runtime_input_.external_world_transform_valid = true;
  runtime_input_.external_world_transform = external_world_transform_;

  if (!kinematics_)
  {
    runtime_.discard_candidate();
    return StopReason::KinematicsFailure;
  }

  const StopReason reason =
    prepare_candidate(runtime_input_, period.seconds());
  if (reason != StopReason::None)
  {
    return reason;
  }

  if (
    candidate_joint_states.positions.size() != num_joints_ ||
    candidate_joint_states.velocities.size() != num_joints_ ||
    candidate_joint_states.accelerations.size() != num_joints_)
  {
    runtime_.discard_candidate();
    return StopReason::InvalidInput;
  }

  const AdmittanceCommandCandidate & candidate = runtime_.candidate_command();
  for (std::size_t i = 0; i < num_joints_; ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    candidate_joint_states.positions[i] = candidate.positions[idx];
    candidate_joint_states.velocities[i] = candidate.velocities[idx];
    candidate_joint_states.accelerations[i] = candidate.accelerations[idx];
  }
  return StopReason::None;
}

StopReason AdmittanceRule::prepare_candidate(
  const AdmittanceRuntimeInput & input, double dt)
{
  if (!kinematics_)
  {
    runtime_.discard_candidate();
    return StopReason::KinematicsFailure;
  }
  return runtime_.prepare(input, dt, *kinematics_);
}

void AdmittanceRule::discard_candidate()
{
  runtime_.discard_candidate();
}

bool AdmittanceRule::commit_candidate()
{
  return runtime_.commit_candidate();
}

const control_msgs::msg::AdmittanceControllerState & AdmittanceRule::get_controller_state()
{
  // 只读取运行层正式状态；候选与临时缓冲不会进入状态消息。
  const std::string & configured_ft_frame = configured_ft_frame_name_;
  const auto & core_parameters = runtime_.core_parameters();
  const auto & memory = runtime_.committed_memory();
  const auto & output = runtime_.committed_output();
  const auto & transforms = runtime_.transforms();

  for (size_t i = 0; i < kNumCartesianDof; ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    state_message_.stiffness.data[i] = core_parameters.stiffness[idx];
    state_message_.damping.data[i] = core_parameters.damping[idx];
    state_message_.selected_axes.data[i] =
      static_cast<bool>(core_parameters.selected_axes[idx]);
    state_message_.mass.data[i] = parameters_.admittance.mass[i];
  }

  for (size_t i = 0; i < parameters_.joints.size(); ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    state_message_.joint_state.name[i] = parameters_.joints[i];
    state_message_.joint_state.position[i] = memory.joint_position_offset[idx];
    state_message_.joint_state.velocity[i] = memory.joint_velocity_offset[idx];
    state_message_.joint_state.effort[i] = output.joint_acceleration_offset[idx];
  }

  const Vector6d & wrench_base = runtime_.wrench_base();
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

  state_message_.ref_trans_base_ft = tf2::eigenToTransform(transforms.ref_base_ft);
  state_message_.ref_trans_base_ft.header.frame_id = parameters_.kinematics.base;
  state_message_.ref_trans_base_ft.child_frame_id = configured_ft_frame;

  Eigen::Quaterniond quat(transforms.base_control.rotation());
  state_message_.rot_base_control.w = quat.w();
  state_message_.rot_base_control.x = quat.x();
  state_message_.rot_base_control.y = quat.y();
  state_message_.rot_base_control.z = quat.z();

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
