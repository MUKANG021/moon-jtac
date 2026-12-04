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

#include "moon_jtac_controller/admittance_runtime_adapter.hpp"

#include <cmath>
#include <utility>

namespace moon_jtac_controller
{
AdmittanceRuntimeAdapter::AdmittanceRuntimeAdapter(
  admittance_controller::AdmittanceRuntimeParameters parameters,
  admittance_controller::KinematicsModel & kinematics,
  std::string ft_sensor_name, std::string raw_wrench_frame,
  std::string compensated_wrench_frame)
: parameters_(std::move(parameters)),
  kinematics_(kinematics),
  ft_sensor_name_(std::move(ft_sensor_name)),
  raw_wrench_frame_(std::move(raw_wrench_frame)),
  compensated_wrench_frame_(std::move(compensated_wrench_frame))
{
}

void AdmittanceRuntimeAdapter::set_parameters(
  admittance_controller::AdmittanceRuntimeParameters parameters)
{
  parameters_ = std::move(parameters);
}

void AdmittanceRuntimeAdapter::set_external_world_transform(
  const Eigen::Isometry3d & transform, bool required, bool valid)
{
  external_world_transform_ = transform;
  external_transform_required_ = required;
  external_transform_valid_ = valid;
}

bool AdmittanceRuntimeAdapter::configure(size_t num_joints)
{
  runtime_.reset(num_joints);
  const auto n = static_cast<Eigen::Index>(num_joints);
  runtime_input_ = admittance_controller::AdmittanceRuntimeInput{};
  runtime_input_.current_joint_positions = Eigen::VectorXd::Zero(n);
  runtime_input_.reference_joint_positions = Eigen::VectorXd::Zero(n);
  runtime_input_.reference_joint_velocities = Eigen::VectorXd::Zero(n);
  runtime_input_.reference_joint_accelerations = Eigen::VectorXd::Zero(n);
  const auto resolution = runtime_.update_parameters(parameters_, true);
  configured_ = resolution.valid && runtime_.limit_parameters_valid();
  return configured_;
}

void AdmittanceRuntimeAdapter::update_parameters()
{
  if (!configured_)
  {
    return;
  }
  runtime_.update_parameters(parameters_, true);
}

uint64_t AdmittanceRuntimeAdapter::parameter_version() const
{
  return runtime_.parameter_version();
}

const std::string & AdmittanceRuntimeAdapter::ft_sensor_name() const
{
  return ft_sensor_name_;
}

bool AdmittanceRuntimeAdapter::reset_for_hold(
  const std::vector<double> & hold_reference)
{
  return runtime_.reset_for_hold(hold_reference);
}

admittance_controller::StopReason AdmittanceRuntimeAdapter::prepare(
  const AdmittanceCycleInput & input, double dt,
  AdmittanceCandidateCommand & candidate)
{
  wrench_sample_ = AdmittanceWrenchSample{};
  bool raw_finite = true;
  for (Eigen::Index i = 0; i < 6; ++i)
  {
    const double value = input.measured_wrench[i];
    wrench_sample_.raw[static_cast<size_t>(i)] = value;
    raw_finite = raw_finite && std::isfinite(value);
  }
  wrench_sample_.raw_valid = raw_finite;
  transform_sample_ = AdmittanceTransformSample{};
  transform_sample_.required = external_transform_required_;
  transform_sample_.valid =
    !external_transform_required_ || external_transform_valid_;

  const auto n = runtime_input_.current_joint_positions.size();
  const bool sizes_valid =
    input.current_joint_positions.size() == n &&
    input.reference_joint_positions.size() == n &&
    input.reference_joint_velocities.size() == n &&
    input.reference_joint_accelerations.size() == n;
  runtime_input_.input_sizes_valid = sizes_valid;
  if (sizes_valid)
  {
    runtime_input_.current_joint_positions = input.current_joint_positions;
    runtime_input_.reference_joint_positions = input.reference_joint_positions;
    runtime_input_.reference_joint_velocities = input.reference_joint_velocities;
    runtime_input_.reference_joint_accelerations =
      input.reference_joint_accelerations;
  }
  runtime_input_.measured_wrench = input.measured_wrench;
  runtime_input_.use_external_world_transform = external_transform_required_;
  runtime_input_.external_world_transform_valid =
    !external_transform_required_ || external_transform_valid_;
  runtime_input_.external_world_transform = external_world_transform_;

  const auto reason = runtime_.prepare(runtime_input_, dt, kinematics_);
  // 滤波成功独立保留：后续候选失败不撤销本周期已提交的补偿力。
  if (runtime_.filter_success_cycle() == runtime_.current_cycle())
  {
    const auto & wrench = runtime_.wrench_base();
    for (Eigen::Index i = 0; i < 6; ++i)
    {
      wrench_sample_.compensated[static_cast<size_t>(i)] = wrench[i];
    }
    wrench_sample_.compensated_valid = true;
  }
  if (reason != admittance_controller::StopReason::None)
  {
    return reason;
  }

  const auto & command = runtime_.candidate_command();
  if (
    candidate.positions.size() != command.positions.size() ||
    candidate.velocities.size() != command.velocities.size() ||
    candidate.accelerations.size() != command.accelerations.size())
  {
    runtime_.discard_candidate();
    return admittance_controller::StopReason::InvalidInput;
  }
  candidate.positions = command.positions;
  candidate.velocities = command.velocities;
  candidate.accelerations = command.accelerations;
  return admittance_controller::StopReason::None;
}

bool AdmittanceRuntimeAdapter::commit_candidate()
{
  return runtime_.commit_candidate();
}

void AdmittanceRuntimeAdapter::discard_candidate()
{
  runtime_.discard_candidate();
}

const admittance_controller::FaultDetail &
AdmittanceRuntimeAdapter::last_fault_detail() const
{
  return runtime_.last_fault_detail();
}

void AdmittanceRuntimeAdapter::last_wrench_sample(
  AdmittanceWrenchSample & sample) const
{
  sample = wrench_sample_;
}

void AdmittanceRuntimeAdapter::last_transform(
  AdmittanceTransformSample & sample) const
{
  sample = transform_sample_;
}

const std::string & AdmittanceRuntimeAdapter::raw_wrench_frame() const
{
  return raw_wrench_frame_;
}

const std::string & AdmittanceRuntimeAdapter::compensated_wrench_frame() const
{
  return compensated_wrench_frame_;
}

}  // namespace moon_jtac_controller
