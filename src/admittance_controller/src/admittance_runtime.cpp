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

#include "admittance_controller/admittance_runtime.hpp"

#include "admittance_controller/admittance_limit_rule.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace admittance_controller
{
namespace
{
constexpr auto kNumCartesianDof = 6;

bool resolve_one_limit(
  const std::vector<double> & array, double scalar, const char * field,
  std::size_t num_joints, std::vector<double> & resolved,
  AdmittanceLimitResolution & resolution)
{
  AdmittanceLimitRuleError rule_error;
  if (!validate_admittance_limit(array, scalar, num_joints, rule_error))
  {
    resolution.valid = false;
    resolution.size_mismatch =
      rule_error.kind == AdmittanceLimitRuleErrorKind::ArrayLengthMismatch;
    resolution.field = field;
    resolution.index = rule_error.index;
    resolution.value = rule_error.value;
    return false;
  }
  // 校验通过后写入已预分配的正式快照；steady-state 不分配。
  if (resolved.size() != num_joints)
  {
    resolved.resize(num_joints);
  }
  if (array.empty())
  {
    std::fill(resolved.begin(), resolved.end(), scalar > 0.0 ? scalar : 0.0);
  }
  else
  {
    std::copy(array.begin(), array.end(), resolved.begin());
  }
  return true;
}
}  // namespace

bool resolve_admittance_limits(
  const AdmittanceLimitInput & input, std::size_t num_joints,
  AdmittanceLimitSnapshot & snapshot, AdmittanceLimitResolution & resolution)
{
  resolution = AdmittanceLimitResolution{};
  // 先校验全部三组输入，再写正式快照；任一失败都不改变现有有效快照。
  // 校验函数不分配内存，可每周期调用。
  AdmittanceLimitRuleError rule_error;
  const auto fail = [&resolution](
                      const char * field,
                      const AdmittanceLimitRuleError & error) {
      resolution.valid = false;
      resolution.size_mismatch =
        error.kind == AdmittanceLimitRuleErrorKind::ArrayLengthMismatch;
      resolution.field = field;
      resolution.index = error.index;
      resolution.value = error.value;
      return false;
    };
  if (!validate_admittance_limit(
        input.max_position_offset_array, input.max_position_offset, num_joints,
        rule_error))
  {
    return fail("admittance.max_joint_position_offset_array", rule_error);
  }
  if (!validate_admittance_limit(
        input.max_velocity_offset_array, input.max_velocity_offset, num_joints,
        rule_error))
  {
    return fail("admittance.max_joint_velocity_offset_array", rule_error);
  }
  if (!validate_admittance_limit(
        input.max_acceleration_offset_array, input.max_acceleration_offset,
        num_joints, rule_error))
  {
    return fail("admittance.max_joint_acceleration_offset_array", rule_error);
  }

  if (
    !resolve_one_limit(
      input.max_position_offset_array, input.max_position_offset,
      "admittance.max_joint_position_offset_array", num_joints,
      snapshot.max_position_offset, resolution) ||
    !resolve_one_limit(
      input.max_velocity_offset_array, input.max_velocity_offset,
      "admittance.max_joint_velocity_offset_array", num_joints,
      snapshot.max_velocity_offset, resolution) ||
    !resolve_one_limit(
      input.max_acceleration_offset_array, input.max_acceleration_offset,
      "admittance.max_joint_acceleration_offset_array", num_joints,
      snapshot.max_acceleration_offset, resolution))
  {
    return false;
  }

  snapshot.position_offset_enabled = input.position_offset_enabled;
  snapshot.velocity_offset_enabled = input.velocity_offset_enabled;
  snapshot.acceleration_offset_enabled = input.acceleration_offset_enabled;
  return true;
}

void AdmittanceRuntime::reset(std::size_t num_joints)
{
  num_joints_ = num_joints;
  const auto n = static_cast<Eigen::Index>(num_joints);

  core_parameters_ = AdmittanceParameters{};
  wrench_processor_ = WrenchProcessor();
  limit_snapshot_ = AdmittanceLimitSnapshot{};
  limit_snapshot_.max_position_offset.assign(num_joints, 0.0);
  limit_snapshot_.max_velocity_offset.assign(num_joints, 0.0);
  limit_snapshot_.max_acceleration_offset.assign(num_joints, 0.0);
  limit_parameters_valid_ = true;
  min_control_period_ = 0.0;
  max_control_period_ = 0.0;

  core_previous_.reset(num_joints);
  core_next_.reset(num_joints);
  core_output_.reset(num_joints);
  core_output_candidate_.reset(num_joints);
  core_workspace_.reset(num_joints);
  candidate_command_.reset(num_joints);
  core_input_ = AdmittanceInput();
  core_input_.current_joint_positions = Eigen::VectorXd::Zero(n);
  transforms_ = KinematicsTransforms{};
  hold_reference_ = Eigen::VectorXd::Zero(n);

  candidate_valid_ = false;
  cycle_counter_ = 0;
  candidate_cycle_ = 0;
  candidate_parameter_version_ = 0;
  filter_success_cycle_ = 0;
  integration_commit_cycle_ = 0;
  parameter_version_ = 0;
  last_fault_reason_ = StopReason::None;
  last_fault_detail_ = FaultDetail{};
}

bool AdmittanceRuntime::reset_for_hold(const std::vector<double> & hold_reference)
{
  const auto n = static_cast<Eigen::Index>(num_joints_);
  if (
    n <= 0 || hold_reference.size() != num_joints_ ||
    !std::all_of(hold_reference.begin(), hold_reference.end(), [](double value) {
      return std::isfinite(value);
    }) ||
    core_previous_.joint_position_offset.size() != n ||
    core_previous_.joint_velocity_offset.size() != n ||
    core_next_.joint_position_offset.size() != n ||
    core_next_.joint_velocity_offset.size() != n ||
    core_output_.joint_acceleration_offset.size() != n ||
    core_output_candidate_.joint_acceleration_offset.size() != n ||
    core_workspace_.joint_position_candidate.size() != n ||
    core_workspace_.joint_velocity_candidate.size() != n ||
    core_workspace_.joint_acceleration_candidate.size() != n ||
    candidate_command_.positions.size() != n ||
    candidate_command_.velocities.size() != n ||
    candidate_command_.accelerations.size() != n ||
    hold_reference_.size() != n ||
    core_input_.current_joint_positions.size() != n)
  {
    return false;
  }

  // 只清运行状态，不碰参数、参数版本、周期编号或预分配缓冲尺寸。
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
  wrench_processor_.reset();
  hold_reference_ = Eigen::Map<const Eigen::VectorXd>(
    hold_reference.data(), static_cast<Eigen::Index>(hold_reference.size()));

  candidate_valid_ = false;
  candidate_cycle_ = 0;
  candidate_parameter_version_ = 0;
  filter_success_cycle_ = 0;
  integration_commit_cycle_ = 0;
  last_fault_reason_ = StopReason::None;
  last_fault_detail_ = FaultDetail{};
  return true;
}

AdmittanceLimitResolution AdmittanceRuntime::update_parameters(
  const AdmittanceRuntimeParameters & parameters, bool new_version)
{
  core_parameters_ = parameters.core;
  // 只替换数值参数，不触碰正式积分、候选或已提交滤波记忆。
  wrench_processor_.set_parameters(parameters.wrench);
  min_control_period_ = parameters.min_control_period;
  max_control_period_ = parameters.max_control_period;

  const AdmittanceLimitResolution resolution = [&]() {
      AdmittanceLimitResolution result;
      resolve_admittance_limits(parameters.limits, num_joints_, limit_snapshot_, result);
      return result;
    }();
  limit_parameters_valid_ = resolution.valid;

  if (new_version)
  {
    ++parameter_version_;
  }
  if (new_version || !resolution.valid)
  {
    candidate_valid_ = false;
    candidate_cycle_ = 0;
    candidate_parameter_version_ = 0;
  }
  return resolution;
}

StopReason AdmittanceRuntime::prepare(
  const AdmittanceRuntimeInput & input, double dt, KinematicsModel & kinematics)
{
  // 新周期开始：上一周期候选立即失效。
  ++cycle_counter_;
  candidate_valid_ = false;
  candidate_cycle_ = 0;
  candidate_parameter_version_ = 0;
  last_fault_reason_ = StopReason::None;
  last_fault_detail_ = FaultDetail{};

  // A1：周期必须有限且大于 0；配置的范围 0 表示不启用。
  if (
    !std::isfinite(dt) || dt <= 0.0 ||
    (min_control_period_ > 0.0 && dt < min_control_period_) ||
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

  // A5：参数在每周期开始校验一次；本周期准备与提交使用同一份快照。
  if (!limit_parameters_valid_)
  {
    return record_fault(StopReason::InvalidInput);
  }
  if (
    !core_parameters_.mass_inv.allFinite() || !core_parameters_.damping.allFinite() ||
    !core_parameters_.stiffness.allFinite() ||
    !core_parameters_.selected_axes.allFinite() ||
    !(core_parameters_.mass_inv.array() > 0.0).all() ||
    !std::isfinite(core_parameters_.joint_damping))
  {
    return record_fault(StopReason::InvalidInput);
  }

  const auto n = static_cast<Eigen::Index>(num_joints_);
  // A2：尺寸与有限性必须正确；同时确认预分配缓冲未被外部改写。
  if (
    !input.input_sizes_valid ||
    num_joints_ == 0 ||
    input.current_joint_positions.size() != n ||
    input.reference_joint_positions.size() != n ||
    input.reference_joint_velocities.size() != n ||
    input.reference_joint_accelerations.size() != n ||
    core_previous_.joint_position_offset.size() != n ||
    core_previous_.joint_velocity_offset.size() != n ||
    core_next_.joint_position_offset.size() != n ||
    core_next_.joint_velocity_offset.size() != n ||
    core_output_candidate_.joint_acceleration_offset.size() != n ||
    core_workspace_.joint_acceleration_candidate.size() != n ||
    core_workspace_.joint_velocity_candidate.size() != n ||
    core_workspace_.joint_position_candidate.size() != n ||
    candidate_command_.positions.size() != n ||
    candidate_command_.velocities.size() != n ||
    candidate_command_.accelerations.size() != n)
  {
    return record_fault(StopReason::InvalidInput);
  }
  for (std::size_t i = 0; i < num_joints_; ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    if (!std::isfinite(input.current_joint_positions[idx]))
    {
      return record_fault(
        StopReason::InvalidInput, static_cast<int>(i), -1,
        input.current_joint_positions[idx]);
    }
    if (!std::isfinite(input.reference_joint_positions[idx]))
    {
      return record_fault(
        StopReason::InvalidInput, static_cast<int>(i), -1,
        input.reference_joint_positions[idx]);
    }
    if (!std::isfinite(input.reference_joint_velocities[idx]))
    {
      return record_fault(
        StopReason::InvalidInput, static_cast<int>(i), -1,
        input.reference_joint_velocities[idx]);
    }
    if (!std::isfinite(input.reference_joint_accelerations[idx]))
    {
      return record_fault(
        StopReason::InvalidInput, static_cast<int>(i), -1,
        input.reference_joint_accelerations[idx]);
    }
  }

  // A3：原始 FT 六维量必须有限。
  for (Eigen::Index component = 0; component < 6; ++component)
  {
    if (!std::isfinite(input.measured_wrench[component]))
    {
      return record_fault(
        StopReason::InvalidInput, -1, static_cast<int>(component),
        input.measured_wrench[component]);
    }
  }

  // 外部变换快照无效时不处理力、不推进滤波、不调用核心。
  if (input.use_external_world_transform && !input.external_world_transform_valid)
  {
    return record_fault(StopReason::KinematicsFailure);
  }

  // 运动学变换在同一 q/q_ref 上计算；结构校验在契约内部完成。
  KinematicsContractError transform_error;
  if (!compute_kinematics_transforms(
        kinematics, input.current_joint_positions, input.reference_joint_positions,
        input.use_external_world_transform, input.external_world_transform, transforms_,
        transform_error))
  {
    if (transform_error.stage == KinematicsContractStage::InvalidTransform)
    {
      return record_fault(StopReason::InvalidInput);
    }
    return record_fault(StopReason::KinematicsFailure);
  }

  // 传感器系 -> world 系，以及 CoG 系 -> world 系旋转。
  const Eigen::Matrix3d rot_world_sensor =
    transforms_.world_base.rotation() * transforms_.base_ft.rotation();
  const Eigen::Matrix3d rot_world_cog =
    transforms_.world_base.rotation() * transforms_.base_cog.rotation();

  // 测量/变换非有限时不提交滤波记忆，本周期不进入积分。
  if (!wrench_processor_.process(
        input.measured_wrench, rot_world_sensor, rot_world_cog,
        transforms_.world_base.rotation()))
  {
    return record_fault(StopReason::InvalidInput);
  }
  filter_success_cycle_ = cycle_counter_;

  core_input_.current_joint_positions = input.current_joint_positions;
  core_input_.current_ft_transform = transforms_.base_ft;
  core_input_.reference_ft_transform = transforms_.ref_base_ft;
  core_input_.wrench_base = wrench_processor_.wrench_base();
  core_input_.rot_base_control = transforms_.base_control.rotation();

  const CoreStatus core_status = AdmittanceCore::step(
    core_parameters_, core_input_, core_previous_, kinematics, dt, core_next_,
    core_output_candidate_, core_workspace_);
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

  candidate_valid_ = true;
  candidate_cycle_ = cycle_counter_;
  candidate_parameter_version_ = parameter_version_;

  const FaultDetail candidate_detail =
    evaluate_candidate(core_next_, core_output_candidate_, dt, limit_snapshot_);
  if (candidate_detail.reason != StopReason::None)
  {
    candidate_valid_ = false;
    candidate_cycle_ = 0;
    candidate_parameter_version_ = 0;
    last_fault_detail_ = candidate_detail;
    last_fault_reason_ = candidate_detail.reason;
    return last_fault_reason_;
  }

  for (std::size_t i = 0; i < num_joints_; ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    candidate_command_.positions[idx] =
      input.reference_joint_positions[idx] + core_next_.joint_position_offset[idx];
    candidate_command_.velocities[idx] =
      input.reference_joint_velocities[idx] + core_next_.joint_velocity_offset[idx];
    candidate_command_.accelerations[idx] =
      input.reference_joint_accelerations[idx] +
      core_output_candidate_.joint_acceleration_offset[idx];
  }

  // C1：组装后的候选命令也必须有限；否则整周期拒绝。
  for (std::size_t i = 0; i < num_joints_; ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    if (
      !std::isfinite(candidate_command_.positions[idx]) ||
      !std::isfinite(candidate_command_.velocities[idx]) ||
      !std::isfinite(candidate_command_.accelerations[idx]))
    {
      candidate_valid_ = false;
      candidate_cycle_ = 0;
      candidate_parameter_version_ = 0;
      double value = candidate_command_.positions[idx];
      if (!std::isfinite(candidate_command_.velocities[idx]))
      {
        value = candidate_command_.velocities[idx];
      }
      if (!std::isfinite(candidate_command_.accelerations[idx]))
      {
        value = candidate_command_.accelerations[idx];
      }
      return record_fault(StopReason::InvalidInput, static_cast<int>(i), -1, value);
    }
  }

  return StopReason::None;
}

void AdmittanceRuntime::discard_candidate()
{
  candidate_valid_ = false;
  candidate_cycle_ = 0;
  candidate_parameter_version_ = 0;
}

bool AdmittanceRuntime::commit_candidate()
{
  if (
    !candidate_valid_ || candidate_cycle_ != cycle_counter_ ||
    candidate_parameter_version_ != parameter_version_)
  {
    return false;
  }

  core_previous_ = core_next_;
  core_output_ = core_output_candidate_;
  integration_commit_cycle_ = cycle_counter_;

  candidate_valid_ = false;
  candidate_cycle_ = 0;
  candidate_parameter_version_ = 0;
  return true;
}

FaultDetail AdmittanceRuntime::evaluate_candidate(
  const AdmittanceMemory & candidate, const AdmittanceOutput & output, double dt,
  const AdmittanceLimitSnapshot & limits) const
{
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

  if (!std::isfinite(dt) || dt <= 0.0)
  {
    return input_error(-1, -1, dt);
  }

  if (
    limits.max_position_offset.size() != num_joints_ ||
    limits.max_velocity_offset.size() != num_joints_ ||
    limits.max_acceleration_offset.size() != num_joints_ ||
    candidate.joint_position_offset.size() != static_cast<Eigen::Index>(num_joints_) ||
    candidate.joint_velocity_offset.size() != static_cast<Eigen::Index>(num_joints_) ||
    output.joint_acceleration_offset.size() != static_cast<Eigen::Index>(num_joints_) ||
    candidate.admittance_velocity.size() != kNumCartesianDof ||
    output.admittance_acceleration.size() != kNumCartesianDof)
  {
    return input_error(-1, -1, 0.0);
  }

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

  if (limits.position_offset_enabled)
  {
    for (std::size_t i = 0; i < num_joints_; ++i)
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
        return constraint_violation(
          ConstraintType::OffsetPosition, static_cast<int>(i), value, limit);
      }
    }
  }
  if (limits.velocity_offset_enabled)
  {
    for (std::size_t i = 0; i < num_joints_; ++i)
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
        return constraint_violation(
          ConstraintType::OffsetVelocity, static_cast<int>(i), value, limit);
      }
    }
  }
  if (limits.acceleration_offset_enabled)
  {
    for (std::size_t i = 0; i < num_joints_; ++i)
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
        return constraint_violation(
          ConstraintType::OffsetAcceleration, static_cast<int>(i), value, limit);
      }
    }
  }

  return FaultDetail{};
}

StopReason AdmittanceRuntime::record_fault(
  StopReason reason, int joint, int component, double value, double limit)
{
  last_fault_detail_ = FaultDetail{};
  last_fault_detail_.reason = reason;
  last_fault_detail_.joint = joint;
  last_fault_detail_.component = component;
  last_fault_detail_.value = value;
  last_fault_detail_.limit = limit;
  last_fault_detail_.status = check_status_for_reason(reason);
  if (reason == StopReason::PeriodAnomaly && limit > 0.0)
  {
    last_fault_detail_.allowed_lower = 0.0;
    last_fault_detail_.allowed_upper = limit;
  }
  last_fault_reason_ = reason;
  return reason;
}

}  // namespace admittance_controller
