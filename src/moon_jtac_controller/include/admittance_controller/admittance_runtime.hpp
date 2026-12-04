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

#ifndef ADMITTANCE_CONTROLLER__ADMITTANCE_RUNTIME_HPP_
#define ADMITTANCE_CONTROLLER__ADMITTANCE_RUNTIME_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "admittance_controller/admittance_core.hpp"
#include "admittance_controller/fault_types.hpp"
#include "admittance_controller/kinematics_contract.hpp"
#include "admittance_controller/wrench_processor.hpp"

namespace admittance_controller
{
/// 导纳修正检查使用的本周期限值快照。
/// 由参数版本一次性展开；检查函数只读该快照，不读取参数或其他成员。
struct AdmittanceLimitSnapshot
{
  std::vector<double> max_position_offset;
  std::vector<double> max_velocity_offset;
  std::vector<double> max_acceleration_offset;
  bool position_offset_enabled = true;
  bool velocity_offset_enabled = true;
  bool acceleration_offset_enabled = true;
};

/// 宿主无关的修正限值输入：数组非空时优先；为空时把标量展开到全部关节。
struct AdmittanceLimitInput
{
  std::vector<double> max_position_offset_array;
  double max_position_offset = 0.0;
  bool position_offset_enabled = true;
  std::vector<double> max_velocity_offset_array;
  double max_velocity_offset = 0.0;
  bool velocity_offset_enabled = true;
  std::vector<double> max_acceleration_offset_array;
  double max_acceleration_offset = 0.0;
  bool acceleration_offset_enabled = true;
};

/// 限值解析失败的位置：field 是原参数名，index/value 用于诊断。
struct AdmittanceLimitResolution
{
  bool valid = true;
  bool size_mismatch = false;
  std::string field;
  std::size_t index = 0;
  double value = 0.0;
};

/// 运行层参数：纯数值，不包含 ROS 参数对象。
struct AdmittanceRuntimeParameters
{
  AdmittanceParameters core;
  WrenchProcessorParameters wrench;
  AdmittanceLimitInput limits;
  double min_control_period = 0.0;
  double max_control_period = 0.0;
};

/// 本周期纯输入。参考 q/v/a 与当前 q 都显式给出；
/// 外部世界变换由宿主读取后作为快照传入，运行层不访问 TF。
struct AdmittanceRuntimeInput
{
  /// 宿主在消息尺寸不匹配时置 false；用于不改变预分配缓冲也拒绝本周期。
  bool input_sizes_valid = true;
  Eigen::VectorXd current_joint_positions;
  Eigen::VectorXd reference_joint_positions;
  Eigen::VectorXd reference_joint_velocities;
  Eigen::VectorXd reference_joint_accelerations;
  Wrench6d measured_wrench = Wrench6d::Zero();
  bool use_external_world_transform = false;
  bool external_world_transform_valid = true;
  Eigen::Isometry3d external_world_transform = Eigen::Isometry3d::Identity();
};

/// 候选命令缓冲：参考 + 本周期修正，供宿主转换为消息或接口写入。
struct AdmittanceCommandCandidate
{
  Eigen::VectorXd positions;
  Eigen::VectorXd velocities;
  Eigen::VectorXd accelerations;

  AdmittanceCommandCandidate() = default;
  explicit AdmittanceCommandCandidate(std::size_t num_joints) { reset(num_joints); }

  void reset(std::size_t num_joints)
  {
    const auto n = static_cast<Eigen::Index>(num_joints);
    positions = Eigen::VectorXd::Zero(n);
    velocities = Eigen::VectorXd::Zero(n);
    accelerations = Eigen::VectorXd::Zero(n);
  }
};

/// 解析修正限值数组/标量，结果写入 snapshot。
/// 数组非空时长度必须等于关节数且每项有限正数；为空时使用标量（<=0 视为关闭）。
bool resolve_admittance_limits(
  const AdmittanceLimitInput & input, std::size_t num_joints,
  AdmittanceLimitSnapshot & snapshot, AdmittanceLimitResolution & resolution);

/// 完整纯导纳运行模块：参数、滤波、积分、候选有效性、限值检查和候选命令。
///
/// 阶段顺序与原规则一致：
/// 输入/周期检查 -> 运动学变换 -> 力处理并提交有效滤波 -> 导纳核心 ->
/// 修正限值检查 -> 命令叠加 -> 命令有限性检查。
/// 任一阶段失败都不推进后续状态；滤波成功与积分提交相互独立。
///
/// 候选提交约束：
/// - 只有 candidate_cycle() == current_cycle() 且候选参数版本等于当前版本时才能提交；
/// - discard_candidate() 只清候选，不改正式积分/输出或已提交滤波；
/// - 参数版本变化、reset() 和停用路径都会丢弃候选，但不清正式积分。
class AdmittanceRuntime
{
public:
  AdmittanceRuntime() = default;

  /// 配置/重新配置：重新分配全部动态缓冲并清空状态。非实时路径。
  void reset(std::size_t num_joints);

  /// 停止后恢复专用：只清预分配运行状态并建立保持参考；
  /// 不清参数、参数版本和周期编号。尺寸不匹配或参考非有限时返回 false。
  bool reset_for_hold(const std::vector<double> & hold_reference);

  /// 替换数值参数并解析限值。new_version=true 时递增版本并使旧候选失效。
  /// 返回限值解析结果；正式积分/滤波状态保持不变。
  AdmittanceLimitResolution update_parameters(
    const AdmittanceRuntimeParameters & parameters, bool new_version);

  /// 生成一个周期的候选；不提交正式积分。成功返回 StopReason::None。
  StopReason prepare(
    const AdmittanceRuntimeInput & input, double dt, KinematicsModel & kinematics);

  /// 丢弃候选：只清除候选标记，正式积分/输出与滤波记忆不变。
  void discard_candidate();

  /// 提交本周期、本参数版本的有效候选；否则返回 false 且不改正式状态。
  bool commit_candidate();

  /// 候选接受检查：只读，不修改候选、不提交积分。
  FaultDetail evaluate_candidate(
    const AdmittanceMemory & candidate, const AdmittanceOutput & output, double dt,
    const AdmittanceLimitSnapshot & limits) const;

  std::size_t num_joints() const { return num_joints_; }

  const AdmittanceParameters & core_parameters() const { return core_parameters_; }
  const WrenchProcessorParameters & wrench_parameters() const
  {
    return wrench_processor_.parameters();
  }
  const AdmittanceLimitSnapshot & limit_snapshot() const { return limit_snapshot_; }
  bool limit_parameters_valid() const { return limit_parameters_valid_; }

  const AdmittanceMemory & committed_memory() const { return core_previous_; }
  const AdmittanceOutput & committed_output() const { return core_output_; }
  const AdmittanceOutput & candidate_output() const { return core_output_candidate_; }
  const AdmittanceMemory & candidate_memory() const { return core_next_; }
  const AdmittanceCommandCandidate & candidate_command() const
  {
    return candidate_command_;
  }

  /// 停止后恢复时建立的保持参考；不参与 prepare 的输入替换。
  const Eigen::VectorXd & hold_reference() const { return hold_reference_; }

  const KinematicsTransforms & transforms() const { return transforms_; }
  const WrenchProcessorOutput & wrench_output() const
  {
    return wrench_processor_.output();
  }
  const Vector6d & wrench_base() const { return wrench_processor_.wrench_base(); }
  const Vector6d & wrench_base_raw() const
  {
    return wrench_processor_.wrench_base_raw();
  }

  bool candidate_valid() const { return candidate_valid_; }
  bool candidate_ready() const { return candidate_valid_ && candidate_cycle_ == cycle_counter_; }
  uint64_t candidate_cycle() const { return candidate_cycle_; }
  uint64_t current_cycle() const { return cycle_counter_; }
  uint64_t filter_success_cycle() const { return filter_success_cycle_; }
  uint64_t integration_commit_cycle() const { return integration_commit_cycle_; }
  uint64_t parameter_version() const { return parameter_version_; }

  StopReason last_fault_reason() const { return last_fault_reason_; }
  const FaultDetail & last_fault_detail() const { return last_fault_detail_; }

private:
  StopReason record_fault(
    StopReason reason, int joint = -1, int component = -1, double value = 0.0,
    double limit = 0.0);

  std::size_t num_joints_ = 0;

  AdmittanceParameters core_parameters_;
  WrenchProcessor wrench_processor_;
  AdmittanceLimitSnapshot limit_snapshot_;
  bool limit_parameters_valid_ = true;
  double min_control_period_ = 0.0;
  double max_control_period_ = 0.0;

  // 正式积分状态只有 core_previous_/core_output_ 一份。
  AdmittanceMemory core_previous_;
  AdmittanceMemory core_next_;
  AdmittanceOutput core_output_;
  AdmittanceOutput core_output_candidate_;
  AdmittanceWorkspace core_workspace_;
  AdmittanceCommandCandidate candidate_command_;
  AdmittanceInput core_input_;
  KinematicsTransforms transforms_;
  Eigen::VectorXd hold_reference_;

  bool candidate_valid_ = false;
  uint64_t cycle_counter_ = 0;
  uint64_t candidate_cycle_ = 0;
  uint64_t candidate_parameter_version_ = 0;
  uint64_t filter_success_cycle_ = 0;
  uint64_t integration_commit_cycle_ = 0;
  uint64_t parameter_version_ = 0;

  StopReason last_fault_reason_ = StopReason::None;
  FaultDetail last_fault_detail_;
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__ADMITTANCE_RUNTIME_HPP_
