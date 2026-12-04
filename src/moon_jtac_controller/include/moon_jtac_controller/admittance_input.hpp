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

#ifndef MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_HPP_
#define MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "admittance_controller/fault_types.hpp"

namespace moon_jtac_controller
{
/**
 * @brief 诊断用的单周期力输入记录。
 *
 * 六维顺序固定为 Fx,Fy,Fz,Tx,Ty,Tz。`raw` 是从硬件状态接口读到的传感器
 * 坐标系数值（固定零偏应已在硬件/驱动层扣除）；`compensated` 是重力补偿、
 * 滤波后进入导纳核心的 base 系控制输入。两者分开保存，不能互相替代。
 */
struct AdmittanceWrenchSample
{
  bool raw_valid = false;
  bool compensated_valid = false;
  std::array<double, 6> raw{};
  std::array<double, 6> compensated{};
};

/// 外部基座变换的本周期状态；required=false 表示该实现不依赖外部变换。
struct AdmittanceTransformSample
{
  bool required = false;
  bool valid = false;
};

/// 外部变换的本周期纯快照。核心据此决定“是否需要、是否可用、是否超时”，
/// 再通过 AdmittanceCycleInput 把已接受的本周期变换交给导纳实现。
struct AdmittanceTransformStatus
{
  bool required = false;
  bool available = false;
  double age_seconds = 0.0;
  double timeout_seconds = 0.0;
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
};

/// 纯周期的导纳输入：当前状态、名义参考与原始六维力，不包含 ROS 消息。
struct AdmittanceCycleInput
{
  Eigen::VectorXd current_joint_positions;
  Eigen::VectorXd reference_joint_positions;
  Eigen::VectorXd reference_joint_velocities;
  Eigen::VectorXd reference_joint_accelerations;
  Eigen::Matrix<double, 6, 1> measured_wrench =
    Eigen::Matrix<double, 6, 1>::Zero();
  // 核心已决定本周期外部变换有效时才置位；required=false 表示该实现
  // 不依赖外部变换（测试注入/纯适配器保留自己的配置）。
  bool external_transform_required = false;
  bool external_transform_valid = false;
  Eigen::Isometry3d external_world_transform = Eigen::Isometry3d::Identity();
};

/// 纯候选命令：参考 + 导纳修正。宿主负责写入消息或命令接口。
struct AdmittanceCandidateCommand
{
  Eigen::VectorXd positions;
  Eigen::VectorXd velocities;
  Eigen::VectorXd accelerations;
};

/**
 * @brief 正常情况下“名义参考 → 导纳候选”的宿主无关接口。
 *
 * ROS 实现包装 AdmittanceRule facade；控制器只依赖本接口。
 * 停止/保持路径不调用本接口。
 */
class AdmittanceInput
{
public:
  virtual ~AdmittanceInput() = default;

  /// 配置期加载运动学插件、准备预分配缓冲；不得在实时周期调用。
  virtual bool configure(size_t num_joints) = 0;

  /// 配置期把 ROS 参数转换为数值参数；不得在实时周期调用。
  virtual void update_parameters() = 0;

  /// 已应用的导纳参数版本，只在非实时侧读取并固化进目标上下文。
  virtual uint64_t parameter_version() const = 0;

  /// FT 传感器名称；空字符串表示该实现不需要 FT 状态接口（测试注入）。
  virtual const std::string & ft_sensor_name() const = 0;

  /// 新目标开始时建立一致的参考与积分基准。
  virtual bool reset_for_hold(const std::vector<double> & hold_reference) = 0;

  /// 用同一采样时刻的 q_ref/v_ref/a_ref 生成候选。返回 None 时候选有效，
  /// 但积分状态尚未提交；调用方必须在最终命令写入成功后 commit_candidate()。
  virtual admittance_controller::StopReason prepare(
    const AdmittanceCycleInput & input, double dt,
    AdmittanceCandidateCommand & candidate) = 0;

  /// 最终命令写入成功后提交候选积分；失败路径必须调用 discard_candidate()。
  virtual bool commit_candidate() = 0;
  virtual void discard_candidate() = 0;

  /// 最近一次 prepare() 的故障细节；只在返回非 None 时有意义。
  virtual const admittance_controller::FaultDetail & last_fault_detail() const = 0;

  /// 最近一次 prepare() 实际使用的原始/补偿后六维力。只用于诊断记录。
  virtual void last_wrench_sample(AdmittanceWrenchSample & sample) const = 0;

  /// 最近一次 prepare() 的外部变换状态。
  virtual void last_transform(AdmittanceTransformSample & sample) const = 0;

  /// 读取外部变换的纯快照（不做超时判定）。返回 false 表示该实现没有
  /// 外部变换来源；required=true 时由核心按 age/timeout 决定本周期是否可用。
  /// 只在实时线程的原变换检查点调用，不得分配或阻塞。
  virtual bool read_transform_status(
    AdmittanceTransformStatus & /*status*/)
  {
    return false;
  }

  /// 原始力所在传感器坐标系；空字符串表示该实现没有实际力输入。
  virtual const std::string & raw_wrench_frame() const = 0;

  /// 补偿后控制输入所在的 base 坐标系。
  virtual const std::string & compensated_wrench_frame() const = 0;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_HPP_
