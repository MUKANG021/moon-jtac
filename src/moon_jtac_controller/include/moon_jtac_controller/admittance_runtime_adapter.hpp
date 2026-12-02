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

#ifndef MOON_JTAC_CONTROLLER__ADMITTANCE_RUNTIME_ADAPTER_HPP_
#define MOON_JTAC_CONTROLLER__ADMITTANCE_RUNTIME_ADAPTER_HPP_

#include <Eigen/Core>
#include <string>

#include "admittance_controller/admittance_runtime.hpp"
#include "admittance_controller/kinematics_contract.hpp"
#include "moon_jtac_controller/admittance_input.hpp"

namespace moon_jtac_controller
{
/**
 * @brief 无 ROS 的 AdmittanceInput 实现。
 *
 * 只做输入/输出适配：参数、滤波、积分、限值与候选生成全部调用同一份
 * `AdmittanceRuntime`；运动学模型由宿主实现并通过引用注入。不得在这里
 * 复制滤波、积分或限值算法。
 */
class AdmittanceRuntimeAdapter final : public AdmittanceInput
{
public:
  AdmittanceRuntimeAdapter(
    admittance_controller::AdmittanceRuntimeParameters parameters,
    admittance_controller::KinematicsModel & kinematics,
    std::string ft_sensor_name = {},
    std::string raw_wrench_frame = {},
    std::string compensated_wrench_frame = {});

  /// 非实时侧替换参数；下一次 update_parameters() 按新版本应用。
  void set_parameters(
    admittance_controller::AdmittanceRuntimeParameters parameters);

  /// 宿主读取的外部基座变换快照；required=false 表示不依赖外部变换。
  void set_external_world_transform(
    const Eigen::Isometry3d & transform, bool required, bool valid);

  bool configure(size_t num_joints) override;
  void update_parameters() override;
  uint64_t parameter_version() const override;
  const std::string & ft_sensor_name() const override;

  bool reset_for_hold(const std::vector<double> & hold_reference) override;

  admittance_controller::StopReason prepare(
    const AdmittanceCycleInput & input, double dt,
    AdmittanceCandidateCommand & candidate) override;

  bool commit_candidate() override;
  void discard_candidate() override;

  const admittance_controller::FaultDetail & last_fault_detail() const override;
  void last_wrench_sample(AdmittanceWrenchSample & sample) const override;
  void last_transform(AdmittanceTransformSample & sample) const override;

  const std::string & raw_wrench_frame() const override;
  const std::string & compensated_wrench_frame() const override;

private:
  admittance_controller::AdmittanceRuntime runtime_;
  admittance_controller::AdmittanceRuntimeParameters parameters_;
  admittance_controller::KinematicsModel & kinematics_;
  admittance_controller::AdmittanceRuntimeInput runtime_input_;
  AdmittanceWrenchSample wrench_sample_;
  AdmittanceTransformSample transform_sample_;
  std::string ft_sensor_name_;
  std::string raw_wrench_frame_;
  std::string compensated_wrench_frame_;
  Eigen::Isometry3d external_world_transform_ = Eigen::Isometry3d::Identity();
  bool external_transform_required_ = false;
  bool external_transform_valid_ = true;
  bool configured_ = false;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__ADMITTANCE_RUNTIME_ADAPTER_HPP_
