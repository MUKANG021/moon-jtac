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

#include "moon_jtac_controller/admittance_input_ros.hpp"

#include <chrono>
#include <cmath>
#include <string>
#include <utility>

#include "admittance_controller/admittance_rule_impl.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "moon_jtac_controller/external_transform_buffer.hpp"
#include "rclcpp/logging.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace moon_jtac_controller
{
namespace
{
/// ROS 适配实现：包装 AdmittanceRule facade，但只向上暴露纯 AdmittanceInput。
class AdmittanceRuleInput : public AdmittanceInput
{
public:
  AdmittanceRuleInput(
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
    std::shared_ptr<admittance_controller::ParamListener> parameter_handler,
    std::string prefix)
  : node_(std::move(node)),
    parameter_handler_(std::move(parameter_handler)),
    prefix_(std::move(prefix))
  {
    rule_ = std::make_unique<admittance_controller::AdmittanceRule>(parameter_handler_);
  }

  bool configure(size_t num_joints) override
  {
    base_transform_error_logged_ = false;
    transform_sample_ = AdmittanceTransformSample{};
    wrench_sample_ = AdmittanceWrenchSample{};
    const auto n = static_cast<Eigen::Index>(num_joints);
    runtime_input_ = admittance_controller::AdmittanceRuntimeInput();
    runtime_input_.current_joint_positions = Eigen::VectorXd::Zero(n);
    runtime_input_.reference_joint_positions = Eigen::VectorXd::Zero(n);
    runtime_input_.reference_joint_velocities = Eigen::VectorXd::Zero(n);
    runtime_input_.reference_joint_accelerations = Eigen::VectorXd::Zero(n);

    if (rule_->configure(node_, num_joints) != controller_interface::return_type::OK)
    {
      return false;
    }
    // 单臂模型根为 Waist_Link2；KDL 链内没有 base_link，世界/重力方向必须由
    // 外部变换提供。话题与前缀沿用旧控制器配置，便于直接复用现有发布器。
    const std::string topic_parameter = prefix_ + "base_transform_topic";
    if (!node_->has_parameter(topic_parameter))
    {
      node_->declare_parameter<std::string>(topic_parameter, "");
    }
    // 与旧控制器共用同一份配置；本版本只使用话题，超时参数先声明以接受覆盖。
    const std::string timeout_parameter = prefix_ + "base_transform_timeout_s";
    if (!node_->has_parameter(timeout_parameter))
    {
      node_->declare_parameter<double>(timeout_parameter, 0.5);
    }
    const double timeout_s = node_->get_parameter(timeout_parameter).as_double();
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0)
    {
      RCLCPP_ERROR(
        node_->get_logger(),
        "参数 '%s' 必须为有限正数（当前 %g）",
        timeout_parameter.c_str(), timeout_s);
      return false;
    }
    base_transform_timeout_s_ = timeout_s;
    const std::string topic = node_->get_parameter(topic_parameter).as_string();
    if (topic.empty())
    {
      requires_external_transform_ = false;
      return true;
    }
    requires_external_transform_ = true;
    base_transform_buffer_.reset();
    const auto & parameters = rule_->parameters();
    const std::string expected_parent = parameters.fixed_world_frame.frame.id;
    const std::string expected_child = parameters.kinematics.base;
    base_transform_subscription_ =
      node_->create_subscription<geometry_msgs::msg::TransformStamped>(
        topic, rclcpp::SystemDefaultsQoS(),
        [this, expected_parent, expected_child](
          const geometry_msgs::msg::TransformStamped::SharedPtr message) {
          if (
            message->header.frame_id != expected_parent ||
            message->child_frame_id != expected_child)
          {
            if (!base_transform_error_logged_)
            {
              RCLCPP_ERROR(
                node_->get_logger(),
                "外部基座变换方向错误：期望 %s ← %s，收到 %s ← %s；忽略该消息",
                expected_parent.c_str(), expected_child.c_str(),
                message->header.frame_id.c_str(),
                message->child_frame_id.c_str());
              base_transform_error_logged_ = true;
            }
            return;
          }
          const Eigen::Isometry3d transform = tf2::transformToEigen(*message);
          if (!transform.matrix().allFinite())
          {
            if (!base_transform_error_logged_)
            {
              RCLCPP_ERROR(
                node_->get_logger(), "外部基座变换包含非有限值；忽略该消息");
              base_transform_error_logged_ = true;
            }
            return;
          }
          base_transform_error_logged_ = false;
          // 回调只写入交接缓冲，绝不直接修改导纳规则。
          base_transform_buffer_.update(
            transform, std::chrono::steady_clock::now());
        });
    RCLCPP_INFO(
      node_->get_logger(), "JTAC 使用外部基座变换话题：%s（超时 %.3f s）",
      topic.c_str(), base_transform_timeout_s_);
    return true;
  }

  void update_parameters() override { rule_->apply_parameters_update(); }

  uint64_t parameter_version() const override { return rule_->parameter_version(); }

  const std::string & ft_sensor_name() const override
  {
    return rule_->parameters().ft_sensor.name;
  }

  bool reset_for_hold(const std::vector<double> & hold_reference) override
  {
    return rule_->reset_runtime_state_for_hold(hold_reference);
  }

  bool read_transform_status(AdmittanceTransformStatus & status) override
  {
    status = AdmittanceTransformStatus{};
    status.required = requires_external_transform_;
    if (!requires_external_transform_)
    {
      return true;
    }
    double age_s = 0.0;
    Eigen::Isometry3d transform;
    if (!base_transform_buffer_.snapshot(
        std::chrono::steady_clock::now(), transform, age_s))
    {
      // required=true, available=false：由核心按 timeout 统一判定失败。
      return true;
    }
    status.available = true;
    status.age_seconds = age_s;
    status.timeout_seconds = base_transform_timeout_s_;
    status.transform = transform;
    return true;
  }

  admittance_controller::StopReason prepare(
    const AdmittanceCycleInput & input, double dt,
    AdmittanceCandidateCommand & candidate) override
  {
    transform_fault_ = admittance_controller::FaultDetail{};
    // 原始输入先单独保存：即使随后运动学/核心失败，诊断仍能说明
    // 本周期读到的传感器数值与坐标系。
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
    transform_sample_.required = input.external_transform_required;
    if (input.external_transform_required && !input.external_transform_valid)
    {
      // 核心已按唯一的 age/timeout 策略拒绝；这里是防御性检查，正常路径
      // 不会带着无效变换进入本方法。
      transform_sample_.valid = false;
      transform_fault_.reason =
        admittance_controller::StopReason::KinematicsFailure;
      transform_fault_.status = admittance_controller::CheckStatus::NotReady;
      rule_->discard_candidate();
      return admittance_controller::StopReason::KinematicsFailure;
    }
    transform_sample_.valid = true;
    if (input.external_transform_required)
    {
      // 只有实时线程写规则；回调只写交接缓冲，核心已决定本周期可用性。
      rule_->set_external_world_transform(input.external_world_transform);
    }

    const bool sizes_valid =
      input.current_joint_positions.size() == runtime_input_.current_joint_positions.size() &&
      input.reference_joint_positions.size() == runtime_input_.reference_joint_positions.size() &&
      input.reference_joint_velocities.size() == runtime_input_.reference_joint_velocities.size() &&
      input.reference_joint_accelerations.size() ==
      runtime_input_.reference_joint_accelerations.size();
    runtime_input_.input_sizes_valid = sizes_valid;
    if (sizes_valid)
    {
      runtime_input_.current_joint_positions = input.current_joint_positions;
      runtime_input_.reference_joint_positions = input.reference_joint_positions;
      runtime_input_.reference_joint_velocities = input.reference_joint_velocities;
      runtime_input_.reference_joint_accelerations = input.reference_joint_accelerations;
    }
    runtime_input_.measured_wrench = input.measured_wrench;
    runtime_input_.use_external_world_transform = input.external_transform_required;
    runtime_input_.external_world_transform_valid = true;
    runtime_input_.external_world_transform = input.external_transform_required ?
      input.external_world_transform : Eigen::Isometry3d::Identity();

    const auto reason = rule_->prepare_candidate(runtime_input_, dt);
    // 补偿力是否有效只取决于本周期滤波是否成功提交，不取决于后续导纳
    // 计算/映射/限值检查是否成功。候选失败仍返回原原因，但已经成功提交的
    // 滤波结果必须在诊断中可见；下一周期的滤波记忆也来自这次提交。
    if (rule_->filter_success_cycle() == rule_->current_cycle())
    {
      const auto & wrench = rule_->wrench_base();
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

    const auto & command = rule_->candidate_command();
    if (
      candidate.positions.size() != command.positions.size() ||
      candidate.velocities.size() != command.velocities.size() ||
      candidate.accelerations.size() != command.accelerations.size())
    {
      rule_->discard_candidate();
      return admittance_controller::StopReason::InvalidInput;
    }
    candidate.positions = command.positions;
    candidate.velocities = command.velocities;
    candidate.accelerations = command.accelerations;
    return admittance_controller::StopReason::None;
  }

  void last_wrench_sample(AdmittanceWrenchSample & sample) const override
  {
    sample = wrench_sample_;
  }

  void last_transform(AdmittanceTransformSample & sample) const override
  {
    sample = transform_sample_;
  }

  const std::string & raw_wrench_frame() const override
  {
    return rule_->parameters().ft_sensor.frame.id;
  }

  const std::string & compensated_wrench_frame() const override
  {
    return rule_->parameters().kinematics.base;
  }

  bool commit_candidate() override { return rule_->commit_candidate(); }

  void discard_candidate() override { rule_->discard_candidate(); }

  const admittance_controller::FaultDetail & last_fault_detail() const override
  {
    return transform_fault_.reason != admittance_controller::StopReason::None
      ? transform_fault_
      : rule_->last_fault_detail();
  }

private:
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  std::shared_ptr<admittance_controller::ParamListener> parameter_handler_;
  std::unique_ptr<admittance_controller::AdmittanceRule> rule_;
  std::string prefix_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr
    base_transform_subscription_;
  ExternalTransformBuffer base_transform_buffer_;
  admittance_controller::FaultDetail transform_fault_;
  AdmittanceWrenchSample wrench_sample_;
  AdmittanceTransformSample transform_sample_;
  admittance_controller::AdmittanceRuntimeInput runtime_input_;
  double base_transform_timeout_s_ = 0.5;
  bool requires_external_transform_ = false;
  bool base_transform_error_logged_ = false;
};
}  // namespace

std::unique_ptr<AdmittanceInput> make_admittance_rule_input(
  const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node,
  const std::string & prefix,
  const std::vector<std::string> & joints,
  const std::vector<std::string> & command_interfaces,
  const std::vector<std::string> & state_interfaces,
  std::string & error)
{
  error.clear();
  if (!node)
  {
    error = "admittance: node is null";
    return nullptr;
  }
  try
  {
    // 导纳参数块与控制器自己的参数共用同一个节点，因此使用前缀隔离。
    // joints/command_interfaces/state_interfaces 是 AdmittanceRule 参数模型
    // 的必填项；用本控制器已经解析出的值预置，避免重复配置。
    const std::string joints_name = prefix + "joints";
    if (!node->has_parameter(joints_name))
    {
      node->declare_parameter<std::vector<std::string>>(joints_name, joints);
    }
    if (!node->has_parameter(prefix + "command_interfaces"))
    {
      node->declare_parameter<std::vector<std::string>>(
        prefix + "command_interfaces", command_interfaces);
    }
    if (!node->has_parameter(prefix + "state_interfaces"))
    {
      node->declare_parameter<std::vector<std::string>>(
        prefix + "state_interfaces", state_interfaces);
    }

    // 关节顺序必须与控制器一致；否则导纳修正会叠加到错误的关节。
    const auto resolved_joints = node->get_parameter(joints_name).as_string_array();
    if (resolved_joints != joints)
    {
      error = "admittance: " + joints_name + " must match the controller joint order";
      return nullptr;
    }

    auto parameter_handler =
      std::make_shared<admittance_controller::ParamListener>(node, prefix);
    auto input = std::make_unique<AdmittanceRuleInput>(node, parameter_handler, prefix);
    if (input->ft_sensor_name().empty())
    {
      error = "admittance: ft_sensor.name must not be empty";
      return nullptr;
    }
    return input;
  }
  catch (const std::exception & exception)
  {
    error = std::string("admittance parameters: ") + exception.what();
    return nullptr;
  }
}

}  // namespace moon_jtac_controller
