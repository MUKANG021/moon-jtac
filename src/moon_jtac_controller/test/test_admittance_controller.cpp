// Copyright (c) 2021, Stogl Robotics Consulting UG (haftungsbeschränkt)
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
/// \author: Denis Stogl

#include "test_admittance_controller.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <memory>
#include <new>
#include <numeric>
#include <utility>
#include <vector>

namespace
{
// 只统计当前线程、指定区间内的动态分配；发布线程等其他线程不受影响。
thread_local bool g_controller_count_allocations = false;
thread_local size_t g_controller_allocation_count = 0;
}  // namespace

void * operator new(std::size_t size)
{
  if (g_controller_count_allocations)
  {
    g_controller_allocation_count++;
  }
  if (void * pointer = std::malloc(size))
  {
    return pointer;
  }
  throw std::bad_alloc();
}

void * operator new[](std::size_t size)
{
  return ::operator new(size);
}

void operator delete(void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete[](void * pointer) noexcept
{
  std::free(pointer);
}

void operator delete(void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

void operator delete[](void * pointer, std::size_t) noexcept
{
  std::free(pointer);
}

namespace
{
/// 用 limit_tag 替换指定 joint 元素内的 <limit .../>；limit_tag 为空表示移除该标签。
std::string make_urdf_with_joint_limit(
  const std::string & joint_name, const std::string & limit_tag, bool continuous)
{
  std::string urdf = ros2_control_test_assets::valid_6d_robot_urdf;
  const std::string joint_tag = "<joint name=\"" + joint_name + "\"";
  const size_t block_start = urdf.find(joint_tag);
  if (block_start == std::string::npos)
  {
    return urdf;
  }
  const size_t block_end = urdf.find("</joint>", block_start);
  std::string block = urdf.substr(block_start, block_end - block_start);

  if (continuous)
  {
    const std::string revolute = "type=\"revolute\"";
    const size_t type_position = block.find(revolute);
    if (type_position != std::string::npos)
    {
      block.replace(type_position, revolute.size(), "type=\"continuous\"");
    }
  }

  const size_t limit_start = block.find("<limit");
  if (limit_start != std::string::npos)
  {
    const size_t limit_end = block.find("/>", limit_start);
    if (limit_end != std::string::npos)
    {
      block.replace(limit_start, limit_end + 2 - limit_start, limit_tag);
    }
  }

  urdf.replace(block_start, block_end - block_start, block);
  return urdf;
}

/// 复制一个 joint 元素块，制造模型内重复同名关节。
std::string duplicate_joint_definition(
  const std::string & urdf, const std::string & joint_name)
{
  const std::string joint_tag = "<joint name=\"" + joint_name + "\"";
  const size_t block_start = urdf.find(joint_tag);
  if (block_start == std::string::npos)
  {
    return urdf;
  }
  const size_t closing = urdf.find("</joint>", block_start);
  const size_t block_end = closing + std::string("</joint>").size();
  std::string result = urdf;
  result.insert(block_end, urdf.substr(block_start, block_end - block_start));
  return result;
}

std::string replace_first(std::string input, const std::string & from, const std::string & to)
{
  const size_t position = input.find(from);
  if (position != std::string::npos)
  {
    input.replace(position, from.size(), to);
  }
  return input;
}
}  // namespace

// Test on_init returns ERROR when a required parameter is missing
TEST_P(AdmittanceControllerTestParameterizedMissingParameters, one_init_parameter_is_missing)
{
  ASSERT_EQ(SetUpController(GetParam()), controller_interface::return_type::ERROR);
}

INSTANTIATE_TEST_SUITE_P(
  MissingMandatoryParameterDuringInit, AdmittanceControllerTestParameterizedMissingParameters,
  ::testing::Values(
    "admittance.mass", "admittance.selected_axes", "admittance.stiffness", "command_interfaces",
    "control.frame.id", "fixed_world_frame.frame.id", "ft_sensor.frame.id", "ft_sensor.name",
    "gravity_compensation.CoG.pos", "gravity_compensation.frame.id", "joints", "kinematics.base",
    "kinematics.plugin_name", "kinematics.plugin_package", "kinematics.tip", "state_interfaces"));

INSTANTIATE_TEST_SUITE_P(
  InvalidParameterDuringConfiguration, AdmittanceControllerTestParameterizedInvalidParameters,
  ::testing::Values(
    // wrong length COG
    std::make_tuple(
      std::string("gravity_compensation.CoG.pos"),
      rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3, 4})),
    // wrong length stiffness
    std::make_tuple(
      std::string("admittance.stiffness"),
      rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3})),
    // negative stiffness
    std::make_tuple(
      std::string("admittance.stiffness"),
      rclcpp::ParameterValue(std::vector<double>() = {-1, -2, 3, 4, 5, 6})),
    // wrong length mass
    std::make_tuple(
      std::string("admittance.mass"), rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3})),
    // negative mass
    std::make_tuple(
      std::string("admittance.mass"),
      rclcpp::ParameterValue(std::vector<double>() = {-1, -2, 3, 4, 5, 6})),
    // wrong length damping ratio
    std::make_tuple(
      std::string("admittance.damping_ratio"),
      rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3})),
    // wrong length selected axes
    std::make_tuple(
      std::string("admittance.selected_axes"),
      rclcpp::ParameterValue(std::vector<double>() = {1, 2, 3})),
    // invalid robot description.
    std::make_tuple(
      std::string("robot_description"), rclcpp::ParameterValue(std::string() = "bad_robot")),
    // 按关节限值数组中的 NaN / Inf / 负值必须整份拒绝，不能只跳过该项。
    std::make_tuple(
      std::string("admittance.max_joint_position_offset_array"),
      rclcpp::ParameterValue(std::vector<double>{
        1.0, 1.0, 1.0, 1.0, 1.0, std::numeric_limits<double>::quiet_NaN()})),
    std::make_tuple(
      std::string("admittance.max_joint_position_offset_array"),
      rclcpp::ParameterValue(std::vector<double>{
        1.0, 1.0, 1.0, 1.0, 1.0, std::numeric_limits<double>::infinity()})),
    std::make_tuple(
      std::string("admittance.max_joint_position_offset_array"),
      rclcpp::ParameterValue(std::vector<double>{1.0, 1.0, 1.0, 1.0, 1.0, -1.0})),
    // 位置余量必须为有限非负数；负值或 NaN 均使配置失败。
    std::make_tuple(
      std::string("admittance.joint_position_margin"),
      rclcpp::ParameterValue(std::vector<double>{0.1, 0.1, 0.1, 0.1, 0.1, -0.1})),
    std::make_tuple(
      std::string("admittance.joint_position_margin"),
      rclcpp::ParameterValue(std::vector<double>{
        0.1, 0.1, 0.1, 0.1, 0.1, std::numeric_limits<double>::quiet_NaN()}))));

// Test on_init returns ERROR when a parameter is invalid
TEST_P(AdmittanceControllerTestParameterizedInvalidParameters, invalid_parameters)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::ERROR);
}

TEST_F(AdmittanceControllerTest, all_parameters_set_configure_success)
{
  auto result = SetUpController();

  ASSERT_EQ(result, controller_interface::return_type::OK);

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  ASSERT_TRUE(!controller_->admittance_->parameters().joints.empty());
  ASSERT_TRUE(controller_->admittance_->parameters().joints.size() == joint_names_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters().joints.begin(),
      controller_->admittance_->parameters().joints.end(), joint_names_.begin(),
      joint_names_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters().command_interfaces.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters().command_interfaces.size() ==
    command_interface_types_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters().command_interfaces.begin(),
      controller_->admittance_->parameters().command_interfaces.end(),
      command_interface_types_.begin(), command_interface_types_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters().state_interfaces.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters().state_interfaces.size() == state_interface_types_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters().state_interfaces.begin(),
      controller_->admittance_->parameters().state_interfaces.end(), state_interface_types_.begin(),
      state_interface_types_.end()));

  ASSERT_EQ(controller_->admittance_->parameters().ft_sensor.name, ft_sensor_name_);
  ASSERT_EQ(controller_->admittance_->parameters().kinematics.base, ik_base_frame_);
  ASSERT_EQ(controller_->admittance_->parameters().ft_sensor.frame.id, sensor_frame_);

  ASSERT_TRUE(!controller_->admittance_->parameters().admittance.selected_axes.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters().admittance.selected_axes.size() ==
    admittance_selected_axes_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters().admittance.selected_axes.begin(),
      controller_->admittance_->parameters().admittance.selected_axes.end(),
      admittance_selected_axes_.begin(), admittance_selected_axes_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters().admittance.mass.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters().admittance.mass.size() == admittance_mass_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters().admittance.mass.begin(),
      controller_->admittance_->parameters().admittance.mass.end(), admittance_mass_.begin(),
      admittance_mass_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters().admittance.damping_ratio.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters().admittance.damping_ratio.size() ==
    admittance_damping_ratio_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters().admittance.damping_ratio.begin(),
      controller_->admittance_->parameters().admittance.damping_ratio.end(),
      admittance_damping_ratio_.begin(), admittance_damping_ratio_.end()));

  ASSERT_TRUE(!controller_->admittance_->parameters().admittance.stiffness.empty());
  ASSERT_TRUE(
    controller_->admittance_->parameters().admittance.stiffness.size() ==
    admittance_stiffness_.size());
  ASSERT_TRUE(
    std::equal(
      controller_->admittance_->parameters().admittance.stiffness.begin(),
      controller_->admittance_->parameters().admittance.stiffness.end(),
      admittance_stiffness_.begin(), admittance_stiffness_.end()));
}

TEST_F(AdmittanceControllerTest, check_interfaces)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  auto command_interfaces = controller_->command_interface_configuration();
  ASSERT_EQ(command_interfaces.names.size(), joint_command_values_.size());
  EXPECT_EQ(
    command_interfaces.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  ASSERT_EQ(
    controller_->command_interfaces_.size(), command_interface_types_.size() * joint_names_.size());

  auto state_interfaces = controller_->state_interface_configuration();
  ASSERT_EQ(state_interfaces.names.size(), joint_state_values_.size() + fts_state_values_.size());
  EXPECT_EQ(state_interfaces.type, controller_interface::interface_configuration_type::INDIVIDUAL);

  ASSERT_EQ(
    controller_->state_interfaces_.size(),
    state_interface_types_.size() * joint_names_.size() + fts_state_values_.size());
}

TEST_F(AdmittanceControllerTest, activate_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(
    controller_->command_interfaces_.size(), command_interface_types_.size() * joint_names_.size());
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  EXPECT_TRUE(controller_->command_initialized());
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Running);
}

TEST_F(AdmittanceControllerTest, command_baseline_requires_valid_feedback)
{
  SetUpController();
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  // 默认值不得被当作有效命令基准。
  EXPECT_FALSE(controller_->command_initialized());
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Uninitialized);

  // 位置反馈为 NaN 时会被回退成 last_commanded_ 的零值，但该回填不算有效基准。
  joint_state_values_[0] = std::numeric_limits<double>::quiet_NaN();
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  EXPECT_FALSE(controller_->command_initialized());
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Uninitialized);
}

TEST_F(AdmittanceControllerTest, missing_pos_state_interface)
{
  auto overrides = {rclcpp::Parameter("state_interfaces", std::vector<std::string>{"velocity"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_FAILURE);
}

TEST_F(AdmittanceControllerTest, only_vel_command_interface)
{
  command_interface_types_ = {"velocity"};
  auto overrides = {rclcpp::Parameter("command_interfaces", std::vector<std::string>{"velocity"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(
    controller_->update_and_write_commands(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(AdmittanceControllerTest, only_pos_reference_interface)
{
  auto overrides = {
    rclcpp::Parameter("chainable_command_interfaces", std::vector<std::string>{"position"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
}

TEST_F(AdmittanceControllerTest, only_vel_reference_interface)
{
  auto overrides = {
    rclcpp::Parameter("chainable_command_interfaces", std::vector<std::string>{"velocity"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
}

TEST_F(AdmittanceControllerTest, invalid_reference_interface)
{
  auto overrides = {rclcpp::Parameter(
    "chainable_command_interfaces", std::vector<std::string>{"invalid_interface"})};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_ERROR);
}

TEST_F(AdmittanceControllerTest, update_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // 正常工况下候选命令与最终命令一致，且命令接口收到的就是最终命令。
  for (size_t i = 0; i < joint_command_values_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i],
      controller_->candidate_command().positions[i]);
    EXPECT_DOUBLE_EQ(joint_command_values_[i], controller_->command_to_write().positions[i]);
  }

  // 正常周期提交后候选已被消费，不再标记为“待提交”。
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_EQ(controller_->rule_candidate_cycle(), 0u);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::Admittance);

  // 诊断日志把计算输入与候选命令单独发布，不改变 joints.csv 的列语义。
  for (size_t i = 0; i < joint_command_values_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->internal_log().reference.positions[i],
      controller_->computed_joint_state().positions[i]);
    EXPECT_DOUBLE_EQ(
      controller_->internal_log().output.positions[i],
      controller_->candidate_command().positions[i]);
  }
  const auto & validity = controller_->validity_log();
  EXPECT_EQ(validity.layout.dim.size(), 40u);
  EXPECT_EQ(validity.data.size(), 3 * joint_names_.size() + 48);
  // 六个力分量都有效时，ft_valid 分块全为 1。
  for (size_t k = 0; k < 6; ++k)
  {
    EXPECT_EQ(validity.data[3 * joint_names_.size() + k], 1);
  }
  // 正常周期不记录故障原因，关节/分量均不适用。
  const size_t fault_offset = 3 * joint_names_.size() + 14;
  EXPECT_EQ(
    validity.data[fault_offset],
    static_cast<int32_t>(admittance_controller::StopReason::None));
  EXPECT_EQ(validity.data[fault_offset + 1], -1);
  EXPECT_EQ(validity.data[fault_offset + 2], -1);
  // 候选已完整生成并被接受；命令来源为正常导纳；锁存故障为空。
  EXPECT_EQ(validity.data[fault_offset + 3], 1);
  EXPECT_EQ(validity.data[fault_offset + 4], 1);
  EXPECT_GT(validity.data[fault_offset + 5], 0);
  EXPECT_EQ(
    validity.data[fault_offset + 6],
    static_cast<int32_t>(admittance_controller::CommandSource::Admittance));
  EXPECT_EQ(
    validity.data[fault_offset + 7],
    static_cast<int32_t>(admittance_controller::StopReason::None));
  EXPECT_EQ(validity.data[fault_offset + 8], -1);
  EXPECT_EQ(validity.data[fault_offset + 9], -1);
}

TEST_F(AdmittanceControllerTest, virtual_hardware_zero_force_keeps_command_chain_consistent)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  fts_state_values_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  // trylock 发布可能在个别周期失败；多试几次直到诊断消息被写入。
  for (int attempt = 0; attempt < 10; ++attempt)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
    if (
      !controller_->joint_log().feedback.positions.empty() &&
      !controller_->internal_log().reference.positions.empty() &&
      controller_->joint_log().feedback.positions[0] == joint_state_values_[0])
    {
      break;
    }
  }

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_TRUE(std::isfinite(controller_->reference_command().positions[i]));
    EXPECT_TRUE(std::isfinite(controller_->candidate_command().positions[i]));
    EXPECT_TRUE(std::isfinite(controller_->command_to_write().positions[i]));
    EXPECT_TRUE(std::isfinite(joint_command_values_[i]));
    EXPECT_DOUBLE_EQ(
      controller_->reference_command().positions[i],
      controller_->candidate_command().positions[i]);
    EXPECT_DOUBLE_EQ(
      controller_->candidate_command().positions[i],
      controller_->command_to_write().positions[i]);
    EXPECT_DOUBLE_EQ(joint_command_values_[i], controller_->command_to_write().positions[i]);
    EXPECT_DOUBLE_EQ(
      controller_->internal_log().reference.positions[i],
      controller_->computed_joint_state().positions[i]);
    EXPECT_DOUBLE_EQ(
      controller_->internal_log().output.positions[i],
      controller_->candidate_command().positions[i]);
    EXPECT_DOUBLE_EQ(
      controller_->joint_log().reference.positions[i],
      controller_->reference_command().positions[i]);
    EXPECT_DOUBLE_EQ(controller_->joint_log().output.positions[i], joint_command_values_[i]);
    EXPECT_DOUBLE_EQ(
      controller_->joint_log().feedback.positions[i], joint_state_values_[i]);
    EXPECT_EQ(controller_->input_validity().joint_position_valid[i], 1);
  }
}

TEST_F(AdmittanceControllerTest, virtual_hardware_force_response_and_release)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  Eigen::VectorXd offset = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd previous_offset = Eigen::VectorXd::Zero(6);
  double max_step = 0.0;

  fts_state_values_[0] = 5.0;
  for (int cycle = 0; cycle < 60; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      offset[static_cast<Eigen::Index>(i)] =
        controller_->command_to_write().positions[i] -
        controller_->reference_command().positions[i];
      EXPECT_TRUE(std::isfinite(offset[static_cast<Eigen::Index>(i)]));
    }
    max_step = std::max(max_step, (offset - previous_offset).cwiseAbs().maxCoeff());
    previous_offset = offset;
    // 假硬件跟随最终命令，使下一周期形成真实位姿误差。
    joint_state_values_ = joint_command_values_;
  }
  const double release_norm = offset.norm();
  EXPECT_GT(release_norm, 0.0);
  EXPECT_LT(max_step, 0.05) << "导纳修正在单周期内发生跳变";

  fts_state_values_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  for (int cycle = 0; cycle < 400; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      offset[static_cast<Eigen::Index>(i)] =
        controller_->command_to_write().positions[i] -
        controller_->reference_command().positions[i];
      EXPECT_TRUE(std::isfinite(offset[static_cast<Eigen::Index>(i)]));
    }
    joint_state_values_ = joint_command_values_;
  }
  EXPECT_LT(offset.norm(), release_norm * 0.9)
    << "撤力后偏移没有随恢复刚度回归";
}

TEST_F(AdmittanceControllerTest, parameter_update_preserves_integration_and_filter_state)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }

  const std::vector<double> offsets_before = controller_->rule_state().joint_state.position;
  const auto wrench_before = controller_->rule_state().wrench_base.wrench;
  EXPECT_GT(
    std::accumulate(offsets_before.begin(), offsets_before.end(), 0.0,
                    [](double sum, double value) { return sum + std::abs(value); }),
    0.0);

  // 先生成一个待提交候选；参数版本变化后它必须失效，但正式积分不清零。
  trajectory_msgs::msg::JointTrajectoryPoint pending;
  pending.positions.resize(joint_names_.size());
  pending.velocities.resize(joint_names_.size());
  pending.accelerations.resize(joint_names_.size());
  ASSERT_EQ(
    controller_->prepare_rule_candidate(
      controller_->computed_joint_state(), controller_->computed_ft_values(),
      controller_->reference_command(), period, pending),
    admittance_controller::StopReason::None);
  ASSERT_TRUE(controller_->rule_candidate_valid());

  const auto parameter_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.mass", std::vector<double>{6.0, 6.0, 6.0, 1.0, 1.0, 1.0}));
  ASSERT_TRUE(parameter_result.successful) << parameter_result.reason;
  controller_->apply_rule_parameters();

  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_FALSE(controller_->commit_rule_candidate());
  EXPECT_EQ(controller_->rule_state().joint_state.position, offsets_before);
  EXPECT_DOUBLE_EQ(
    controller_->rule_state().wrench_base.wrench.force.x, wrench_before.force.x);
  EXPECT_DOUBLE_EQ(
    controller_->rule_state().wrench_base.wrench.torque.z, wrench_before.torque.z);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_FALSE(controller_->rule_state().joint_state.position ==
               std::vector<double>(joint_names_.size(), 0.0))
    << "参数更新不应清零积分状态";
}

TEST_F(AdmittanceControllerTest, transform_failure_stops_cycle_before_wrench_and_core)
{
  auto overrides = {rclcpp::Parameter("ft_sensor.frame.id", "missing_ft_frame")};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::KinematicsFailure);

  // 原始反馈仍在失败周期被读取并记录；变换失败本身不提交滤波或积分。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(controller_->raw_joint_state().positions[i], joint_state_values_[i]);
  }

  // 变换失败后不得处理力或提交核心状态。
  const auto & state = controller_->rule_state();
  EXPECT_DOUBLE_EQ(state.wrench_base.wrench.force.x, 0.0);
  for (const double position : state.joint_state.position)
  {
    EXPECT_DOUBLE_EQ(position, 0.0);
  }
  for (const double velocity : state.joint_state.velocity)
  {
    EXPECT_DOUBLE_EQ(velocity, 0.0);
  }
  EXPECT_TRUE(
    state.admittance_position.transform.rotation.w == 1.0);
}

/// 候选超限时整周期拒绝：滤波记忆独立推进，正式积分状态与输出快照不推进。
/// 当前行为：正常候选被拒绝后，下一周期若输入恢复且限值放宽，会重新接受正常候选；
/// 锁存原因只用于诊断，不代表自动恢复被禁止。执行策略层面的恢复门控留待下一轮。
TEST_F(AdmittanceControllerTest, candidate_limit_rejects_integration_but_filter_advances)
{
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 先运行一个正常周期，得到非零正式积分和命令偏移。
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto formal_accelerations = controller_->rule_state().joint_state.effort;
  const auto formal_admittance_position = controller_->rule_state().admittance_position;
  const auto last_before = controller_->last_commanded();
  double initial_offset = 0.0;
  for (const double position : formal_positions)
  {
    initial_offset += std::abs(position);
  }
  ASSERT_GT(initial_offset, 0.0);

  // 收紧导纳位置偏移阈值，下一周期整周期拒绝。
  const auto limit_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-9));
  ASSERT_TRUE(limit_result.successful) << limit_result.reason;
  controller_->apply_rule_parameters();

  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);
  const auto & limit_detail = controller_->cycle_fault_detail();
  EXPECT_EQ(limit_detail.reason, admittance_controller::StopReason::AdmittanceLimit);
  EXPECT_GE(limit_detail.joint, 0);
  EXPECT_LT(limit_detail.joint, static_cast<int>(joint_names_.size()));
  EXPECT_EQ(limit_detail.component, -1);
  EXPECT_GT(limit_detail.value, limit_detail.limit);
  EXPECT_GT(limit_detail.limit, 0.0);

  // 候选被拒绝：正式积分与正式输出快照保持上一个成功周期的值。
  const auto & state = controller_->rule_state();
  EXPECT_EQ(state.joint_state.position, formal_positions);
  EXPECT_EQ(state.joint_state.velocity, formal_velocities);
  EXPECT_EQ(state.joint_state.effort, formal_accelerations);
  EXPECT_DOUBLE_EQ(
    state.admittance_position.transform.translation.x,
    formal_admittance_position.transform.translation.x);
  EXPECT_DOUBLE_EQ(
    state.admittance_position.transform.rotation.w,
    formal_admittance_position.transform.rotation.w);

  // 滤波记忆独立提交：有效测量已经反映在滤波输出中。
  const auto & wrench = state.wrench_base.wrench;
  const double wrench_abs_sum = std::abs(wrench.force.x) + std::abs(wrench.force.y) +
                                std::abs(wrench.force.z) + std::abs(wrench.torque.x) +
                                std::abs(wrench.torque.y) + std::abs(wrench.torque.z);
  EXPECT_GT(wrench_abs_sum, 0.0);

  // 候选已完整算出但被丢弃：候选缓冲非零，候选标记已清除。
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_EQ(controller_->rule_candidate_cycle(), 0u);
  double candidate_acceleration_abs_sum = 0.0;
  for (const double acceleration : controller_->rule_candidate_output().joint_acceleration_offset)
  {
    candidate_acceleration_abs_sum += std::abs(acceleration);
  }
  EXPECT_GT(candidate_acceleration_abs_sum, 0.0);

  // 拒绝候选时保持上一次已写命令，不写入名义参考；last_commanded_ 在写入后同步。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i], last_before.positions[i]);
    EXPECT_DOUBLE_EQ(
      controller_->last_commanded().positions[i],
      controller_->command_to_write().positions[i]);
  }

  // 拒绝后已进入 Fault；放宽阈值也不会自动恢复，正式积分保持最后一次提交值。
  const auto parameter_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 1.0));
  ASSERT_TRUE(parameter_result.successful) << parameter_result.reason;
  controller_->apply_rule_parameters();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 非有限力测量不进入滤波，也不推进积分；恢复有效测量后正常继续。
TEST_F(AdmittanceControllerTest, invalid_ft_measurement_does_not_commit_filter_or_integration)
{
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  // 先运行一个有效周期，建立非零积分与滤波状态。
  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto formal_accelerations = controller_->rule_state().joint_state.effort;
  const auto wrench_before = controller_->rule_state().wrench_base.wrench;
  std::this_thread::sleep_for(std::chrono::milliseconds(5));

  // Inf 不会被旧回退逻辑置零，必须由原始有效性检查拒绝。
  fts_state_values_[0] = std::numeric_limits<double>::infinity();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::InvalidInput);
  const auto & ft_detail = controller_->cycle_fault_detail();
  EXPECT_EQ(ft_detail.reason, admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(ft_detail.joint, -1);
  EXPECT_EQ(ft_detail.component, 0);
  EXPECT_TRUE(std::isinf(ft_detail.value));
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_FALSE(controller_->cycle_candidate_valid());
  EXPECT_FALSE(controller_->cycle_candidate_accepted());
  // 没有本周期候选：候选缓冲被清为 NaN，不能把旧候选显示成新结果。
  EXPECT_TRUE(std::isnan(controller_->candidate_command().positions[0]));

  const auto & validity = controller_->validity_log();
  const size_t flags = 3 * joint_names_.size() + 6;
  EXPECT_EQ(validity.data[flags + 11], 0);  // candidate_valid
  EXPECT_EQ(validity.data[flags + 12], 0);  // candidate_accepted
  EXPECT_EQ(
    validity.data[flags + 14],
    static_cast<int32_t>(admittance_controller::CommandSource::None));
  EXPECT_EQ(
    validity.data[flags + 15],
    static_cast<int32_t>(admittance_controller::StopReason::InvalidInput));
  EXPECT_EQ(validity.data[flags + 16], -1);
  EXPECT_EQ(validity.data[flags + 17], 0);

  // 无效 FT 不进入滤波：正式积分与滤波输出都保持上一个成功周期的值。
  const auto & rejected_state = controller_->rule_state();
  EXPECT_EQ(rejected_state.joint_state.position, formal_positions);
  EXPECT_EQ(rejected_state.joint_state.velocity, formal_velocities);
  EXPECT_EQ(rejected_state.joint_state.effort, formal_accelerations);
  EXPECT_DOUBLE_EQ(
    rejected_state.wrench_base.wrench.force.x, wrench_before.force.x);
  EXPECT_DOUBLE_EQ(
    rejected_state.wrench_base.wrench.torque.z, wrench_before.torque.z);

  // 恢复有效测量也不会自动回到 Running；Fault 需要显式恢复和启动。
  fts_state_values_[0] = 5.0;
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 异常策略输出也必须通过最终检查；保持命令无效时不写接口、不更新快照。
TEST_F(AdmittanceControllerTest, invalid_hold_command_is_not_written)
{
  SetUpController("test_admittance_controller");
  // 明确让初始命令基准高于下面人为收紧的上界，不依赖夹具默认反馈值。
  joint_state_values_[0] = 1.0;
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;

  // 让“保持上一次命令”的输出违反新设置的关节位置限制。
  controller_->set_test_joint_limit(0, false, true, 0.0, 0.5);
  const auto last_before = controller_->last_commanded();
  ASSERT_GT(last_before.positions[0], 0.5);

  // 触发输入故障，进入异常策略分支。
  fts_state_values_[0] = std::numeric_limits<double>::infinity();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);

  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::InvalidInput);
  // 没有写入，因此 last_commanded_ 不推进；命令历史差分基准失效。
  EXPECT_DOUBLE_EQ(controller_->last_commanded().positions[0], last_before.positions[0]);
  EXPECT_FALSE(controller_->command_history().valid);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 验收：调用一次准备函数后直接丢弃，下一次计算仍从上一次正式积分记忆开始。
/// 周期必须有限且大于 0，并满足配置的允许范围。
TEST_F(AdmittanceControllerTest, period_outside_configured_range_is_rejected)
{
  SetUpController("test_admittance_controller");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto last_before = controller_->last_commanded();

  auto min_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("control_period.min", 0.02));
  ASSERT_TRUE(min_result.successful) << min_result.reason;
  auto max_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("control_period.max", 0.05));
  ASSERT_TRUE(max_result.successful) << max_result.reason;
  controller_->apply_rule_parameters();

  // 第一次周期异常即进入 Fault，并记录具体周期值。
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.0)),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::PeriodAnomaly);
  EXPECT_EQ(
    controller_->cycle_fault_detail().reason,
    admittance_controller::StopReason::PeriodAnomaly);
  EXPECT_EQ(controller_->cycle_fault_detail().value, 0.0);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i], last_before.positions[i]);
  }
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  EXPECT_EQ(controller_->rule_state().joint_state.velocity, formal_velocities);

  // 后续周期不再重新评估正常候选，状态保持 Fault。
  for (const double period_seconds : {0.01, 0.1})
  {
    ASSERT_EQ(
      controller_->update(
        rclcpp::Time(0), rclcpp::Duration::from_seconds(period_seconds)),
      controller_interface::return_type::ERROR);
    EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
    EXPECT_FALSE(controller_->cycle_command_written());
  }
}

/// C4：候选相对上一次命令的位置变化超限时，不能进入正常命令写入路径。
/// 外部基座变换缺失也进入统一故障路径：记录原因、选择保持命令、发布诊断。
TEST_F(AdmittanceControllerTest, external_transform_failure_uses_unified_fault_path)
{
  auto overrides = {
    rclcpp::Parameter("base_transform_topic", std::string("/test/base_transform"))};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  // 先提供有效外部变换，运行一个正常周期得到非零正式积分。
  geometry_msgs::msg::TransformStamped msg;
  msg.header.frame_id = controller_->configured_world_frame();
  msg.child_frame_id = controller_->configured_base_frame();
  msg.header.stamp = builtin_interfaces::msg::Time();
  controller_->inject_base_transform(msg);
  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), period),
    controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto last_before = controller_->last_commanded();

  // 移除外部变换后进入统一故障路径。
  controller_->clear_base_transform();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), period),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::InvalidInput);
  EXPECT_TRUE(controller_->input_validity().base_transform_checked);
  EXPECT_FALSE(controller_->input_validity().base_transform_valid);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);

  // 保持命令来自上一次已写命令，不是名义参考；写入后才更新 last_commanded_。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i], last_before.positions[i]);
    EXPECT_DOUBLE_EQ(
      controller_->last_commanded().positions[i],
      controller_->command_to_write().positions[i]);
  }

  // 候选未被接受，正式积分保持上一个成功周期的值。
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 外部变换方向错误与过期也走同一故障路径。
TEST_F(AdmittanceControllerTest, external_transform_direction_and_age_are_faults)
{
  auto overrides = {
    rclcpp::Parameter("base_transform_topic", std::string("/test/base_transform")),
    rclcpp::Parameter("base_transform_timeout_s", 0.5)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  // 先提供有效外部变换并运行一个正常周期，建立非零正式积分。
  geometry_msgs::msg::TransformStamped msg;
  msg.header.frame_id = controller_->configured_world_frame();
  msg.child_frame_id = controller_->configured_base_frame();
  msg.header.stamp = builtin_interfaces::msg::Time();
  controller_->inject_base_transform(msg);
  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), period),
    controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;

  // 方向错误。
  msg.header.frame_id = "wrong_parent";
  msg.child_frame_id = "wrong_child";
  controller_->inject_base_transform(msg);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), period),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);

  // 已经进入 Fault 后不再评估新的变换；状态和正式积分保持不变。
  msg.header.frame_id = controller_->configured_world_frame();
  msg.child_frame_id = controller_->configured_base_frame();
  msg.header.stamp = builtin_interfaces::msg::Time();
  controller_->inject_base_transform(msg);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(10, 0, RCL_ROS_TIME), period),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 参数更新不清零正式积分，但会丢弃旧候选，防止跨参数版本提交。
TEST_F(AdmittanceControllerTest, parameter_update_discards_pending_candidate)
{
  SetUpController("test_admittance_controller");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto current = controller_->computed_joint_state();
  const auto reference = controller_->reference_command();
  const auto measured = controller_->computed_ft_values();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.resize(joint_names_.size());
  candidate.velocities.resize(joint_names_.size());
  candidate.accelerations.resize(joint_names_.size());
  ASSERT_EQ(
    controller_->prepare_rule_candidate(current, measured, reference, period, candidate),
    admittance_controller::StopReason::None);
  EXPECT_TRUE(controller_->rule_candidate_valid());

  const auto parameter_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.mass", std::vector<double>{6.0, 6.0, 6.0, 1.0, 1.0, 1.0}));
  ASSERT_TRUE(parameter_result.successful) << parameter_result.reason;
  controller_->apply_rule_parameters();

  // 旧候选不得跨参数版本提交；正式积分没有被清零（本来就是零）。
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_FALSE(controller_->commit_rule_candidate());
  for (const double position : controller_->rule_state().joint_state.position)
  {
    EXPECT_DOUBLE_EQ(position, 0.0);
  }
}

/// 故障锁存首次原因；后续故障不覆盖，生命周期切换时清除。
TEST_F(AdmittanceControllerTest, latches_first_fault_reason)
{
  SetUpController("test_admittance_controller");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = std::numeric_limits<double>::infinity();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::InvalidInput);

  // Fault 状态不再评估新的正常候选；第二次异常不会覆盖首次锁存原因。
  fts_state_values_[0] = 5.0;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.0)),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::InvalidInput);

  // 生命周期切换时清除锁存。
  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  EXPECT_EQ(controller_->latched_fault_reason(), admittance_controller::StopReason::None);
}

TEST_F(AdmittanceControllerTest, candidate_step_limit_rejects_commit)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 先运行一个正常周期，建立非零正式积分和命令偏移。
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto formal_accelerations = controller_->rule_state().joint_state.effort;
  const auto last_before = controller_->last_commanded();
  std::this_thread::sleep_for(std::chrono::milliseconds(5));

  // 收紧位置步长阈值，下一周期整周期拒绝。
  const auto limit_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_step", 1e-9));
  ASSERT_TRUE(limit_result.successful) << limit_result.reason;
  controller_->apply_rule_parameters();

  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::StepLimit);
  const auto & step_detail = controller_->cycle_fault_detail();
  EXPECT_EQ(step_detail.reason, admittance_controller::StopReason::StepLimit);
  EXPECT_GE(step_detail.joint, 0);
  EXPECT_LT(step_detail.joint, static_cast<int>(joint_names_.size()));
  EXPECT_EQ(step_detail.component, -1);
  EXPECT_GT(std::abs(step_detail.value), step_detail.limit);
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  // 候选完整生成但被拒绝：日志区分“有候选”和“已接受”。
  EXPECT_TRUE(controller_->cycle_candidate_valid());
  EXPECT_FALSE(controller_->cycle_candidate_accepted());
  EXPECT_GT(controller_->cycle_candidate_cycle(), 0u);
  EXPECT_TRUE(std::isfinite(controller_->candidate_command().positions[0]));
  const auto & validity = controller_->validity_log();
  const size_t flags = 3 * joint_names_.size() + 6;
  EXPECT_EQ(validity.data[flags + 11], 1);
  EXPECT_EQ(validity.data[flags + 12], 0);
  EXPECT_GT(validity.data[flags + 13], 0);
  EXPECT_EQ(
    validity.data[flags + 14],
    static_cast<int32_t>(admittance_controller::CommandSource::None));
  EXPECT_EQ(
    validity.data[flags + 15],
    static_cast<int32_t>(admittance_controller::StopReason::StepLimit));

  // 候选已完整算出，但未提交：正式积分保持上一个成功周期的值。
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  EXPECT_EQ(controller_->rule_state().joint_state.velocity, formal_velocities);
  EXPECT_EQ(controller_->rule_state().joint_state.effort, formal_accelerations);
  // 约束检查失败不回滚有效滤波更新：本周期测量仍进入滤波输出。
  const auto & wrench = controller_->rule_state().wrench_base.wrench;
  EXPECT_GT(
    std::abs(wrench.force.x) + std::abs(wrench.force.y) + std::abs(wrench.force.z),
    0.0);
  double candidate_acceleration_abs_sum = 0.0;
  for (const double acceleration : controller_->rule_candidate_output().joint_acceleration_offset)
  {
    candidate_acceleration_abs_sum += std::abs(acceleration);
  }
  EXPECT_GT(candidate_acceleration_abs_sum, 0.0);

  // 保持命令来自上一次已写命令，不是候选缓冲，也不是名义参考。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i], last_before.positions[i]);
  }

  // 放宽阈值不会自动恢复；正式积分保持在拒绝前的提交值。
  const auto recover_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_step", 0.0));
  ASSERT_TRUE(recover_result.successful) << recover_result.reason;
  controller_->apply_rule_parameters();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// C3/C4：连续关节的步长按最短角度差计算；关节位置限制单独检查。
/// 验收：成功提交的积分状态必须对应本周期实际选定的正常命令。
TEST_F(AdmittanceControllerTest, committed_state_matches_written_command)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    const auto & state = controller_->rule_state();
    const auto & reference = controller_->reference_command();
    const auto & command = controller_->command_to_write();
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      // 正式积分记忆 = 实际写出的命令 − 本周期参考。
      EXPECT_NEAR(
        state.joint_state.position[i], command.positions[i] - reference.positions[i], 1e-15);
      EXPECT_NEAR(
        state.joint_state.velocity[i], command.velocities[i] - reference.velocities[i], 1e-15);
      EXPECT_NEAR(
        state.joint_state.effort[i], command.accelerations[i] - reference.accelerations[i], 1e-15);
      EXPECT_DOUBLE_EQ(controller_->last_commanded().positions[i], command.positions[i]);
    }
    // 与虚拟硬件一致：命令接口收到的就是选定命令。
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      EXPECT_DOUBLE_EQ(joint_command_values_[i], command.positions[i]);
    }
  }
}

/// 故障保持使用上一次已写命令，而不是名义参考。
TEST_F(AdmittanceControllerTest, fault_hold_uses_last_command_not_reference)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const auto last_command = controller_->last_commanded();
  const auto reference = controller_->reference_command();
  double difference = 0.0;
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    difference += std::abs(last_command.positions[i] - reference.positions[i]);
  }
  ASSERT_GT(difference, 0.0) << "需要先产生一个不同于名义参考的正常命令";

  fts_state_values_[0] = std::numeric_limits<double>::infinity();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i], last_command.positions[i]);
  }
}

TEST_F(AdmittanceControllerTest, candidate_executability_checks_limits)
{
  SetUpController("test_admittance_controller");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto parameter_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_step", 0.1));
  ASSERT_TRUE(parameter_result.successful) << parameter_result.reason;
  controller_->apply_rule_parameters();

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_last_position(i, 0.0);
  }

  // 连续关节：原始差值为 2π−0.02，环绕后为 −0.02，应通过步长检查。
  controller_->set_test_joint_limit(0, true, false, 0.0, 0.0);
  controller_->set_test_last_position(0, -M_PI + 0.01);
  candidate.positions[0] = M_PI - 0.01;
  admittance_controller::FaultDetail detail;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::None);

  // 同样数值若不是连续关节，按直接差值处理，应超限，并记录关节与阈值。
  controller_->set_test_joint_limit(0, false, false, 0.0, 0.0);
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::StepLimit);
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::StepLimit);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_EQ(detail.component, -1);
  EXPECT_GT(std::abs(detail.value), detail.limit);

  // 关节位置限制优先拒绝，并记录越界关节与边界。
  controller_->set_test_joint_limit(0, false, true, 0.5, 1.0);
  candidate.positions[0] = 0.0;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::JointLimit);
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::JointLimit);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.limit, 0.5);
}

TEST_F(AdmittanceControllerTest, discarded_candidate_does_not_advance_formal_memory)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 建立非零正式积分后，记录正式状态。
  const std::vector<double> formal_positions = controller_->rule_state().joint_state.position;
  const std::vector<double> formal_velocities = controller_->rule_state().joint_state.velocity;
  const std::vector<double> formal_accelerations = controller_->rule_state().joint_state.effort;

  const auto current = controller_->computed_joint_state();
  const auto reference = controller_->reference_command();
  const auto measured = controller_->computed_ft_values();

  trajectory_msgs::msg::JointTrajectoryPoint candidate_a;
  candidate_a.positions.resize(joint_names_.size());
  candidate_a.velocities.resize(joint_names_.size());
  candidate_a.accelerations.resize(joint_names_.size());
  ASSERT_EQ(
    controller_->prepare_rule_candidate(current, measured, reference, period, candidate_a),
    admittance_controller::StopReason::None);
  EXPECT_TRUE(controller_->rule_candidate_valid());

  // 候选命令只由本周期参考 + core_next_/core_output_candidate_ 组装。
  const admittance_controller::AdmittanceMemory candidate_memory_a =
    controller_->rule_candidate_memory();
  const admittance_controller::AdmittanceOutput candidate_output_a =
    controller_->rule_candidate_output();
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    EXPECT_DOUBLE_EQ(
      candidate_a.positions[i],
      reference.positions[i] + candidate_memory_a.joint_position_offset[idx]);
    EXPECT_DOUBLE_EQ(
      candidate_a.velocities[i],
      reference.velocities[i] + candidate_memory_a.joint_velocity_offset[idx]);
    EXPECT_DOUBLE_EQ(
      candidate_a.accelerations[i],
      reference.accelerations[i] + candidate_output_a.joint_acceleration_offset[idx]);
  }

  // 尚未提交：正式积分与正式输出完全不变。
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  EXPECT_EQ(controller_->rule_state().joint_state.velocity, formal_velocities);
  EXPECT_EQ(controller_->rule_state().joint_state.effort, formal_accelerations);

  // 直接丢弃候选；正式状态仍不变。
  controller_->discard_rule_candidate();
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  EXPECT_EQ(controller_->rule_state().joint_state.velocity, formal_velocities);
  EXPECT_EQ(controller_->rule_state().joint_state.effort, formal_accelerations);

  // 相同输入再次准备：仍从同一正式积分记忆开始，候选与第一次一致。
  trajectory_msgs::msg::JointTrajectoryPoint candidate_b;
  candidate_b.positions.resize(joint_names_.size());
  candidate_b.velocities.resize(joint_names_.size());
  candidate_b.accelerations.resize(joint_names_.size());
  ASSERT_EQ(
    controller_->prepare_rule_candidate(current, measured, reference, period, candidate_b),
    admittance_controller::StopReason::None);
  EXPECT_EQ(candidate_b.positions, candidate_a.positions);
  EXPECT_EQ(candidate_b.velocities, candidate_a.velocities);
  EXPECT_EQ(candidate_b.accelerations, candidate_a.accelerations);

  // 提交后正式状态才更新为候选值。
  const admittance_controller::AdmittanceMemory candidate_memory_b =
    controller_->rule_candidate_memory();
  const admittance_controller::AdmittanceOutput candidate_output_b =
    controller_->rule_candidate_output();
  ASSERT_TRUE(controller_->commit_rule_candidate());
  EXPECT_FALSE(controller_->rule_candidate_valid());
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto idx = static_cast<Eigen::Index>(i);
    EXPECT_DOUBLE_EQ(
      controller_->rule_state().joint_state.position[i],
      candidate_memory_b.joint_position_offset[idx]);
    EXPECT_DOUBLE_EQ(
      controller_->rule_state().joint_state.velocity[i],
      candidate_memory_b.joint_velocity_offset[idx]);
    EXPECT_DOUBLE_EQ(
      controller_->rule_state().joint_state.effort[i],
      candidate_output_b.joint_acceleration_offset[idx]);
  }
}

/// 准备成功但未提交：正式积分、正式输出和命令接口都不变。
TEST_F(AdmittanceControllerTest, prepare_success_does_not_change_formal_state_or_interfaces)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto formal_accelerations = controller_->rule_state().joint_state.effort;
  const auto admittance_position = controller_->rule_state().admittance_position;
  const auto commands_before = joint_command_values_;
  const auto last_before = controller_->last_commanded();

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.resize(joint_names_.size());
  candidate.velocities.resize(joint_names_.size());
  candidate.accelerations.resize(joint_names_.size());
  ASSERT_EQ(
    controller_->prepare_rule_candidate(
      controller_->computed_joint_state(), controller_->computed_ft_values(),
      controller_->reference_command(), period, candidate),
    admittance_controller::StopReason::None);
  EXPECT_TRUE(controller_->rule_candidate_valid());

  // 仅准备、不提交：正式状态与接口命令都不变。
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  EXPECT_EQ(controller_->rule_state().joint_state.velocity, formal_velocities);
  EXPECT_EQ(controller_->rule_state().joint_state.effort, formal_accelerations);
  EXPECT_DOUBLE_EQ(
    controller_->rule_state().admittance_position.transform.rotation.w,
    admittance_position.transform.rotation.w);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(joint_command_values_[i], commands_before[i]);
    EXPECT_DOUBLE_EQ(
      controller_->last_commanded().positions[i], last_before.positions[i]);
  }

  controller_->discard_rule_candidate();
}

/// 重复提交与跨周期提交都在写接口前被拒绝。
TEST_F(AdmittanceControllerTest, duplicate_and_cross_cycle_commit_are_rejected)
{
  SetUpController("test_admittance_controller");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  fts_state_values_[0] = 5.0;
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.resize(joint_names_.size());
  candidate.velocities.resize(joint_names_.size());
  candidate.accelerations.resize(joint_names_.size());

  const auto current = controller_->computed_joint_state();
  const auto reference = controller_->reference_command();
  const auto measured = controller_->computed_ft_values();
  ASSERT_EQ(
    controller_->prepare_rule_candidate(current, measured, reference, period, candidate),
    admittance_controller::StopReason::None);
  ASSERT_TRUE(controller_->commit_rule_candidate());

  const auto formal_after_commit = controller_->rule_state().joint_state.position;
  const auto commands_after_commit = joint_command_values_;
  // 重复提交：没有待提交候选，正式状态与接口不变。
  EXPECT_FALSE(controller_->commit_rule_candidate());
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_after_commit);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(joint_command_values_[i], commands_after_commit[i]);
  }

  // 跨周期：新候选生成后，用一个失败周期使其失效，再提交旧候选必须失败。
  ASSERT_EQ(
    controller_->prepare_rule_candidate(current, measured, reference, period, candidate),
    admittance_controller::StopReason::None);
  EXPECT_EQ(
    controller_->prepare_rule_candidate(
      current, measured, reference, rclcpp::Duration::from_seconds(0.0), candidate),
    admittance_controller::StopReason::PeriodAnomaly);
  EXPECT_FALSE(controller_->commit_rule_candidate());
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_after_commit);
}

/// 重置后旧候选不能提交。
TEST_F(AdmittanceControllerTest, reset_rejects_old_candidate)
{
  SetUpController("test_admittance_controller");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.resize(joint_names_.size());
  candidate.velocities.resize(joint_names_.size());
  candidate.accelerations.resize(joint_names_.size());
  ASSERT_EQ(
    controller_->prepare_rule_candidate(
      controller_->computed_joint_state(), controller_->computed_ft_values(),
      controller_->reference_command(), rclcpp::Duration::from_seconds(0.01), candidate),
    admittance_controller::StopReason::None);
  EXPECT_TRUE(controller_->rule_candidate_valid());

  controller_->reset_rule();
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_FALSE(controller_->commit_rule_candidate());
  for (const double position : controller_->rule_state().joint_state.position)
  {
    EXPECT_DOUBLE_EQ(position, 0.0);
  }
}

/// 被拒绝周期之后的正常计算仍从最后一次正式积分开始，而不是被拒绝候选。
TEST_F(AdmittanceControllerTest, rejected_cycle_then_normal_starts_from_formal_memory)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;

  auto step_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_step", 1e-9));
  ASSERT_TRUE(step_result.successful) << step_result.reason;
  controller_->apply_rule_parameters();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);

  // 被拒绝的候选确实存在，但从未提交；拒绝后不会自动回到正常跟踪。
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 周期参数通过参数接口热更新，不手动刷新规则参数；收紧与放宽都按新快照生效。
TEST_F(AdmittanceControllerTest, control_period_hot_update_without_manual_refresh)
{
  SetUpController("test_admittance_controller");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;

  // 收紧最大周期：只通过参数接口修改，不调用 apply_rule_parameters()。
  auto parameter_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("control_period.max", 0.005));
  ASSERT_TRUE(parameter_result.successful) << parameter_result.reason;
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::PeriodAnomaly);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);

  // 周期异常已进入 Fault；放宽参数不会自动恢复，正式积分保持最后一次提交值。
  parameter_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("control_period.max", 0.0));
  ASSERT_TRUE(parameter_result.successful) << parameter_result.reason;
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 运行中位置/速度参考 NaN、Inf：不提交正常积分，并记录关节与原因。
TEST_F(AdmittanceControllerTest, runtime_reference_invalidation_is_rejected)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, 0.0);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto formal_accelerations = controller_->rule_state().joint_state.effort;

  const auto expect_reference_fault = [&](bool position, double invalid_value)
  {
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      controller_->set_test_position_reference(i, 0.0);
      controller_->set_test_velocity_reference(i, 0.0);
    }
    if (position)
    {
      controller_->set_test_position_reference(0, invalid_value);
    }
    else
    {
      controller_->set_test_velocity_reference(0, invalid_value);
    }

    EXPECT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
    EXPECT_EQ(
      controller_->cycle_fault_reason(), admittance_controller::StopReason::InvalidInput);
    EXPECT_EQ(controller_->cycle_fault_detail().reason,
              admittance_controller::StopReason::InvalidInput);
    EXPECT_EQ(controller_->cycle_fault_detail().joint, 0);
    EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
    EXPECT_EQ(controller_->rule_state().joint_state.velocity, formal_velocities);
    EXPECT_EQ(controller_->rule_state().joint_state.effort, formal_accelerations);
  };

  expect_reference_fault(true, std::numeric_limits<double>::quiet_NaN());

  // 进入 Fault 后不再评估后续输入；恢复有效参考也不会自动续跑。
  for (const auto & invalid : {std::make_pair(true, std::numeric_limits<double>::infinity()),
                               std::make_pair(false, std::numeric_limits<double>::quiet_NaN()),
                               std::make_pair(false, std::numeric_limits<double>::infinity())})
  {
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      controller_->set_test_position_reference(i, 0.0);
      controller_->set_test_velocity_reference(i, 0.0);
    }
    if (invalid.first)
    {
      controller_->set_test_position_reference(0, invalid.second);
    }
    else
    {
      controller_->set_test_velocity_reference(0, invalid.second);
    }
    EXPECT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
    EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
    EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  }

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, 0.0);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 正常配置必须真正加载 URDF 中的关节类型与位置上下界，而不只是配置成功。
TEST_F(AdmittanceControllerTest, default_configuration_loads_urdf_limits)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  // 与 test_asset_6d_robot_description.hpp 中 KR6 关节的实际 limit 一致，顺序同 joints 参数。
  const std::array<double, 6> expected_lower = {
    -2.9670597283903604, -3.3161255787892263, -2.0943951023931953,
    -3.2288591161895095, -2.0943951023931953, -6.1086523819801535};
  const std::array<double, 6> expected_upper = {
    2.9670597283903604, 0.7853981633974483, 2.722713633111154,
    3.2288591161895095, 2.0943951023931953, 6.1086523819801535};

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto & limit = controller_->joint_limit(i);
    EXPECT_TRUE(limit.matched) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.type, "revolute") << "joint: " << joint_names_[i];
    EXPECT_FALSE(limit.continuous) << "joint: " << joint_names_[i];
    EXPECT_TRUE(limit.position_limited) << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.lower, expected_lower[i]) << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.upper, expected_upper[i]) << "joint: " << joint_names_[i];
  }
}

/// 受控关节在 URDF 中不存在时配置失败，不能静默退化为“无位置限制”。
TEST_F(AdmittanceControllerTest, unmatched_controlled_joint_configuration_fails)
{
  const std::vector<std::string> joints = {
    "joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "missing_joint"};
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("joints", joints)}),
    controller_interface::return_type::ERROR);
}

/// robot_description 缺少 <robot> 根节点时明确报错。
TEST_F(AdmittanceControllerTest, missing_robot_root_configuration_fails)
{
  const std::string urdf = "<?xml version=\"1.0\"?><model name=\"not_a_robot\"/>";
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::ERROR);
}

/// 受控关节参数重复时明确报错。
TEST_F(AdmittanceControllerTest, duplicate_controlled_joint_configuration_fails)
{
  const std::vector<std::string> joints = {
    "joint_a1", "joint_a1", "joint_a3", "joint_a4", "joint_a5", "joint_a6"};
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("joints", joints)}),
    controller_interface::return_type::ERROR);
}

/// 模型内出现重复同名关节时明确报错。
TEST_F(AdmittanceControllerTest, duplicate_urdf_joint_configuration_fails)
{
  const std::string urdf = duplicate_joint_definition(
    ros2_control_test_assets::valid_6d_robot_urdf, "joint_a1");
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::ERROR);
}

/// 受控关节类型不是可控制的活动关节时配置失败。
TEST_F(AdmittanceControllerTest, unsupported_joint_type_configuration_fails)
{
  const std::string urdf = replace_first(
    ros2_control_test_assets::valid_6d_robot_urdf, "type=\"revolute\"", "type=\"fixed\"");
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::ERROR);
}

/// 非连续关节缺少位置限制时配置失败。
TEST_F(AdmittanceControllerTest, missing_joint_limit_configuration_fails)
{
  const std::string urdf = make_urdf_with_joint_limit("joint_a1", "", false);
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::ERROR);
}

/// 非连续关节位置限制非有限时配置失败。
TEST_F(AdmittanceControllerTest, nonfinite_joint_limit_configuration_fails)
{
  const std::string urdf = make_urdf_with_joint_limit(
    "joint_a1", "<limit effort=\"0\" lower=\"nan\" upper=\"1.0\" velocity=\"1.0\"/>", false);
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::ERROR);
}

/// 非连续关节上下界颠倒时配置失败。
TEST_F(AdmittanceControllerTest, reversed_joint_limit_configuration_fails)
{
  const std::string urdf = make_urdf_with_joint_limit(
    "joint_a1", "<limit effort=\"0\" lower=\"1.0\" upper=\"-1.0\" velocity=\"1.0\"/>", false);
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::ERROR);
}

/// 非连续关节上下界相等（没有可用区间）时配置失败。
TEST_F(AdmittanceControllerTest, degenerate_joint_limit_configuration_fails)
{
  const std::string urdf = make_urdf_with_joint_limit(
    "joint_a1", "<limit effort=\"0\" lower=\"0.5\" upper=\"0.5\" velocity=\"1.0\"/>", false);
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::ERROR);
}

/// 合法的连续关节即使没有位置限制也可以配置；只有确实匹配到 continuous 才允许无边界。
TEST_F(AdmittanceControllerTest, continuous_joint_without_limit_is_configurable)
{
  const std::string urdf = make_urdf_with_joint_limit("joint_a1", "", true);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto & limit = controller_->joint_limit(0);
  EXPECT_TRUE(limit.matched);
  EXPECT_EQ(limit.type, "continuous");
  EXPECT_TRUE(limit.continuous);
  EXPECT_FALSE(limit.position_limited);
  // 其他受控关节仍按 URDF 加载位置限制。
  for (size_t i = 1; i < joint_names_.size(); ++i)
  {
    EXPECT_TRUE(controller_->joint_limit(i).position_limited) << "joint: " << joint_names_[i];
  }
}

/// 按关节数组长度必须与 joints 一致；长度不符时拒绝整个配置。
TEST_F(AdmittanceControllerTest, per_joint_limit_array_length_mismatch_fails)
{
  const std::vector<double> wrong_length = {1.0, 1.0, 1.0, 1.0, 1.0};
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.max_joint_position_offset_array", wrong_length)}),
    controller_interface::return_type::ERROR);
}

/// 数组中的 0 不再表示“禁用”，而是无效限值；禁用统一使用 enable 标志。
TEST_F(AdmittanceControllerTest, zero_per_joint_limit_fails_configuration)
{
  const std::vector<double> with_zero = {1.0, 1.0, 0.0, 1.0, 1.0, 1.0};
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.max_joint_position_offset_array", with_zero)}),
    controller_interface::return_type::ERROR);
}

/// 启用加速度限制时必须显式给出每关节上限；不能从模型猜测。
TEST_F(AdmittanceControllerTest, acceleration_limit_requires_explicit_array)
{
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.enable_joint_acceleration_limit", true)}),
    controller_interface::return_type::ERROR);
}

/// 配置成功后能逐关节看到来源；默认禁用项明确标为 disabled。
TEST_F(AdmittanceControllerTest, configuration_reports_limit_sources)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto & limit = controller_->joint_limit(i);
    EXPECT_TRUE(limit.position_check_enabled) << "joint: " << joint_names_[i];
    EXPECT_TRUE(limit.position_limited) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.position_source, "urdf") << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.runtime_lower, limit.lower) << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.runtime_upper, limit.upper) << "joint: " << joint_names_[i];
    EXPECT_FALSE(limit.velocity_check_enabled) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.velocity_source, "disabled") << "joint: " << joint_names_[i];
    EXPECT_FALSE(limit.acceleration_check_enabled) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.acceleration_source, "disabled") << "joint: " << joint_names_[i];
    EXPECT_FALSE(limit.step_limited) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.step_source, "disabled") << "joint: " << joint_names_[i];
    EXPECT_FALSE(limit.velocity_step_limited) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.velocity_step_source, "disabled") << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.position_offset_source, "disabled") << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.velocity_offset_source, "disabled") << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.acceleration_offset_source, "disabled") << "joint: " << joint_names_[i];
  }
}

/// 数组优先于旧标量；位置余量把 URDF 边界收缩为运行边界，并在原始边界处拒绝。
TEST_F(AdmittanceControllerTest, position_margin_shrinks_runtime_bounds)
{
  const std::vector<double> margins(joint_names_.size(), 0.1);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.joint_position_margin", margins)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto & limit = controller_->joint_limit(i);
    EXPECT_EQ(limit.position_source, "urdf+margin") << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.margin, 0.1) << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.runtime_lower, limit.lower + 0.1) << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.runtime_upper, limit.upper - 0.1) << "joint: " << joint_names_[i];
  }

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);

  const auto & limit0 = controller_->joint_limit(0);
  admittance_controller::FaultDetail detail;
  // 恰好等于运行上界通过。
  candidate.positions[0] = limit0.runtime_upper;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::None);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::Pass);

  // 超过运行上界 1 ulp 即拒绝，不使用容差放宽余量边界。
  candidate.positions[0] =
    std::nextafter(limit0.runtime_upper, std::numeric_limits<double>::infinity());
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::JointLimit);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.limit, limit0.runtime_upper);

  // 落在余量区内（运行上界与 URDF 上界之间）同样按运行边界拒绝。
  candidate.positions[0] = limit0.runtime_upper + 0.5 * limit0.margin;
  EXPECT_LT(candidate.positions[0], limit0.upper);
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::JointLimit);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.limit, limit0.runtime_upper);
}

/// 最终速度上限取模型值与控制器值中的更严格者，并按关节拒绝。
TEST_F(AdmittanceControllerTest, velocity_limit_uses_stricter_source)
{
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
       rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto & limit = controller_->joint_limit(i);
    EXPECT_TRUE(limit.velocity_check_enabled) << "joint: " << joint_names_[i];
    EXPECT_TRUE(limit.velocity_limited) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.velocity_source, "model+controller") << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.max_velocity, 1.0) << "joint: " << joint_names_[i];
  }

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.velocities[0] = 2.0;

  admittance_controller::FaultDetail detail;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::VelocityLimit);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.limit, 1.0);

  candidate.velocities[0] = 0.5;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::None);
}

/// 只启用速度检查而不提供控制器数组时，使用 URDF 模型上限。
TEST_F(AdmittanceControllerTest, velocity_limit_can_come_from_model_only)
{
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.enable_joint_velocity_limit", true)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  // joint_a1 的 URDF velocity。
  const auto & limit = controller_->joint_limit(0);
  EXPECT_TRUE(limit.velocity_limited);
  EXPECT_TRUE(limit.model_velocity_limited);
  EXPECT_EQ(limit.velocity_source, "model");
  EXPECT_DOUBLE_EQ(limit.max_velocity, 6.283185307179586);
}

/// 启用速度检查后，某个关节既无模型上限也无控制器上限时配置失败。
TEST_F(AdmittanceControllerTest, velocity_limit_requires_a_source)
{
  const std::string urdf = replace_first(
    ros2_control_test_assets::valid_6d_robot_urdf,
    "velocity=\"6.283185307179586\"", "velocity=\"0\"");
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("robot_description", urdf),
       rclcpp::Parameter("admittance.enable_joint_velocity_limit", true)}),
    controller_interface::return_type::ERROR);
}

/// 位置余量加入后必须仍有可用区间。
TEST_F(AdmittanceControllerTest, excessive_position_margin_fails_configuration)
{
  const std::vector<double> margins(joint_names_.size(), 10.0);
  EXPECT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.joint_position_margin", margins)}),
    controller_interface::return_type::ERROR);
}

/// evaluate_candidate() 只读、结果分类明确，并按固定约束优先级返回。
TEST_F(AdmittanceControllerTest, evaluate_candidate_result_types_and_priority)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);

  const size_t num_joints = joint_names_.size();
  admittance_controller::AdmittanceMemory memory(num_joints);
  admittance_controller::AdmittanceOutput output(num_joints);
  admittance_controller::AdmittanceLimitSnapshot limits;
  limits.max_position_offset.assign(num_joints, 0.1);
  limits.max_velocity_offset.assign(num_joints, 0.2);
  limits.max_acceleration_offset.assign(num_joints, 0.3);

  memory.joint_position_offset[1] = 0.5;
  memory.joint_velocity_offset[0] = 0.5;
  output.joint_acceleration_offset[2] = 0.5;

  const Eigen::VectorXd memory_before = memory.joint_position_offset;
  const auto first = controller_->evaluate_rule_candidate_with_limits(
    memory, output, 0.01, limits);
  const auto second = controller_->evaluate_rule_candidate_with_limits(
    memory, output, 0.01, limits);

  EXPECT_EQ(first.reason, admittance_controller::StopReason::AdmittanceLimit);
  EXPECT_EQ(first.status, admittance_controller::CheckStatus::ConstraintViolation);
  EXPECT_EQ(first.constraint, admittance_controller::ConstraintType::OffsetPosition);
  EXPECT_EQ(first.joint, 1);
  EXPECT_DOUBLE_EQ(first.value, 0.5);
  EXPECT_DOUBLE_EQ(first.limit, 0.1);
  EXPECT_DOUBLE_EQ(first.allowed_lower, -0.1);
  EXPECT_DOUBLE_EQ(first.allowed_upper, 0.1);
  EXPECT_EQ(first.reason, second.reason);
  EXPECT_EQ(first.constraint, second.constraint);
  EXPECT_EQ(first.joint, second.joint);
  EXPECT_TRUE(memory.joint_position_offset.isApprox(memory_before));

  // 位置修正恢复后，速度修正优先于加速度修正。
  memory.joint_position_offset[1] = 0.0;
  auto detail = controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::OffsetVelocity);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -0.2);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 0.2);

  memory.joint_velocity_offset[0] = 0.0;
  detail = controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::OffsetAcceleration);
  EXPECT_EQ(detail.joint, 2);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -0.3);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 0.3);

  output.joint_acceleration_offset[2] = 0.0;
  detail = controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::None);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::Pass);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::None);

  // 非有限值属于输入错误，不伪装成约束违反。
  memory.joint_position_offset[0] = std::numeric_limits<double>::quiet_NaN();
  detail = controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::InputError);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::None);
}

/// check_final_command() 区分位置/速度/加速度约束，并遵守固定优先级。
TEST_F(AdmittanceControllerTest, final_check_result_types_and_priority)
{
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  const std::vector<double> acceleration_limits(joint_names_.size(), 0.5);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter(
         "chainable_command_interfaces",
         std::vector<std::string>{"position", "velocity", "acceleration"}),
       rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
       rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits),
       rclcpp::Parameter("admittance.enable_joint_acceleration_limit", true),
       rclcpp::Parameter("admittance.max_joint_acceleration", acceleration_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.positions[1] = controller_->joint_limit(1).runtime_upper + 1.0;
  candidate.velocities[0] = 2.0;
  candidate.accelerations[2] = 1.0;

  admittance_controller::FaultDetail detail;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::JointLimit);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::ConstraintViolation);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::CommandPosition);
  EXPECT_EQ(detail.joint, 1);
  EXPECT_DOUBLE_EQ(
    detail.allowed_lower, controller_->joint_limit(1).runtime_lower);
  EXPECT_DOUBLE_EQ(
    detail.allowed_upper, controller_->joint_limit(1).runtime_upper);

  candidate.positions[1] = 0.0;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::VelocityLimit);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::CommandVelocity);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -1.0);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 1.0);

  candidate.velocities[0] = 0.0;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::AccelerationLimit);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::CommandAcceleration);
  EXPECT_EQ(detail.joint, 2);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -0.5);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 0.5);

  candidate.accelerations[2] = 0.0;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::None);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::Pass);

  candidate.positions[0] = std::numeric_limits<double>::infinity();
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::InputError);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::None);
}

/// 单周期速度变化有独立的约束类型和允许范围。
TEST_F(AdmittanceControllerTest, final_check_reports_velocity_step_type)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto set_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_velocity_step", 1e-9));
  ASSERT_TRUE(set_result.successful) << set_result.reason;
  controller_->apply_rule_parameters();

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);

  // 速度步长检查使用位置指令差分速度，而不是命令速度字段。
  admittance_controller::CommandHistory formal_history;
  formal_history.position.assign(joint_names_.size(), 0.0);
  formal_history.velocity.assign(joint_names_.size(), 0.0);
  formal_history.acceleration.assign(joint_names_.size(), 0.0);
  formal_history.valid = true;
  formal_history.velocity_valid = true;
  formal_history.acceleration_valid = true;

  admittance_controller::CommandHistory candidate_history = formal_history;
  candidate_history.velocity[0] = 2.0;

  admittance_controller::FaultDetail detail;
  EXPECT_EQ(
    controller_->check_candidate_command_with_history(
      candidate, formal_history, candidate_history, detail),
    admittance_controller::StopReason::VelocityStepLimit);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::ConstraintViolation);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::CommandStepVelocity);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -1e-9);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 1e-9);
}

/// 同一输入快照重复检查结果一致，且所有正式状态不变。
TEST_F(AdmittanceControllerTest, repeated_checks_are_reproducible_and_read_only)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto formal_accelerations = controller_->rule_state().joint_state.effort;
  const auto last_command = controller_->last_commanded();
  const auto command_values = joint_command_values_;

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.positions[0] = 1e9;

  admittance_controller::FaultDetail first;
  admittance_controller::FaultDetail second;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, first),
    controller_->check_candidate_command(candidate, second));
  EXPECT_EQ(first.reason, second.reason);
  EXPECT_EQ(first.status, second.status);
  EXPECT_EQ(first.constraint, second.constraint);
  EXPECT_EQ(first.joint, second.joint);
  EXPECT_DOUBLE_EQ(first.value, second.value);
  EXPECT_DOUBLE_EQ(first.allowed_lower, second.allowed_lower);
  EXPECT_DOUBLE_EQ(first.allowed_upper, second.allowed_upper);

  // 导纳候选检查同样只读：重复结果一致，正式积分不推进。
  admittance_controller::AdmittanceMemory memory(joint_names_.size());
  admittance_controller::AdmittanceOutput output(joint_names_.size());
  memory.joint_position_offset[0] = 0.5;
  admittance_controller::AdmittanceLimitSnapshot limits;
  limits.max_position_offset.assign(joint_names_.size(), 0.1);
  limits.max_velocity_offset.assign(joint_names_.size(), 0.2);
  limits.max_acceleration_offset.assign(joint_names_.size(), 0.3);
  const auto eval_first =
    controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  const auto eval_second =
    controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(eval_first.reason, eval_second.reason);
  EXPECT_EQ(eval_first.constraint, eval_second.constraint);
  EXPECT_EQ(eval_first.joint, eval_second.joint);

  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  EXPECT_EQ(controller_->rule_state().joint_state.velocity, formal_velocities);
  EXPECT_EQ(controller_->rule_state().joint_state.effort, formal_accelerations);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(controller_->last_commanded().positions[i], last_command.positions[i]);
    EXPECT_DOUBLE_EQ(joint_command_values_[i], command_values[i]);
  }
}

/// 新增枚举值追加在既有日志编号之后，不改动已有原因数值。
TEST_F(AdmittanceControllerTest, new_check_enums_are_appended)
{
  EXPECT_LT(
    static_cast<int>(admittance_controller::StopReason::Unknown),
    static_cast<int>(admittance_controller::StopReason::VelocityLimit));
  EXPECT_LT(
    static_cast<int>(admittance_controller::StopReason::VelocityLimit),
    static_cast<int>(admittance_controller::StopReason::AccelerationLimit));
  EXPECT_LT(
    static_cast<int>(admittance_controller::StopReason::AccelerationLimit),
    static_cast<int>(admittance_controller::StopReason::VelocityStepLimit));
  EXPECT_LT(
    static_cast<int>(admittance_controller::StopReason::VelocityStepLimit),
    static_cast<int>(admittance_controller::StopReason::CommandHistoryInvalid));
  EXPECT_LT(
    static_cast<int>(admittance_controller::StopReason::CommandHistoryInvalid),
    static_cast<int>(admittance_controller::StopReason::WriteFailure));
  EXPECT_EQ(static_cast<int>(admittance_controller::CheckStatus::Pass), 0);
  EXPECT_EQ(static_cast<int>(admittance_controller::ConstraintType::None), 0);
}

/// 导纳位置/速度/加速度偏移逐关节独立检查；边界等于上限时通过，超出 1 ulp 也拒绝。
TEST_F(AdmittanceControllerTest, admittance_offsets_are_checked_per_joint_without_tolerance)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);

  const size_t num_joints = joint_names_.size();
  admittance_controller::AdmittanceMemory memory(num_joints);
  admittance_controller::AdmittanceOutput output(num_joints);
  admittance_controller::AdmittanceLimitSnapshot limits;
  limits.max_position_offset.assign(num_joints, 0.1);
  limits.max_velocity_offset.assign(num_joints, 0.2);
  limits.max_acceleration_offset.assign(num_joints, 0.3);

  // 边界值等于上限：允许通过。
  memory.joint_position_offset[0] = 0.1;
  memory.joint_velocity_offset[1] = 0.2;
  output.joint_acceleration_offset[2] = 0.3;
  auto detail = controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::None);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::Pass);

  // 大于上限 1 ulp 即拒绝，不使用容差放宽限值。
  memory.joint_position_offset[0] = std::nextafter(0.1, 1.0);
  detail = controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::OffsetPosition);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -0.1);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 0.1);

  memory.joint_position_offset[0] = 0.1;
  memory.joint_velocity_offset[1] = std::nextafter(0.2, 1.0);
  detail = controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::OffsetVelocity);
  EXPECT_EQ(detail.joint, 1);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -0.2);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 0.2);

  memory.joint_velocity_offset[1] = 0.2;
  output.joint_acceleration_offset[2] = std::nextafter(0.3, 1.0);
  detail = controller_->evaluate_rule_candidate_with_limits(memory, output, 0.01, limits);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::OffsetAcceleration);
  EXPECT_EQ(detail.joint, 2);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -0.3);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 0.3);
}

/// 位置/速度/加速度任一偏移超限都整份拒绝，且从非零正式积分开始也不推进正式记忆。
TEST_F(AdmittanceControllerTest, position_offset_limit_rejects_without_formal_change)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 非零正式积分基线。
  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto formal_accelerations = controller_->rule_state().joint_state.effort;
  const auto formal_admittance_position = controller_->rule_state().admittance_position;
  const auto last_command = controller_->last_commanded();
  double formal_offset_sum = 0.0;
  for (const double position : formal_positions)
  {
    formal_offset_sum += std::abs(position);
  }
  ASSERT_GT(formal_offset_sum, 0.0);

  // 位置修正超限：整份拒绝，正式积分与正式输出保持拒绝前值。
  const auto set_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12));
  ASSERT_TRUE(set_result.successful) << set_result.reason;
  controller_->apply_rule_parameters();

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);
  const auto & detail = controller_->cycle_fault_detail();
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::ConstraintViolation);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::OffsetPosition);
  EXPECT_GE(detail.joint, 0);
  EXPECT_LT(detail.joint, static_cast<int>(joint_names_.size()));
  EXPECT_GT(detail.value, detail.limit);

  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_EQ(controller_->rule_candidate_cycle(), 0u);
  const auto & state = controller_->rule_state();
  EXPECT_EQ(state.joint_state.position, formal_positions);
  EXPECT_EQ(state.joint_state.velocity, formal_velocities);
  EXPECT_EQ(state.joint_state.effort, formal_accelerations);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->last_commanded().positions[i], last_command.positions[i]);
  }

  // 恢复限值不会自动重新接受候选；状态保持 Fault，正式积分不变。
  const auto reset_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 0.0));
  ASSERT_TRUE(reset_result.successful) << reset_result.reason;
  controller_->apply_rule_parameters();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 连续多个周期被拒绝时，正式积分保持最后一次提交值，不累积被拒绝的修正。
TEST_F(AdmittanceControllerTest, rejection_does_not_accumulate_formal_integration_or_auto_resume)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.max_joint_position_offset", 0.1)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 非零正式积分基线。
  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto formal_velocities = controller_->rule_state().joint_state.velocity;
  const auto formal_accelerations = controller_->rule_state().joint_state.effort;
  double offset_sum = 0.0;
  for (const double position : formal_positions)
  {
    offset_sum += std::abs(position);
  }
  ASSERT_GT(offset_sum, 0.0);

  // 收紧阈值为远小于当前修正值，之后的每个周期都必须拒绝。
  const auto limit_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12));
  ASSERT_TRUE(limit_result.successful) << limit_result.reason;
  controller_->apply_rule_parameters();

  // 第一次约束拒绝即进入 Fault；后续周期不再重新评估正常候选，也不会累积修正。
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);
  const auto & detail = controller_->cycle_fault_detail();
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::ConstraintViolation);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::OffsetPosition);
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_FALSE(controller_->cycle_candidate_accepted());
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  EXPECT_EQ(controller_->rule_state().joint_state.velocity, formal_velocities);
  EXPECT_EQ(controller_->rule_state().joint_state.effort, formal_accelerations);

  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
    EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
    EXPECT_FALSE(controller_->cycle_command_written());
    EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  }

  // 放宽限值不会自动续跑。
  const auto relax_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 0.0));
  ASSERT_TRUE(relax_result.successful) << relax_result.reason;
  controller_->apply_rule_parameters();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
}

/// 最终命令检查覆盖参考与导纳偏移叠加后的结果，而不是分别检查。
TEST_F(AdmittanceControllerTest, final_check_uses_combined_reference_and_admittance)
{
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
       rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits),
       rclcpp::Parameter("admittance.max_joint_position_offset", 0.2)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  const auto & joint0_limit = controller_->joint_limit(0);
  // 参考位置本身在范围内，导纳偏移本身小于修正上限，叠加后越界。
  const double reference_position = joint0_limit.upper - 0.05;
  const double admittance_position_offset = 0.1;
  ASSERT_LT(reference_position, joint0_limit.runtime_upper);
  ASSERT_LT(admittance_position_offset, 0.2);
  ASSERT_GT(reference_position + admittance_position_offset, joint0_limit.runtime_upper);

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.positions[0] = reference_position + admittance_position_offset;

  const auto reference_before = controller_->reference_command();
  const auto command_before = controller_->command_to_write();

  admittance_controller::FaultDetail detail;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::JointLimit);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::CommandPosition);
  EXPECT_EQ(detail.joint, 0);
  // 检查不移动参考、不清零偏移、不裁剪命令。
  EXPECT_EQ(controller_->reference_command().positions, reference_before.positions);
  EXPECT_EQ(controller_->command_to_write().positions, command_before.positions);

  // 参考速度与导纳速度偏移各自小于上限，叠加后超限。
  const double reference_velocity = 0.6;
  const double admittance_velocity_offset = 0.6;
  ASSERT_LT(std::abs(reference_velocity), 1.0);
  ASSERT_LT(std::abs(admittance_velocity_offset), 1.0);
  ASSERT_GT(std::abs(reference_velocity + admittance_velocity_offset), 1.0);

  candidate.positions[0] = 0.0;
  candidate.velocities[0] = reference_velocity + admittance_velocity_offset;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::VelocityLimit);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::CommandVelocity);
  EXPECT_EQ(detail.joint, 0);
}

/// 最终命令字段的尺寸与有限性先于任何数值比较。
TEST_F(AdmittanceControllerTest, final_check_validates_fields_before_comparison)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);

  admittance_controller::FaultDetail detail;
  candidate.accelerations[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::InputError);

  candidate.accelerations[0] = 0.0;
  candidate.velocities.pop_back();
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::InputError);
}

/// 参考加速度不可用时，不把零值当作已知轨迹加速度，也不声称满足加速度上限。
TEST_F(AdmittanceControllerTest, acceleration_check_is_not_claimed_without_reference)
{
  const std::vector<double> acceleration_limits(joint_names_.size(), 0.5);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.enable_joint_acceleration_limit", true),
       rclcpp::Parameter("admittance.max_joint_acceleration", acceleration_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.accelerations[0] = 1.0;

  admittance_controller::FaultDetail detail;
  // 加速度字段有限，但参考加速度不可用：不执行加速度上限判断。
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::None);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::Pass);
}

/// 参考加速度可用时才检查叠加后的最终加速度，并在诊断中标记已检查。
TEST_F(AdmittanceControllerTest, acceleration_check_applies_with_reference)
{
  const std::vector<double> acceleration_limits(joint_names_.size(), 0.5);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter(
         "chainable_command_interfaces",
         std::vector<std::string>{"position", "velocity", "acceleration"}),
       rclcpp::Parameter("admittance.enable_joint_acceleration_limit", true),
       rclcpp::Parameter("admittance.max_joint_acceleration", acceleration_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  // 参考加速度与导纳偏移各自小于上限，叠加后超限。
  const double reference_acceleration = 0.4;
  const double admittance_acceleration_offset = 0.4;
  ASSERT_LT(reference_acceleration, 0.5);
  ASSERT_LT(admittance_acceleration_offset, 0.5);
  ASSERT_GT(reference_acceleration + admittance_acceleration_offset, 0.5);

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.accelerations[0] = reference_acceleration + admittance_acceleration_offset;

  admittance_controller::FaultDetail detail;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::AccelerationLimit);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::CommandAcceleration);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.allowed_lower, -0.5);
  EXPECT_DOUBLE_EQ(detail.allowed_upper, 0.5);
}

/// 诊断日志区分“加速度字段有限”与“参考加速度可信/上限已检查”。
TEST_F(AdmittanceControllerTest, diagnostics_distinguish_acceleration_finite_and_trusted)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const auto & validity = controller_->validity_log();
  const size_t flags = 3 * joint_names_.size() + 6;
  EXPECT_EQ(validity.data[flags + 18], 1);  // 最终命令加速度字段有限
  EXPECT_EQ(validity.data[flags + 19], 0);  // 参考加速度不可用
  EXPECT_EQ(validity.data[flags + 20], 0);  // 未启用加速度上限
  EXPECT_EQ(validity.data[flags + 21], 1);  // 命令历史有效
}


/// 参考速度为零、参考位置跳变时，位置指令差分速度仍能发现超限。
TEST_F(AdmittanceControllerTest, position_jump_with_zero_reference_velocity_is_rejected)
{
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
                    rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  // 先建立正常命令历史。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto last_command = controller_->last_commanded();

  // 参考速度保持 0；位置在单周期内跳变 0.5 rad。
  controller_->set_test_position_reference(0, joint_state_values_[0] + 0.5);
  EXPECT_EQ(controller_->reference_command().velocities[0], 0.0);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);

  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::VelocityLimit);
  const auto & detail = controller_->cycle_fault_detail();
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::ConstraintViolation);
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::CommandVelocityFromHistory);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_NEAR(detail.value, 50.0, 1.0);
  EXPECT_DOUBLE_EQ(detail.limit, 1.0);

  // 正式积分不推进、候选不被接受；保持命令来自上一次写入。
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  EXPECT_FALSE(controller_->cycle_candidate_accepted());
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_TRUE(controller_->cycle_candidate_valid());
  EXPECT_GT(controller_->cycle_candidate_cycle(), 0u);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i], last_command.positions[i]);
  }

  // 上游参考仍在持续移动：控制器读取并发布新参考，只是不把它写入命令。
  controller_->set_test_position_reference(0, joint_state_values_[0] + 0.6);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_DOUBLE_EQ(
    controller_->reference_command().positions[0], joint_state_values_[0] + 0.6);
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i], last_command.positions[i]);
  }

  // Fault 不写新命令；历史保持无效，不会凭保持不变的位置重建零速度历史。
  EXPECT_FALSE(controller_->command_history().valid);
  EXPECT_FALSE(controller_->command_history().velocity_valid);
  EXPECT_FALSE(controller_->command_history().acceleration_valid);
}

/// 位置指令差分加速度在历史有效时检查，即使没有参考加速度字段。
TEST_F(AdmittanceControllerTest, position_difference_acceleration_is_checked)
{
  const std::vector<double> acceleration_limits(joint_names_.size(), 1.0);
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
                    rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits),
                    rclcpp::Parameter("admittance.enable_joint_acceleration_limit", true),
                    rclcpp::Parameter("admittance.max_joint_acceleration", acceleration_limits)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 单周期位置变化 0.001 rad → v_cmd=0.1 < 1.0（速度通过）；
  // 上一周期 v=0 → a_cmd=10 > 1（加速度拒绝）。
  controller_->set_test_position_reference(0, joint_state_values_[0] + 0.001);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);

  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::AccelerationLimit);
  const auto & detail = controller_->cycle_fault_detail();
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::CommandAccelerationFromHistory);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_NEAR(detail.value, 10.0, 1.0);
  EXPECT_DOUBLE_EQ(detail.limit, 1.0);
}

/// 位置差分速度使用本周期真实 dt：同样的位置增量，周期变短后会被拒绝。
TEST_F(AdmittanceControllerTest, position_difference_uses_actual_period)
{
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
       rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  admittance_controller::CommandHistory formal_history;
  formal_history.position.assign(joint_names_.size(), 0.0);
  formal_history.velocity.assign(joint_names_.size(), 0.0);
  formal_history.acceleration.assign(joint_names_.size(), 0.0);
  formal_history.valid = true;
  formal_history.velocity_valid = true;
  formal_history.acceleration_valid = true;
  formal_history.period = 0.01;

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.positions[0] = 0.015;

  admittance_controller::FaultDetail detail;
  // 0.015 / 0.02 = 0.75 rad/s，低于 1.0。
  EXPECT_EQ(
    controller_->check_candidate_command_with_period(candidate, formal_history, 0.02, detail),
    admittance_controller::StopReason::None);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::Pass);

  // 同样的位置增量、0.01 周期：1.5 rad/s，超限。
  EXPECT_EQ(
    controller_->check_candidate_command_with_period(candidate, formal_history, 0.01, detail),
    admittance_controller::StopReason::VelocityLimit);
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::CommandVelocityFromHistory);
  EXPECT_DOUBLE_EQ(detail.value, 1.5);
  EXPECT_DOUBLE_EQ(detail.limit, 1.0);
}

/// 连续关节统一展开位置：检查与写入都使用连续表示，不写相差整圈的位置。
TEST_F(AdmittanceControllerTest, continuous_joint_command_history_is_unwrapped_for_check_and_write)
{
  const std::string urdf = make_urdf_with_joint_limit("joint_a1", "", true);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller", {rclcpp::Parameter("robot_description", urdf)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 先移动到 π-0.01。
  controller_->set_test_position_reference(0, M_PI - 0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_NEAR(controller_->command_to_write().positions[0], M_PI - 0.01, 1e-3);

  // 参考跳到等价的 -π+0.01；展开后应写入 π+0.01，而不是负半圈位置。
  controller_->set_test_position_reference(0, -M_PI + 0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_NEAR(controller_->command_to_write().positions[0], M_PI + 0.01, 1e-3);
  EXPECT_GT(controller_->command_to_write().positions[0], M_PI);
  EXPECT_NEAR(controller_->command_history().velocity[0], 0.02 / 0.01, 0.1);
}

/// 连续关节跨越 ±π 表示边界时，绕回不能把真实运动掩盖成零速度。
TEST_F(AdmittanceControllerTest, continuous_joint_wrap_does_not_hide_boundary_crossing_motion)
{
  const std::string urdf = make_urdf_with_joint_limit("joint_a1", "", true);
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("robot_description", urdf),
       rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
       rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  admittance_controller::CommandHistory formal_history;
  formal_history.position.assign(joint_names_.size(), 0.0);
  formal_history.velocity.assign(joint_names_.size(), 0.0);
  formal_history.acceleration.assign(joint_names_.size(), 0.0);
  formal_history.position[0] = M_PI - 0.01;
  formal_history.valid = true;
  formal_history.velocity_valid = true;
  formal_history.acceleration_valid = true;
  formal_history.period = 0.01;

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);

  admittance_controller::FaultDetail detail;
  // 原始表示跨过 ±π 边界，但真实运动只有 +0.005 rad；0.5 rad/s 低于 1.0。
  candidate.positions[0] = -M_PI - 0.005;
  EXPECT_EQ(
    controller_->check_candidate_command_with_period(candidate, formal_history, 0.01, detail),
    admittance_controller::StopReason::None);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::Pass);
  // 展开后的写入位置连续，不把 -π-0.005 直接写回去。
  EXPECT_NEAR(candidate.positions[0], M_PI - 0.005, 1e-12);

  // 同样的跨越表示下，真实运动 +0.02 rad 对应 2 rad/s，必须被拒绝。
  candidate.positions[0] = -M_PI + 0.01;
  EXPECT_EQ(
    controller_->check_candidate_command_with_period(candidate, formal_history, 0.01, detail),
    admittance_controller::StopReason::VelocityLimit);
  EXPECT_EQ(
    detail.constraint, admittance_controller::ConstraintType::CommandVelocityFromHistory);
  EXPECT_NEAR(detail.value, 2.0, 1e-9);
}

/// FaultHold 不把复制的旧速度字段当作位置差分速度。
TEST_F(AdmittanceControllerTest, fault_does_not_copy_stale_velocity_fields)
{
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
                    rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 给保持命令复制一个非零但仍在限值内的旧速度字段。
  controller_->set_test_last_velocity(0, 0.5);
  controller_->set_test_position_reference(0, joint_state_values_[0] + 0.5);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  // Fault 不复制残留速度字段，也不写新命令；历史保持无效。
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_FALSE(controller_->command_history().valid);
  EXPECT_FALSE(controller_->command_history().velocity_valid);
  EXPECT_TRUE(std::isnan(controller_->command_history().velocity[0]));
}


/// 历史不连续时不能跳过检查继续运行；正常运动命令被明确拒绝。
TEST_F(AdmittanceControllerTest, invalid_command_history_rejects_motion)
{
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
       rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  admittance_controller::CommandHistory formal_history;
  formal_history.position.assign(joint_names_.size(), 0.0);
  formal_history.velocity.assign(joint_names_.size(), 0.0);
  formal_history.acceleration.assign(joint_names_.size(), 0.0);
  formal_history.valid = false;
  formal_history.velocity_valid = false;
  formal_history.acceleration_valid = false;

  admittance_controller::CommandHistory candidate_history = formal_history;
  candidate_history.velocity.assign(
    joint_names_.size(), std::numeric_limits<double>::quiet_NaN());

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.positions[0] = 0.1;

  admittance_controller::FaultDetail detail;
  EXPECT_EQ(
    controller_->check_candidate_command_with_history(
      candidate, formal_history, candidate_history, detail),
    admittance_controller::StopReason::CommandHistoryInvalid);
  EXPECT_EQ(detail.status, admittance_controller::CheckStatus::NotReady);
  EXPECT_EQ(detail.constraint, admittance_controller::ConstraintType::None);
}

/// 当前策略：撤力后下一周期重新接受候选；反向施力仍按同一约束拒绝。
TEST_F(AdmittanceControllerTest, force_release_and_reversal_do_not_auto_resume)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  // 零力时正常候选可以接受并提交。
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::Admittance);
  const auto formal_before = controller_->rule_state().joint_state.position;

  // 施加正向外力：同一约束拒绝候选，不提交。
  fts_state_values_[0] = 5.0;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_before);

  // 撤力也不会自动续跑；Fault 必须显式恢复和启动。
  fts_state_values_[0] = 0.0;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_before);
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);

  // 反向施力同样不会自动恢复或重新评估正常候选。
  fts_state_values_[0] = -5.0;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_before);
}

/// 可检测的接口写入失败：记录 WriteFailure，不提交积分、不推进历史。
TEST_F(AdmittanceControllerTest, detected_write_failure_prevents_commit)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const auto formal_positions = controller_->rule_state().joint_state.position;
  const auto last_command = controller_->last_commanded();
  const double history_position = controller_->command_history().position[0];

  controller_->clear_command_interfaces_for_test();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);

  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::WriteFailure);
  EXPECT_EQ(
    controller_->cycle_fault_detail().status,
    admittance_controller::CheckStatus::ExecutionError);
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_EQ(controller_->rule_candidate_cycle(), 0u);

  // 没有提交、没有推进 last_commanded_ 或命令历史。
  EXPECT_EQ(controller_->rule_state().joint_state.position, formal_positions);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->last_commanded().positions[i], last_command.positions[i]);
  }
  EXPECT_FALSE(controller_->command_history().valid);
  EXPECT_DOUBLE_EQ(controller_->command_history().position[0], history_position);
}

/// 原始候选拒绝原因与回退命令失败原因分别记录；两种失败都不写接口。
TEST_F(AdmittanceControllerTest, candidate_rejection_and_hold_failure_are_reported_separately)
{
  const std::vector<double> velocity_limits(joint_names_.size(), 1.0);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12),
                    rclcpp::Parameter("admittance.enable_joint_velocity_limit", true),
                    rclcpp::Parameter("admittance.max_joint_velocity", velocity_limits)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  // 候选因导纳位置修正超限被拒绝，直接进入 Fault；没有回退保持输出。
  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);

  EXPECT_EQ(
    controller_->cycle_candidate_reject_reason(),
    admittance_controller::StopReason::AdmittanceLimit);
  EXPECT_EQ(controller_->cycle_output_fault_reason(), admittance_controller::StopReason::None);
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);

  const auto & validity = controller_->validity_log();
  const size_t flags = 3 * joint_names_.size() + 6;
  EXPECT_EQ(
    validity.data[flags + 22],
    static_cast<int32_t>(admittance_controller::StopReason::AdmittanceLimit));
  EXPECT_EQ(
    validity.data[flags + 32],
    static_cast<int32_t>(admittance_controller::ConstraintType::OffsetPosition));
  EXPECT_EQ(validity.data[flags + 28], 0);  // 没有写接口
  EXPECT_EQ(
    controller_->check_result_log().data[3] > 0.0, true);
  EXPECT_DOUBLE_EQ(controller_->check_result_log().data[4], -1e-12);
  EXPECT_DOUBLE_EQ(controller_->check_result_log().data[5], 1e-12);
}

/// 诊断可追溯：候选拒绝、回退写入、滤波/积分周期与连续拒绝统计彼此独立。
TEST_F(AdmittanceControllerTest, diagnostics_trace_rejection_and_commit_cycles)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  const auto & validity = controller_->validity_log();
  const size_t flags = 3 * joint_names_.size() + 6;
  EXPECT_EQ(validity.data[flags + 28], 1);  // command_written
  EXPECT_GT(validity.data[flags + 36], 0);  // integration_commit_cycle
  EXPECT_EQ(validity.data[flags + 36], validity.data[flags + 37]);
  EXPECT_EQ(validity.data[flags + 38], 0);  // consecutive reject count
  EXPECT_EQ(validity.data[flags + 39], 1);  // selected history valid
  EXPECT_EQ(validity.data[flags + 40], 1);  // selected velocity valid
  EXPECT_EQ(validity.data[flags + 41], 1);  // selected acceleration valid
  const auto & check_result = controller_->check_result_log();
  EXPECT_DOUBLE_EQ(check_result.data[9], 0.0);  // reject duration
  EXPECT_DOUBLE_EQ(check_result.data[11], check_result.data[12]);

  const int integration_cycle = validity.data[flags + 36];
  const auto set_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12));
  ASSERT_TRUE(set_result.successful) << set_result.reason;
  controller_->apply_rule_parameters();
  fts_state_values_[0] = 5.0;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  std::this_thread::sleep_for(std::chrono::milliseconds(5));

  const auto & rejected = controller_->validity_log();
  EXPECT_EQ(
    rejected.data[flags + 22],
    static_cast<int32_t>(admittance_controller::StopReason::AdmittanceLimit));
  EXPECT_EQ(
    rejected.data[flags + 32],
    static_cast<int32_t>(admittance_controller::ConstraintType::OffsetPosition));
  EXPECT_EQ(rejected.data[flags + 28], 0);  // Fault 不写接口
  EXPECT_EQ(rejected.data[flags + 36], integration_cycle);  // 积分未提交
  EXPECT_GT(rejected.data[flags + 37], integration_cycle);  // 滤波已推进
  EXPECT_EQ(rejected.data[flags + 38], 1);
  EXPECT_EQ(rejected.data[flags + 39], 0);  // 没有选定历史
  EXPECT_GT(controller_->check_result_log().data[3], 0.0);  // 候选拒绝实际值
  EXPECT_DOUBLE_EQ(controller_->check_result_log().data[4], -1e-12);
  EXPECT_DOUBLE_EQ(controller_->check_result_log().data[5], 1e-12);
  EXPECT_NEAR(controller_->check_result_log().data[9], 0.01, 1e-12);

  // 放宽限值也不会自动续跑；Fault 周期不再产生连续约束拒绝计数。
  const auto relax_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 0.0));
  ASSERT_TRUE(relax_result.successful) << relax_result.reason;
  controller_->apply_rule_parameters();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  const auto & recovered = controller_->validity_log();
  EXPECT_EQ(recovered.data[flags + 38], 0);
  EXPECT_EQ(recovered.data[flags + 36], integration_cycle);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
}

/// 诊断路径使用配置期分配好的缓冲：正常/拒绝周期都不改变数组尺寸与容量。
TEST_F(AdmittanceControllerTest, diagnostic_buffers_do_not_grow_across_cycles)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const size_t validity_size = controller_->validity_log().data.size();
  const size_t validity_capacity = controller_->validity_log().data.capacity();
  const size_t validity_dims = controller_->validity_log().layout.dim.size();
  const size_t result_size = controller_->check_result_log().data.size();
  const size_t result_capacity = controller_->check_result_log().data.capacity();
  const size_t result_dims = controller_->check_result_log().layout.dim.size();
  const size_t joint_log_size = controller_->joint_log().reference.positions.size();
  const size_t internal_log_size = controller_->internal_log().output.positions.size();

  EXPECT_EQ(validity_dims, 40u);
  EXPECT_EQ(validity_size, 3 * joint_names_.size() + 48);
  EXPECT_EQ(result_dims, 6u);
  EXPECT_EQ(result_size, 14 + 4 * joint_names_.size() + 2);

  const auto expect_stable = [&]() {
    EXPECT_EQ(controller_->validity_log().data.size(), validity_size);
    EXPECT_EQ(controller_->validity_log().data.capacity(), validity_capacity);
    EXPECT_EQ(controller_->validity_log().layout.dim.size(), validity_dims);
    EXPECT_EQ(controller_->check_result_log().data.size(), result_size);
    EXPECT_EQ(controller_->check_result_log().data.capacity(), result_capacity);
    EXPECT_EQ(controller_->check_result_log().layout.dim.size(), result_dims);
    EXPECT_EQ(controller_->joint_log().reference.positions.size(), joint_log_size);
    EXPECT_EQ(controller_->internal_log().output.positions.size(), internal_log_size);
  };

  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    expect_stable();
  }

  // 连续拒绝周期同样只写预分配缓冲。
  fts_state_values_[0] = 5.0;
  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
    expect_stable();
  }

  // 撤力后仍处于 Fault，缓冲布局保持不变。
  fts_state_values_[0] = 0.0;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  expect_stable();
}


/// 控制周期内的正常/回退历史计算使用预分配缓冲区，不产生动态分配。
TEST_F(AdmittanceControllerTest, history_paths_do_not_allocate_in_control_cycle)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
                    rclcpp::Parameter("admittance.max_joint_position_offset", 0.1),
                    rclcpp::Parameter("stop.stop_deceleration", deceleration),
                    rclcpp::Parameter("stop.stop_settle_duration", 0.02)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  // 正常候选、回退候选与正式历史是三块独立缓冲。
  EXPECT_NE(&controller_->candidate_history_buffer(), &controller_->command_history());
  EXPECT_NE(&controller_->hold_history_buffer(), &controller_->command_history());
  EXPECT_NE(&controller_->candidate_history_buffer(), &controller_->hold_history_buffer());

  const auto period = rclcpp::Duration::from_seconds(0.01);
  // 先跑若干正常周期，完成运动学/发布器等一次性初始化。
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }

  g_controller_allocation_count = 0;
  g_controller_count_allocations = true;
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  g_controller_count_allocations = false;
  EXPECT_EQ(g_controller_allocation_count, 0u) << "正常候选周期发生动态分配";

  // 收紧导纳修正上限，使正常候选被拒绝并走回退候选历史。
  const auto limit_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12));
  ASSERT_TRUE(limit_result.successful) << limit_result.reason;
  controller_->apply_rule_parameters();
  fts_state_values_[0] = 5.0;

  g_controller_allocation_count = 0;
  g_controller_count_allocations = true;
  // 第一个周期候选被拒绝并进入停止；后续周期生成停止/保持候选。
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(
    controller_->cycle_candidate_reject_reason(),
    admittance_controller::StopReason::AdmittanceLimit);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    EXPECT_TRUE(
      controller_->command_source() == admittance_controller::CommandSource::ControlledStop ||
      controller_->command_source() == admittance_controller::CommandSource::Hold);
  }
  g_controller_count_allocations = false;
  EXPECT_EQ(g_controller_allocation_count, 0u) << "回退候选周期发生动态分配";
}

/// 不处于 Running 不阻止有效的故障保持命令写入。
TEST_F(AdmittanceControllerTest, hold_output_is_written_after_baseline)
{
  controller_->set_auto_start_on_activate(false);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::Hold);
  EXPECT_TRUE(controller_->cycle_command_written());
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(
      controller_->command_to_write().positions[i], joint_state_values_[i]);
    EXPECT_DOUBLE_EQ(
      controller_->last_commanded().positions[i], joint_state_values_[i]);
  }
}

/// Hold 输出同样经过最终命令检查：保持目标越界时不写接口并进入 Fault。
TEST_F(AdmittanceControllerTest, hold_output_is_checked_by_final_command)
{
  controller_->set_auto_start_on_activate(false);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  // 保持目标取激活位置 0.1，但收紧后的运行上界为 0.05。
  controller_->set_test_joint_limit(0, false, true, 0.0, 0.05);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(
    controller_->cycle_output_fault_reason(), admittance_controller::StopReason::JointLimit);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_FALSE(controller_->cycle_command_written());
}

/// 停止命令检查失败使历史失效后，位置不变不会自动重建零速度/零加速度历史。
TEST_F(AdmittanceControllerTest, invalid_history_after_failed_stop_is_not_rebuilt)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 4.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12),
    rclcpp::Parameter("admittance.max_joint_position_step", 1e-9),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  ASSERT_GE(controller_->command_history().velocity.size(), joint_names_.size());
  controller_->command_history().velocity[0] = 2.0;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(
    controller_->cycle_output_fault_reason(), admittance_controller::StopReason::StepLimit);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  ASSERT_FALSE(controller_->command_history().valid);

  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
    EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
    EXPECT_FALSE(controller_->cycle_command_written());
    EXPECT_FALSE(controller_->command_history().valid);
  }
}




/// 激活时速度非零：历史保持无效，只有显式基准入口能恢复，保持命令不会悄悄清零。
TEST_F(AdmittanceControllerTest, activation_with_nonzero_velocity_needs_explicit_baseline)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_ = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  const std::vector<double> acceleration_limits(joint_names_.size(), 1.0);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter(
                      "state_interfaces",
                      std::vector<std::string>{"position", "velocity"}),
                    rclcpp::Parameter("admittance.enable_joint_acceleration_limit", true),
                    rclcpp::Parameter("admittance.max_joint_acceleration", acceleration_limits)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  // 激活时速度反馈非零，不能假设零速度基准。
  ASSERT_FALSE(controller_->command_history().valid);
  ASSERT_FALSE(controller_->command_history().velocity_valid);
  ASSERT_FALSE(controller_->command_history().acceleration_valid);

  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int cycle = 0; cycle < 3; ++cycle)
  {
    // Uninitialized 是等待状态：不评估候选、不写命令，也不产生故障。
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Uninitialized);
    EXPECT_EQ(controller_->cycle_candidate_reject_reason(), admittance_controller::StopReason::None);
    EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
    EXPECT_FALSE(controller_->cycle_command_written());
    EXPECT_FALSE(controller_->command_history().valid);
  }

  // 反馈速度回到静止后，Uninitialized 才建立基准进入 Hold；仍需显式启动。
  joint_velocity_state_values_.fill(0.0);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_TRUE(controller_->command_history().valid);
  EXPECT_TRUE(controller_->command_history().velocity_valid);
  EXPECT_TRUE(controller_->command_history().acceleration_valid);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::Hold);

  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
}

/// 最终加速度上限只来自显式配置，并逐关节检查。
TEST_F(AdmittanceControllerTest, acceleration_limit_is_explicit_per_joint)
{
  const std::vector<double> acceleration_limits(joint_names_.size(), 0.5);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter(
         "chainable_command_interfaces",
         std::vector<std::string>{"position", "velocity", "acceleration"}),
       rclcpp::Parameter("admittance.enable_joint_acceleration_limit", true),
       rclcpp::Parameter("admittance.max_joint_acceleration", acceleration_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto & limit = controller_->joint_limit(i);
    EXPECT_TRUE(limit.acceleration_check_enabled) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.acceleration_source, "controller") << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.max_acceleration, 0.5) << "joint: " << joint_names_[i];
  }

  trajectory_msgs::msg::JointTrajectoryPoint candidate;
  candidate.positions.assign(joint_names_.size(), 0.0);
  candidate.velocities.assign(joint_names_.size(), 0.0);
  candidate.accelerations.assign(joint_names_.size(), 0.0);
  candidate.accelerations[0] = 1.0;

  admittance_controller::FaultDetail detail;
  EXPECT_EQ(
    controller_->check_candidate_command(candidate, detail),
    admittance_controller::StopReason::AccelerationLimit);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_DOUBLE_EQ(detail.limit, 0.5);
}

/// 旧标量在数组为空时展开到全部关节。
TEST_F(AdmittanceControllerTest, legacy_scalar_expands_to_all_joints)
{
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.max_joint_position_step", 0.1),
       rclcpp::Parameter("admittance.max_joint_position_offset", 0.2),
       rclcpp::Parameter("admittance.max_joint_acceleration_offset", 0.3)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto & limit = controller_->joint_limit(i);
    EXPECT_TRUE(limit.step_limited) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.step_source, "legacy-scalar") << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.max_position_step, 0.1) << "joint: " << joint_names_[i];
    EXPECT_TRUE(limit.position_offset_limited) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.position_offset_source, "legacy-scalar") << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.max_position_offset, 0.2) << "joint: " << joint_names_[i];
    EXPECT_TRUE(limit.acceleration_offset_limited) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.acceleration_offset_source, "legacy-scalar")
      << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.max_acceleration_offset, 0.3) << "joint: " << joint_names_[i];
  }
}

/// 非空数组优先于旧标量，步长来源明确为 array。
TEST_F(AdmittanceControllerTest, per_joint_array_takes_precedence_over_scalar)
{
  const std::vector<double> step_limits(joint_names_.size(), 0.2);
  ASSERT_EQ(
    SetUpController(
      "test_admittance_controller",
      {rclcpp::Parameter("admittance.max_joint_position_step", 10.0),
       rclcpp::Parameter("admittance.max_joint_position_step_array", step_limits)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    const auto & limit = controller_->joint_limit(i);
    EXPECT_TRUE(limit.step_limited) << "joint: " << joint_names_[i];
    EXPECT_EQ(limit.step_source, "array") << "joint: " << joint_names_[i];
    EXPECT_DOUBLE_EQ(limit.max_position_step, 0.2) << "joint: " << joint_names_[i];
  }
}

/// 导纳修正数组优先于旧标量，并实际参与候选拒绝。
TEST_F(AdmittanceControllerTest, per_joint_offset_array_is_enforced)
{
  const std::vector<double> offsets(joint_names_.size(), 1e-12);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.max_joint_position_offset", 1.0),
                    rclcpp::Parameter("admittance.max_joint_position_offset_array", offsets)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto & limit = controller_->joint_limit(0);
  EXPECT_EQ(limit.position_offset_source, "array");
  EXPECT_DOUBLE_EQ(limit.max_position_offset, 1e-12);

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  EXPECT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);
}

/// 禁用标志优先于数组和旧标量：即使数值很小也不启用检查。
TEST_F(AdmittanceControllerTest, disabled_limit_flag_ignores_values)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
                    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12),
                    rclcpp::Parameter("admittance.enable_joint_position_offset_limit", false)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  EXPECT_FALSE(controller_->joint_limit(0).position_offset_limited);
  EXPECT_EQ(controller_->joint_limit(0).position_offset_source, "disabled");

  fts_state_values_[0] = 5.0;
  const auto period = rclcpp::Duration::from_seconds(0.01);
  EXPECT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
}

/// 运行中限值数组版本无效时整份拒绝，不出现新旧限值按关节混用。
TEST_F(AdmittanceControllerTest, invalid_runtime_limit_version_is_rejected_atomically)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const std::vector<double> wrong_length = {1.0, 1.0, 1.0, 1.0, 1.0};
  const auto set_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset_array", wrong_length));
  ASSERT_TRUE(set_result.successful) << set_result.reason;
  controller_->apply_rule_parameters();

  EXPECT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::InvalidInput);

  const std::vector<double> valid(joint_names_.size(), 1.0);
  const auto restore_result = controller_->get_node()->set_parameter(
    rclcpp::Parameter("admittance.max_joint_position_offset_array", valid));
  ASSERT_TRUE(restore_result.successful) << restore_result.reason;
  controller_->apply_rule_parameters();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
}

TEST_F(AdmittanceControllerTest, deactivate_resets_integration_state)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0)};
  SetUpController("test_admittance_controller", overrides);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  fts_state_values_[0] = 5.0;
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
  }
  EXPECT_TRUE(controller_->command_initialized());

  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  EXPECT_FALSE(controller_->command_initialized());
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Uninitialized);
  EXPECT_FALSE(controller_->rule_candidate_valid());
  EXPECT_EQ(controller_->rule_candidate_cycle(), 0u);
  const auto reset_state = controller_->rule_state();
  for (const double position : reset_state.joint_state.position)
  {
    EXPECT_DOUBLE_EQ(position, 0.0);
  }
  for (const double velocity : reset_state.joint_state.velocity)
  {
    EXPECT_DOUBLE_EQ(velocity, 0.0);
  }
  EXPECT_DOUBLE_EQ(reset_state.admittance_position.transform.rotation.w, 1.0);
  EXPECT_DOUBLE_EQ(reset_state.admittance_position.transform.translation.x, 0.0);
  EXPECT_DOUBLE_EQ(reset_state.admittance_position.transform.translation.y, 0.0);
  EXPECT_DOUBLE_EQ(reset_state.admittance_position.transform.translation.z, 0.0);

  assign_interfaces();
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  EXPECT_TRUE(controller_->command_initialized());
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Running);
  for (const double position : controller_->rule_state().joint_state.position)
  {
    EXPECT_DOUBLE_EQ(position, 0.0);
  }
}

TEST_F(AdmittanceControllerTest, logs_distinguish_raw_feedback_from_computed_input)
{
  SetUpController();
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  const auto period = rclcpp::Duration::from_seconds(0.01);
  for (int attempt = 0; attempt < 10; ++attempt)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    if (
      !controller_->joint_log().feedback.positions.empty() &&
      controller_->joint_log().feedback.positions[0] == joint_state_values_[0])
    {
      break;
    }
  }
  EXPECT_DOUBLE_EQ(controller_->joint_log().feedback.positions[0], joint_state_values_[0]);

  // 位置反馈出现 NaN 时，回退后的计算输入虽然有限，但原始有效性已标记无效，
  // 本周期必须返回 ERROR，不能用回退值冒充有效输入。
  joint_state_values_[0] = std::numeric_limits<double>::quiet_NaN();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->cycle_fault_reason(), admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(controller_->cycle_fault_detail().joint, 0);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);

  // Fault 周期不再评估候选，但日志仍持续发布原始反馈；等待发布线程取得锁。
  bool feedback_logged = false;
  for (int attempt = 0; attempt < 20; ++attempt)
  {
    if (std::isnan(controller_->joint_log().feedback.positions[0]))
    {
      feedback_logged = true;
      break;
    }
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_TRUE(feedback_logged);
  EXPECT_TRUE(std::isfinite(controller_->internal_log().reference.positions[0]));
  EXPECT_TRUE(std::isfinite(controller_->joint_log().output.positions[0]));
  EXPECT_TRUE(std::isfinite(controller_->command_to_write().positions[0]));
}

TEST_F(AdmittanceControllerTest, raw_inputs_track_invalid_values)
{
  SetUpController();
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  // 正常输入：快照原样保存，所有标记有效，不触发回退。
  joint_state_values_ = {1.1, 2.2, 3.3, 4.4, 5.5, 6.6};
  fts_state_values_ = {1.0, 2.0, 3.0, 0.1, 0.2, 0.3};
  controller_->read_inputs();
  for (size_t i = 0; i < joint_state_values_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(controller_->raw_joint_state().positions[i], joint_state_values_[i]);
    EXPECT_EQ(controller_->computed_joint_state().positions[i], joint_state_values_[i]);
    EXPECT_EQ(controller_->input_validity().joint_position_valid[i], 1);
  }
  EXPECT_EQ(controller_->raw_ft_values().force.x, 1.0);
  EXPECT_EQ(controller_->raw_ft_values().torque.z, 0.3);
  for (const auto valid : controller_->input_validity().ft_valid)
  {
    EXPECT_EQ(valid, 1);
  }
  EXPECT_FALSE(controller_->input_validity().position_fallback_used);
  EXPECT_FALSE(controller_->input_validity().velocity_fallback_used);
  EXPECT_FALSE(controller_->input_validity().acceleration_fallback_used);
  EXPECT_FALSE(controller_->input_validity().ft_fallback_used);
  // 本测试配置只有位置状态接口：加速度记为“不存在”，新鲜度无时间戳/序列号，记为“未知”。
  EXPECT_FALSE(controller_->input_validity().joint_acceleration_available);
  EXPECT_EQ(
    controller_->input_validity().feedback_freshness,
    admittance_controller::InputValidity::FeedbackFreshness::UNKNOWN);

  // 注入 NaN/Inf：原始快照保留非有限值，标记为无效，计算输入沿用旧回退行为。
  joint_state_values_[0] = std::numeric_limits<double>::quiet_NaN();
  joint_state_values_[1] = std::numeric_limits<double>::infinity();
  fts_state_values_[0] = std::numeric_limits<double>::quiet_NaN();
  controller_->read_inputs();

  EXPECT_TRUE(std::isnan(controller_->raw_joint_state().positions[0]));
  EXPECT_TRUE(std::isinf(controller_->raw_joint_state().positions[1]));
  EXPECT_EQ(controller_->input_validity().joint_position_valid[0], 0);
  EXPECT_EQ(controller_->input_validity().joint_position_valid[1], 0);
  EXPECT_EQ(controller_->input_validity().joint_position_valid[2], 1);
  EXPECT_EQ(controller_->input_validity().ft_valid[0], 0);
  EXPECT_EQ(controller_->input_validity().ft_valid[1], 1);
  EXPECT_TRUE(controller_->input_validity().position_fallback_used);
  EXPECT_TRUE(controller_->input_validity().ft_fallback_used);
  // 旧行为：位置出现 NaN 时整组回退，力任一分量 NaN 时整个六维置零。
  for (size_t i = 0; i < joint_state_values_.size(); ++i)
  {
    EXPECT_TRUE(std::isfinite(controller_->computed_joint_state().positions[i]));
  }
  EXPECT_EQ(controller_->computed_ft_values().force.x, 0.0);
  EXPECT_EQ(controller_->computed_ft_values().force.y, 0.0);

  // 只有 Inf 时旧回退（仅由 NaN 触发）不会启动：Inf 仍进入计算，但标记仍为无效。
  joint_state_values_[0] = std::numeric_limits<double>::infinity();
  joint_state_values_[1] = 2.2;
  fts_state_values_[0] = 1.0;
  controller_->read_inputs();

  EXPECT_TRUE(std::isinf(controller_->raw_joint_state().positions[0]));
  EXPECT_EQ(controller_->input_validity().joint_position_valid[0], 0);
  EXPECT_FALSE(controller_->input_validity().position_fallback_used);
  EXPECT_TRUE(std::isinf(controller_->computed_joint_state().positions[0]));
  EXPECT_FALSE(controller_->input_validity().ft_fallback_used);
}

TEST_F(AdmittanceControllerTest, deactivate_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  EXPECT_FALSE(controller_->command_initialized());
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Uninitialized);
}

TEST_F(AdmittanceControllerTest, reactivate_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  EXPECT_TRUE(controller_->command_initialized());
  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  EXPECT_FALSE(controller_->command_initialized());
  assign_interfaces();
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  // 重新激活后必须重新取得有效基准，而不是继承上一次的标记。
  EXPECT_TRUE(controller_->command_initialized());
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Running);
  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(AdmittanceControllerTest, publish_status_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ControllerStateMsg msg;
  subscribe_and_get_messages(msg);

  //   // Check that wrench command are all zero since not used
  //   ASSERT_EQ(msg.wrench_base.header.frame_id, ik_base_frame_);
  //   ASSERT_EQ(msg.wrench_base.wrench.force.x, 0.0);
  //   ASSERT_EQ(msg.wrench_base.wrench.force.y, 0.0);
  //   ASSERT_TRUE(msg.wrench_base.wrench.force.z > 0.15);
  //   ASSERT_TRUE(msg.wrench_base.wrench.torque.x != 0.0);
  //   ASSERT_TRUE(msg.wrench_base.wrench.torque.y != 0.0);
  //   ASSERT_EQ(msg.wrench_base.wrench.torque.z, 0.0);

  //   // Check joint command message
  //   for (auto i = 0ul; i < joint_names_.size(); i++)
  //   {
  //     ASSERT_EQ(joint_names_[i], msg.joint_state.name[i]);
  //     ASSERT_FALSE(std::isnan(msg.joint_state.position[i]));
  //     ASSERT_FALSE(std::isnan(msg.joint_state.velocity[i]));
  //     ASSERT_FALSE(std::isnan(msg.joint_state.effort[i]));
  //   }
}

TEST_F(AdmittanceControllerTest, receive_message_and_publish_updated_status)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // After first update state, commanded position should be near the start state
  for (auto i = 0ul; i < joint_state_values_.size(); i++)
  {
    ASSERT_NEAR(joint_state_values_[i], joint_command_values_[i], COMMON_THRESHOLD);
  }

  ControllerStateMsg msg;
  subscribe_and_get_messages(msg);
  //   ASSERT_EQ(msg.wrench_base.header.frame_id, ik_base_frame_);
  //   ASSERT_EQ(msg.wrench_base.header.frame_id, ik_base_frame_);

  publish_commands();
  controller_->wait_for_commands(executor);

  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_NEAR(joint_command_values_[0], joint_state_values_[0], COMMON_THRESHOLD);

  subscribe_and_get_messages(msg);
}

TEST_F(AdmittanceControllerTest, check_frame_ids_in_controller_state)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  broadcast_tfs();  // force torque sensor

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  const auto & msg = controller_->admittance_->get_controller_state();

  // Ensure correct frame IDs
  ASSERT_EQ(
    msg.ref_trans_base_ft.header.frame_id, controller_->admittance_->parameters().kinematics.base);
  ASSERT_EQ(
    msg.ref_trans_base_ft.child_frame_id, controller_->admittance_->parameters().ft_sensor.frame.id);
  ASSERT_EQ(
    msg.admittance_position.header.frame_id, controller_->admittance_->parameters().kinematics.base);
  ASSERT_EQ(msg.admittance_position.child_frame_id, "admittance_offset");
}

/// 停止请求：只写 ControlledStop，逐周期检查并等待反馈确认。
TEST_F(AdmittanceControllerTest, stop_request_writes_only_controlled_stop_and_confirms)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.02),
    rclcpp::Parameter("stop.stop_timeout", 1.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.01)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;

  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
  EXPECT_TRUE(controller_->cycle_command_written());
  EXPECT_FALSE(controller_->cycle_candidate_valid());
  // 写入成功后才提交正式停止状态。
  EXPECT_TRUE(controller_->stop_state().active);
  EXPECT_DOUBLE_EQ(controller_->stop_state().elapsed_time, 0.01);
  EXPECT_EQ(controller_->stop_state().stop_id, controller_->stop_context().stop_id);

  for (int cycle = 0; cycle < 20; ++cycle)
  {
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
  }
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_TRUE(controller_->stop_confirmed());
  EXPECT_EQ(controller_->latched_fault_reason(), admittance_controller::StopReason::None);

  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::Hold);

  // 施加外力/参考恢复不会自动回到 Running；Hold 继续输出保持目标。
  fts_state_values_[0] = 5.0;
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
    EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::Hold);
  }
}

/// 命令轨迹完成不等于停止完成：反馈仍在运动时必须继续等待，不能提前确认。
TEST_F(AdmittanceControllerTest, command_complete_with_moving_feedback_does_not_confirm_stop)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 5.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.03),
    rclcpp::Parameter("stop.stop_timeout", 2.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 0.05)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.01)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  bool command_complete_seen = false;
  for (int cycle = 0; cycle < 30 && !command_complete_seen; ++cycle)
  {
    // 反馈位置跟随命令，但速度始终高于阈值。
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.5;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    command_complete_seen = controller_->stop_command_complete();
    EXPECT_FALSE(controller_->stop_confirmed());
  }
  ASSERT_TRUE(command_complete_seen);
  EXPECT_TRUE(controller_->stop_command_complete());
  EXPECT_FALSE(controller_->stop_feedback_settled());
  EXPECT_FALSE(controller_->stop_confirmed());
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);

  // 完成后命令停在锁存终点，不随反馈继续移动，并持续输出终点保持命令。
  const auto endpoint = controller_->stop_endpoint_position();
  EXPECT_EQ(endpoint, controller_->command_to_write().positions);
  for (int cycle = 0; cycle < 2; ++cycle)
  {
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = endpoint[i];
      joint_velocity_state_values_[i] = 0.5;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
    EXPECT_EQ(controller_->command_to_write().positions, endpoint);
    for (const double velocity : controller_->command_to_write().velocities)
    {
      EXPECT_EQ(velocity, 0.0);
    }
    EXPECT_FALSE(controller_->stop_confirmed());
  }

  // 反馈真正静止后才开始累计稳定时间并最终确认。
  bool reached_hold = false;
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = endpoint[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      reached_hold = true;
      break;
    }
  }
  ASSERT_TRUE(reached_hold);
  EXPECT_TRUE(controller_->stop_confirmed());
  // 没有反馈新鲜度证据时，只能确认软件停止条件，不能宣称物理停止已验证。
  EXPECT_FALSE(controller_->stop_physical_stop_verified());
  EXPECT_EQ(
    controller_->input_validity().feedback_freshness,
    admittance_controller::InputValidity::FeedbackFreshness::UNKNOWN);
}

/// 反馈短暂满足条件后又超限：连续稳定计时必须清零，不能在旧的累计时间上确认。
TEST_F(AdmittanceControllerTest, feedback_violation_restarts_stop_settle_timer)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 100.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.05),
    rclcpp::Parameter("stop.stop_timeout", 2.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 0.05)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.01)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_TRUE(controller_->stop_command_complete());

  const auto endpoint = controller_->stop_endpoint_position();
  const auto settle_cycle = [&](double feedback_velocity)
  {
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = endpoint[i];
      joint_velocity_state_values_[i] = feedback_velocity;
    }
    return controller_->update(rclcpp::Time(0), period);
  };

  // 连续满足 3 个周期（0.03 < 0.05），尚未确认。
  for (int cycle = 0; cycle < 3; ++cycle)
  {
    ASSERT_EQ(settle_cycle(0.0), controller_interface::return_type::OK);
  }
  EXPECT_FALSE(controller_->stop_confirmed());
  EXPECT_TRUE(controller_->stop_feedback_settled());

  // 一个周期速度超限：已累计时间全部清零。
  ASSERT_EQ(settle_cycle(0.1), controller_interface::return_type::OK);
  EXPECT_FALSE(controller_->stop_feedback_settled());
  EXPECT_FALSE(controller_->stop_confirmed());
  EXPECT_DOUBLE_EQ(controller_->stop_context().settle_elapsed, 0.0);
  EXPECT_GE(controller_->stop_context().settle_reset_count, 1u);

  // 重新从零累计：4 个周期（0.04）仍不足以确认。
  for (int cycle = 0; cycle < 4; ++cycle)
  {
    ASSERT_EQ(settle_cycle(0.0), controller_interface::return_type::OK);
  }
  EXPECT_FALSE(controller_->stop_confirmed());
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);

  // 第 5 个连续满足周期才确认。
  ASSERT_EQ(settle_cycle(0.0), controller_interface::return_type::OK);
  EXPECT_TRUE(controller_->stop_confirmed());
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
}

/// 反馈已冻结（新鲜度 STALE）时，有限数值不能被当作停止证据；超时后进入 Fault。
TEST_F(AdmittanceControllerTest, stale_feedback_never_confirms_stop_and_times_out)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 100.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 0.12),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 0.05)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.01)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->set_feedback_freshness_for_test(
    admittance_controller::InputValidity::FeedbackFreshness::STALE,
    admittance_controller::InputValidity::FeedbackTrustSource::ExternalWatchdog);
  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();

  bool faulted = false;
  for (int cycle = 0; cycle < 40; ++cycle)
  {
    if (controller_->command_to_write().positions.size() == joint_names_.size())
    {
      for (size_t i = 0; i < joint_names_.size(); ++i)
      {
        joint_state_values_[i] = controller_->command_to_write().positions[i];
        joint_velocity_state_values_[i] = 0.0;
      }
    }
    const auto result = controller_->update(rclcpp::Time(0), period);
    EXPECT_FALSE(controller_->stop_confirmed());
    EXPECT_FALSE(controller_->stop_feedback_settled());
    if (controller_->execution_state() == admittance_controller::ExecutionState::Fault)
    {
      faulted = true;
      EXPECT_EQ(result, controller_interface::return_type::ERROR);
      break;
    }
    ASSERT_EQ(result, controller_interface::return_type::OK);
  }
  EXPECT_TRUE(faulted);
  EXPECT_TRUE(controller_->stop_context().timed_out);
  EXPECT_EQ(
    controller_->secondary_fault_origin(), admittance_controller::StopOrigin::StopTimeout);
  EXPECT_EQ(
    controller_->secondary_fault_reason(),
    admittance_controller::StopReason::StopConfirmationTimeout);
}

/// 有明确来源的新鲜反馈才允许标记“物理停止已验证”。
TEST_F(AdmittanceControllerTest, fresh_feedback_marks_physical_stop_verified)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 100.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.02),
    rclcpp::Parameter("stop.stop_timeout", 1.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 0.05)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.01)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->set_feedback_freshness_for_test(
    admittance_controller::InputValidity::FeedbackFreshness::FRESH,
    admittance_controller::InputValidity::FeedbackTrustSource::ExternalWatchdog);
  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();

  bool reached_hold = false;
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      reached_hold = true;
      break;
    }
  }
  ASSERT_TRUE(reached_hold);
  EXPECT_TRUE(controller_->stop_confirmed());
  EXPECT_TRUE(controller_->stop_physical_stop_verified());
  // 诊断发布是尽力而为的实时发布（trylock 失败会跳过本周期），多给几个周期再读取。
  bool reported = false;
  for (int cycle = 0; cycle < 20 && !reported; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const auto & log = controller_->execution_state_log();
    reported = log.data.size() > 28 && log.data[26] == 1 && log.data[27] == static_cast<int32_t>(
      admittance_controller::InputValidity::FeedbackFreshness::FRESH);
  }
  EXPECT_TRUE(reported);
}

/// 缺少速度反馈时，零填充值不能作为停止证据，也不能启动受控停止。
TEST_F(AdmittanceControllerTest, missing_velocity_feedback_is_not_stop_evidence)
{
  state_interface_types_ = {"position"};
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->request_stop_for_test();
  // 无法确认停止时不能假装具备停止能力，直接交给驱动故障处理。
  EXPECT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_FALSE(controller_->stop_command_complete());
  EXPECT_FALSE(controller_->stop_feedback_settled());
  EXPECT_FALSE(controller_->stop_confirmed());
  EXPECT_FALSE(controller_->stop_physical_stop_verified());
  EXPECT_TRUE(controller_->driver_fault_handoff());
}

/// Stopping 重复停止不重置轨迹；启动请求在 Stopping 被拒绝。
TEST_F(AdmittanceControllerTest, duplicate_stop_does_not_reset_profile_and_start_is_rejected)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.02)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  const auto target_before = controller_->stop_target();
  const auto command_before = controller_->command_to_write().positions;

  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::DuplicateStopIgnored);
  EXPECT_EQ(
    controller_->last_transition().previous_state, admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(
    controller_->last_transition().next_state, admittance_controller::ExecutionState::Stopping);
  EXPECT_FALSE(controller_->last_transition().accepted);
  EXPECT_FALSE(controller_->last_transition().reset_stop_profile);
  EXPECT_GT(controller_->last_transition().sequence, 0u);

  // 执行状态发布缓冲已创建；转换记录由状态机直接断言，避免依赖发布线程时序。
  EXPECT_EQ(controller_->execution_state_log().data.size(), 46u);
  EXPECT_EQ(controller_->stop_target(), target_before);
  (void)command_before;

  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::StartRejectedWhileStopping);
}

/// 约束退出进入停止；停止确认后保留故障锁存，start 被拒绝，recover 后才允许启动。
TEST_F(AdmittanceControllerTest, constraint_exit_stops_and_hold_retains_fault_latch)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.02),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.01)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  fts_state_values_[0] = 5.0;
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);

  for (int cycle = 0; cycle < 20; ++cycle)
  {
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
  }
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_TRUE(controller_->stop_confirmed());
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::AdmittanceLimit);

  // 参考同步后，start 仍因故障锁存被拒绝。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::StartRejected);

  controller_->accept_upstream_handoff_for_test(controller_->stop_context().generation);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(controller_->latched_fault_reason(), admittance_controller::StopReason::None);

  // 显式启动前撤力；否则启动后同一周期会再次因同一约束进入停止。
  fts_state_values_[0] = 0.0;
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
}

/// 停止候选自身检查失败进入 Fault，不写接口；恢复后必须显式启动。
TEST_F(AdmittanceControllerTest, stop_command_check_failure_enters_fault_without_write)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("admittance.max_joint_position_step", 1e-9),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_TRUE(controller_->driver_fault_handoff());
  EXPECT_EQ(
    controller_->cycle_output_fault_reason(), admittance_controller::StopReason::StepLimit);
  // 候选失败不得推进正式停止运动状态；但停止过程计时仍在走。
  EXPECT_FALSE(controller_->stop_state().active);
  EXPECT_DOUBLE_EQ(controller_->stop_state().elapsed_time, 0.0);
  EXPECT_GT(controller_->stop_context().elapsed_time, 0.0);

  // 输入恢复不会自动解除 Fault。
  fts_state_values_[0] = 0.0;
  joint_velocity_state_values_.fill(0.0);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
}

/// 未配置停止减速度时，停止请求直接进入 Fault，不能宣称已停止。
TEST_F(AdmittanceControllerTest, stop_without_capability_enters_fault)
{
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->request_stop_for_test();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_TRUE(controller_->driver_fault_handoff());
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::StopNotAvailable);
}

/// Fault 状态不持有保持命令；输入恢复后仍需显式 recover 和 start。
TEST_F(AdmittanceControllerTest, fault_requires_explicit_recover_and_start)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 未配置停止减速度：约束退出直接 Fault，不选择 FaultHold。
  fts_state_values_[0] = 5.0;
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_TRUE(controller_->driver_fault_handoff());
  const uint64_t fault_generation = controller_->execution_generation_for_test();
  ASSERT_GT(fault_generation, 0u);
  EXPECT_EQ(controller_->pending_handoff_generation_for_test(), fault_generation);

  // 输入恢复正常不会自动进入 Running。
  fts_state_values_[0] = 0.0;
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);

  // 显式恢复：静止反馈 + 驱动确认已回到可接管状态。
  // 这里没有经过停止确认（未配置停止能力，直接 Fault），所以必须由驱动侧确认静止。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    joint_velocity_state_values_[i] = 0.0;
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  controller_->set_driver_hold_confirmed(true);
  // 未收到上游旧目标终结确认时，即使驱动确认静止也不能恢复。
  controller_->request_recover_for_test();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);

  // 上游回显直接 Fault 的待交接代次后才允许恢复。
  controller_->accept_upstream_handoff_for_test(fault_generation);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(controller_->latched_fault_reason(), admittance_controller::StopReason::None);

  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
}

/// 停止期间丢弃正常候选：导纳积分与力滤波记忆都不再推进，持续受力/撤力也不取消停止。
TEST_F(AdmittanceControllerTest, stopping_freezes_admittance_integration_and_filter_memory)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 2.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.1)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);

  // 正常运行时推进积分与滤波，形成可比较的基线。
  fts_state_values_[0] = 0.5;
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
  }
  const uint64_t integration_cycle = controller_->rule_integration_commit_cycle();
  const uint64_t filter_cycle = controller_->rule_filter_success_cycle();
  ASSERT_GT(integration_cycle, 0u);
  ASSERT_GT(filter_cycle, 0u);

  // 给停止轨迹一个可观测的初始速度，确保跨多个周期。
  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);

  for (int cycle = 0; cycle < 8; ++cycle)
  {
    if (controller_->execution_state() != admittance_controller::ExecutionState::Stopping)
    {
      break;
    }
    // 有效力持续变化、随后撤力，都不能取消停止或推进滤波/积分。
    fts_state_values_[0] = (cycle % 2 == 0) ? 2.0 : 0.0;
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    if (controller_->execution_state() == admittance_controller::ExecutionState::Stopping)
    {
      EXPECT_EQ(
        controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
    }
    EXPECT_FALSE(controller_->cycle_candidate_valid());
    EXPECT_EQ(controller_->rule_integration_commit_cycle(), integration_cycle);
    EXPECT_EQ(controller_->rule_filter_success_cycle(), filter_cycle);
  }

  for (int cycle = 0; cycle < 20; ++cycle)
  {
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
  }
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_TRUE(controller_->stop_confirmed());
  EXPECT_EQ(controller_->rule_integration_commit_cycle(), integration_cycle);
  EXPECT_EQ(controller_->rule_filter_success_cycle(), filter_cycle);
}

/// 非零导纳偏移下停止并恢复：名义参考同步到保持位置，旧参考和旧积分不得重新出现。
TEST_F(AdmittanceControllerTest, recover_clears_admittance_offset_and_ignores_old_reference)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 100.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 2.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.1)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 持续外力形成非零导纳位置偏移。
  fts_state_values_[0] = 1.0;
  for (int cycle = 0; cycle < 8; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    if (controller_->execution_state() == admittance_controller::ExecutionState::Stopping)
    {
      break;
    }
  }
  ASSERT_GT(controller_->rule_candidate_memory().joint_position_offset.norm(), 1e-9);

  if (controller_->execution_state() == admittance_controller::ExecutionState::Running)
  {
    controller_->request_stop_for_test();
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  // 外力可能已经触发约束停止，并可能在上述循环中完成确认。
  ASSERT_TRUE(
    controller_->execution_state() == admittance_controller::ExecutionState::Stopping ||
    controller_->execution_state() == admittance_controller::ExecutionState::Hold);

  for (int cycle = 0; cycle < 30; ++cycle)
  {
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
  }
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  ASSERT_TRUE(controller_->stop_confirmed());
  const std::vector<double> hold_position = controller_->command_to_write().positions;

  // 上游仍在重复发送停止前的旧名义轨迹；恢复必须先丢弃旧轨迹并同步到保持位置。
  fts_state_values_.fill(0.0);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, hold_position[i] - 0.2);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  controller_->accept_upstream_handoff_for_test(controller_->stop_context().generation);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(controller_->latched_fault_reason(), admittance_controller::StopReason::None);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_NEAR(controller_->reference_command().positions[i], hold_position[i], 1e-12);
  }
  EXPECT_LT(controller_->rule_candidate_memory().joint_position_offset.norm(), 1e-12);
  EXPECT_LT(controller_->rule_candidate_memory().joint_velocity_offset.norm(), 1e-12);

  // 恢复后再次模拟上游旧轨迹：远离保持目标的参考不能启动。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, hold_position[i] - 0.2);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::StartRejected);

  // 同步到保持位置附近的新参考才允许启动；第一份候选的修正为零，不跳回旧轨迹。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, hold_position[i] + 0.001);
    controller_->set_test_velocity_reference(i, 0.0);
    // 起点已同步到新参考：此时零力、零位姿误差，修正量必须为零。
    joint_state_values_[i] = hold_position[i] + 0.001;
    joint_velocity_state_values_[i] = 0.0;
  }
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
  EXPECT_LT(controller_->rule_candidate_memory().joint_position_offset.norm(), 1e-12);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_NEAR(
      controller_->reference_command().positions[i], hold_position[i] + 0.001, 1e-12);
    EXPECT_NEAR(
      controller_->command_to_write().positions[i], hold_position[i] + 0.001, 1e-9);
  }
}

/// 恢复路径只操作预分配数据：不调用完整 reset()，控制周期内零分配。
TEST_F(AdmittanceControllerTest, recovery_path_does_not_allocate_in_control_cycle)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 100.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 1.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.1)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  }
  // 从停止开始、停止进行、停止完成到恢复，整段路径都不得动态分配。
  g_controller_allocation_count = 0;
  g_controller_count_allocations = true;
  controller_->request_stop_for_test();
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    const auto result = controller_->update(rclcpp::Time(0), period);
    g_controller_count_allocations = false;
    ASSERT_EQ(result, controller_interface::return_type::OK);
    g_controller_count_allocations = true;
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
  }
  const bool stop_was_confirmed = controller_->stop_confirmed();
  controller_->accept_upstream_handoff_for_test(controller_->stop_context().generation);
  controller_->request_recover_for_test();
  const auto result = controller_->update(rclcpp::Time(0), period);
  g_controller_count_allocations = false;
  EXPECT_EQ(result, controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_TRUE(stop_was_confirmed);
  EXPECT_EQ(g_controller_allocation_count, 0u) << "停止/恢复周期发生动态分配";
}

/// 状态发布路径使用 trylock；成功发布时也不得在控制周期内动态分配。
TEST_F(AdmittanceControllerTest, status_publish_path_does_not_allocate_in_control_cycle)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  // 预热：让状态消息的容器和字符串容量稳定。
  for (int cycle = 0; cycle < 15; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    // 给实时发布线程留出复制/发送时间，模拟真实控制周期节奏。
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  g_controller_allocation_count = 0;
  g_controller_count_allocations = true;
  int published_cycles = 0;
  bool skip_observed = false;
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    if (controller_->cycle_status_published())
    {
      ++published_cycles;
    }
    else
    {
      skip_observed = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  g_controller_count_allocations = false;

  EXPECT_GT(published_cycles, 0);
  EXPECT_EQ(g_controller_allocation_count, 0u) << "状态发布路径发生动态分配";
  // trylock 失败时允许跳过诊断，但不影响控制周期继续运行。
  (void)skip_observed;
}

/// 停止后上游继续推进参考：Stopping/Hold 期间输出仍只跟随停止/保持轨迹。
TEST_F(AdmittanceControllerTest, upstream_reference_cannot_override_stop_or_hold)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 2.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.1)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
  }

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);

  bool reached_hold = false;
  for (int cycle = 0; cycle < 40; ++cycle)
  {
    // 上游持续把参考推到一个完全不同的目标。
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      controller_->set_test_position_reference(i, 1.5);
      controller_->set_test_velocity_reference(i, 0.5);
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    EXPECT_NE(
      controller_->command_source(), admittance_controller::CommandSource::Admittance);
    for (const double position : controller_->command_to_write().positions)
    {
      // 输出仍沿停止/保持轨迹，没有跟随上游的 1.5 目标。
      EXPECT_GT(std::abs(position - 1.5), 0.1);
    }
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      reached_hold = true;
      break;
    }
  }
  ASSERT_TRUE(reached_hold);
  const auto hold_position = controller_->command_to_write().positions;
  // Hold 期间继续推进参考，输出仍保持停止终点。
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      controller_->set_test_position_reference(i, 1.5);
      controller_->set_test_velocity_reference(i, 0.5);
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::Hold);
    EXPECT_EQ(controller_->command_to_write().positions, hold_position);
  }
}

/// 普通参考消息在停止期间被丢弃；上游交接后才接受新消息，且旧值仍不能通过起点连续性。
TEST_F(AdmittanceControllerTest, reference_messages_dropped_until_upstream_handoff)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 2.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.1)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->request_stop_for_test();
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
  }
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  const std::vector<double> hold_position = controller_->command_to_write().positions;
  const uint64_t generation = controller_->stop_context().generation;

  // 停止代次交接前：新消息被丢弃，参考仍保持在停止终点。
  controller_->inject_reference_message_for_test(
    std::vector<double>(joint_names_.size(), 1.5),
    std::vector<double>(joint_names_.size(), 0.0));
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    EXPECT_NEAR(controller_->reference_command().positions[i], hold_position[i], 1e-12);
  }

  // 上游确认旧目标终结后，新消息才被接受；数值跳动仍会被 start 的连续性检查拒绝。
  controller_->accept_upstream_handoff_for_test(generation);
  controller_->inject_reference_message_for_test(
    std::vector<double>(joint_names_.size(), 1.5),
    std::vector<double>(joint_names_.size(), 0.0));
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_NEAR(controller_->reference_command().positions[0], 1.5, 1e-12);
  // 即使消息来自交接之后，远离保持目标的值也不能直接启动。
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::StartRejected);

  // recover 把名义参考重新同步到保持位置，之后才能显式启动。
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
}

/// 取消通知是执行协议：实时线程只锁存，非实时重试直到收到匹配代次交接。
TEST_F(AdmittanceControllerTest, upstream_cancel_is_retried_until_matching_handoff)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  const uint64_t generation = controller_->pending_handoff_generation_for_test();
  ASSERT_GT(generation, 0u);

  // 实时线程不直接发布；首次发送由非实时路径完成，失败也仍保留锁存。
  EXPECT_EQ(controller_->upstream_cancel_publish_count_for_test(), 0u);
  controller_->service_upstream_cancel_retry_for_test();
  EXPECT_EQ(controller_->upstream_cancel_publish_count_for_test(), 1u);
  EXPECT_EQ(controller_->last_cancel_published_generation_for_test(), generation);

  // 重复停止不重置轨迹，也不改变待交接代次；取消通知继续重试。
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->pending_handoff_generation_for_test(), generation);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::DuplicateStopIgnored);
  controller_->service_upstream_cancel_retry_for_test();
  EXPECT_EQ(controller_->upstream_cancel_publish_count_for_test(), 2u);

  // 旧代次确认被丢弃，不能停止重试。
  controller_->accept_upstream_handoff_for_test(generation + 1);
  EXPECT_EQ(controller_->confirmed_handoff_generation_for_test(), 0u);
  controller_->service_upstream_cancel_retry_for_test();
  EXPECT_EQ(controller_->upstream_cancel_publish_count_for_test(), 3u);

  // 匹配代次确认后停止重试。
  controller_->accept_upstream_handoff_for_test(generation);
  controller_->service_upstream_cancel_retry_for_test();
  EXPECT_EQ(controller_->upstream_cancel_publish_count_for_test(), 3u);
}

/// 恢复必须等待上游回显当前停止代次；旧代次的确认不能解锁新停止。
TEST_F(AdmittanceControllerTest, recover_requires_matching_upstream_handoff_generation)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 100.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 2.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.1)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  const auto run_stop_to_hold = [&]()
  {
    controller_->request_stop_for_test();
    for (int cycle = 0; cycle < 30; ++cycle)
    {
      ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
      for (size_t i = 0; i < joint_names_.size(); ++i)
      {
        joint_state_values_[i] = controller_->command_to_write().positions[i];
        joint_velocity_state_values_[i] = 0.0;
      }
      if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
      {
        return;
      }
    }
    FAIL() << "停止未在限定周期内确认";
  };

  run_stop_to_hold();
  const uint64_t first_generation = controller_->stop_context().generation;
  ASSERT_GT(first_generation, 0u);
  // 即使参考已同步，停止后的 Hold 也不能跳过 recover 直接启动。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::StartRejected);
  // 错误代次不能解锁恢复。
  controller_->accept_upstream_handoff_for_test(first_generation + 1);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::RecoveryRejected);
  // 当前代次确认后才允许恢复。
  controller_->accept_upstream_handoff_for_test(first_generation);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::RecoveryAccepted);

  // 重新启动并再次停止后，旧的代次确认必须失效。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
  run_stop_to_hold();
  const uint64_t second_generation = controller_->stop_context().generation;
  ASSERT_GT(second_generation, first_generation);
  controller_->accept_upstream_handoff_for_test(first_generation);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::RecoveryRejected);
}

/// 正常停止后停用：记录停止已确认，并释放软件控制能力。
TEST_F(AdmittanceControllerTest, deactivate_after_confirmed_stop_records_normal_outcome)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 100.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 2.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6))};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  controller_->request_stop_for_test();
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
  }
  ASSERT_TRUE(controller_->stop_confirmed());
  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  const auto & record = controller_->lifecycle_record();
  EXPECT_TRUE(record.valid);
  EXPECT_EQ(record.deactivation_outcome, admittance_controller::DeactivationOutcome::StoppedConfirmed);
  EXPECT_TRUE(record.stop_was_confirmed);
  EXPECT_FALSE(record.requires_driver_safe_stop);
  EXPECT_EQ(
    record.driver_action, admittance_controller::LifecycleDriverAction::ReleaseInterfaces);
  EXPECT_EQ(record.state_at_transition, admittance_controller::ExecutionState::Hold);
  EXPECT_FALSE(controller_->software_control_available());
  EXPECT_EQ(
    controller_->execution_state(), admittance_controller::ExecutionState::Uninitialized);
}

/// 运动或故障中直接停用：记录停止未确认，并保留故障根因归档。
TEST_F(AdmittanceControllerTest, forced_deactivate_records_unconfirmed_and_keeps_fault_root)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  // 未配置停止能力：约束退出直接 Fault。
  fts_state_values_[0] = 5.0;
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  const auto fault_reason = controller_->latched_fault_reason();
  ASSERT_NE(fault_reason, admittance_controller::StopReason::None);

  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  const auto & record = controller_->lifecycle_record();
  EXPECT_TRUE(record.valid);
  EXPECT_EQ(record.deactivation_outcome, admittance_controller::DeactivationOutcome::StopUnconfirmed);
  EXPECT_FALSE(record.stop_was_confirmed);
  EXPECT_TRUE(record.stop_attempted);
  EXPECT_TRUE(record.requires_driver_safe_stop);
  EXPECT_EQ(
    record.driver_action, admittance_controller::LifecycleDriverAction::SafeStopRequired);
  EXPECT_EQ(record.state_at_transition, admittance_controller::ExecutionState::Fault);
  // 当前状态清空，但根因保留在归档中。
  EXPECT_EQ(record.latched_fault_reason, fault_reason);
  EXPECT_FALSE(controller_->software_control_available());
}

/// 停止确认是历史事实；一旦当前反馈为 STALE，恢复和启动都必须被拒绝。
TEST_F(AdmittanceControllerTest, stale_feedback_blocks_recover_and_start_after_confirmed_stop)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 100.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 1.0),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.recover_position_tolerance", 0.1)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  controller_->request_stop_for_test();
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
  }
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  ASSERT_TRUE(controller_->stop_confirmed());
  controller_->accept_upstream_handoff_for_test(controller_->stop_context().generation);

  // 当前反馈已知过期：历史 stop_confirmed 仍为 true，但不能恢复。
  controller_->set_feedback_freshness_for_test(
    admittance_controller::InputValidity::FeedbackFreshness::STALE,
    admittance_controller::InputValidity::FeedbackTrustSource::ExternalWatchdog);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::RecoveryRejected);
  EXPECT_TRUE(controller_->stop_confirmed());
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::FeedbackStale);

  // 同一 STALE 状态下启动也被拒绝，即使参考已经同步。
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(
    controller_->last_transition().reason,
    admittance_controller::ExecutionReason::StartRejected);

  // 反馈恢复为可信 FRESH 后才允许重新恢复和启动。
  controller_->set_feedback_freshness_for_test(
    admittance_controller::InputValidity::FeedbackFreshness::FRESH,
    admittance_controller::InputValidity::FeedbackTrustSource::ExternalWatchdog);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
}

/// Running 中反馈被标记为 STALE：立即进入明确 Fault，不继续正常跟踪。
TEST_F(AdmittanceControllerTest, running_stale_feedback_enters_fault)
{
  ASSERT_EQ(SetUpController(), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);

  controller_->set_feedback_freshness_for_test(
    admittance_controller::InputValidity::FeedbackFreshness::STALE,
    admittance_controller::InputValidity::FeedbackTrustSource::ExternalWatchdog);
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::FeedbackStale);
  EXPECT_EQ(
    controller_->primary_stop_origin(), admittance_controller::StopOrigin::FeedbackInvalid);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_TRUE(controller_->driver_fault_handoff());
}

/// 恢复必须有“停止已确认”或“驱动确认可接管”之一；控制器自身静止检查不能替代。
TEST_F(AdmittanceControllerTest, recover_requires_stop_or_driver_confirmation)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 未配置停止能力：约束退出直接 Fault，没有 stop_confirmed。
  fts_state_values_[0] = 5.0;
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  // 直接 Fault 也必须发布并等待自己的待交接代次。
  const uint64_t fault_generation = controller_->execution_generation_for_test();
  ASSERT_GT(fault_generation, 0u);
  EXPECT_EQ(controller_->pending_handoff_generation_for_test(), fault_generation);
  EXPECT_EQ(controller_->confirmed_handoff_generation_for_test(), 0u);
  fts_state_values_[0] = 0.0;
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    joint_velocity_state_values_[i] = 0.0;
    controller_->set_test_position_reference(i, joint_state_values_[i]);
    controller_->set_test_velocity_reference(i, 0.0);
  }

  // 只有静止反馈，缺少确认证据：拒绝恢复并保留 Fault。
  controller_->request_recover_for_test();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_NE(controller_->latched_fault_reason(), admittance_controller::StopReason::None);

  // 驱动确认可接管但上游未终结旧目标时仍拒绝恢复。
  controller_->set_driver_hold_confirmed(true);
  controller_->request_recover_for_test();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);

  // 错误代次确认被丢弃。
  controller_->accept_upstream_handoff_for_test(fault_generation + 1);
  EXPECT_EQ(controller_->confirmed_handoff_generation_for_test(), 0u);
  controller_->request_recover_for_test();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);

  // 回显当前待交接代次后才允许重新建立 Hold。
  controller_->accept_upstream_handoff_for_test(fault_generation);
  EXPECT_EQ(controller_->confirmed_handoff_generation_for_test(), fault_generation);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_EQ(controller_->latched_fault_reason(), admittance_controller::StopReason::None);
}

/// Uninitialized 先等待静止基准进入 Hold，之后必须显式启动才进入 Running。
TEST_F(AdmittanceControllerTest, uninitialized_waits_for_stationary_baseline_then_explicit_start)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(1.0);
  controller_->set_auto_start_on_activate(false);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"})};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);

  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Uninitialized);
  EXPECT_FALSE(controller_->cycle_command_written());

  joint_velocity_state_values_.fill(0.0);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_TRUE(controller_->cycle_command_written());

  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::Hold);

  controller_->request_start_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
}

/// 停止只能从最后已写命令历史衔接，不能使用被拒绝候选、名义参考或 last_commanded_。
TEST_F(AdmittanceControllerTest, stop_starts_from_last_written_command_history)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  const std::vector<double> following_error(joint_names_.size(), 1.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("admittance.max_joint_position_offset", 1e-12),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_following_error", following_error)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 人为制造三种“候选来源”不一致：
  // - 名义参考 1.0；
  // - last_commanded_ 位置 0.0（不是停止初值来源）；
  // - 正式命令历史位置 0.5、差分速度 0.2。
  controller_->set_test_position_reference(0, 1.0);
  controller_->set_test_last_position(0, 0.0);
  controller_->command_history().position[0] = 0.5;
  controller_->command_history().velocity[0] = 0.2;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;

  // 正常候选在本周期被拒绝，随后同周期直接生成停止候选。
  fts_state_values_[0] = 5.0;
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(
    controller_->cycle_candidate_reject_reason(),
    admittance_controller::StopReason::AdmittanceLimit);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
  ASSERT_GE(controller_->stop_target().size(), 1u);
  EXPECT_NEAR(controller_->stop_target()[0], 0.5 + 0.2 * 0.2 / (2.0 * 10.0), 1e-12);
  EXPECT_GT(controller_->command_to_write().positions[0], 0.5);
  EXPECT_LT(controller_->command_to_write().positions[0], 0.51);
}

/// 力数据无效不等于停止前提失效：关节反馈/历史/周期有效时应进入受控停止。
TEST_F(AdmittanceControllerTest, force_input_invalid_requests_controlled_stop)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.02),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6))};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Running);
  const uint64_t filter_cycle = controller_->rule_filter_success_cycle();
  ASSERT_GT(filter_cycle, 0u);

  fts_state_values_[0] = std::numeric_limits<double>::quiet_NaN();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
  // 无效测量不能推进滤波记忆。
  EXPECT_EQ(controller_->rule_filter_success_cycle(), filter_cycle);
  EXPECT_EQ(
    controller_->primary_stop_origin(), admittance_controller::StopOrigin::ForceInputInvalid);
  EXPECT_EQ(
    controller_->primary_stop_reason(), admittance_controller::StopReason::InvalidInput);
  EXPECT_EQ(
    controller_->latched_fault_reason(), admittance_controller::StopReason::InvalidInput);

  // 力仍然无效不影响停止：停止命令不依赖力输入，反馈满足后进入 Hold。
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    if (controller_->execution_state() == admittance_controller::ExecutionState::Hold)
    {
      break;
    }
    ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      joint_state_values_[i] = controller_->command_to_write().positions[i];
      joint_velocity_state_values_[i] = 0.0;
    }
  }
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_TRUE(controller_->stop_confirmed());
}

/// 关节反馈无效时不能假定停止初始条件，直接进入 Fault 而不是生成停止命令。
TEST_F(AdmittanceControllerTest, joint_feedback_invalid_enters_fault_without_stop)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  joint_state_values_[0] = std::numeric_limits<double>::quiet_NaN();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(
    controller_->primary_stop_origin(), admittance_controller::StopOrigin::FeedbackInvalid);
  EXPECT_EQ(
    controller_->primary_stop_reason(), admittance_controller::StopReason::InvalidInput);
}

/// 停止过程中关节速度反馈失效：记录为二次故障并升级 Fault，不覆盖原始停止原因。
TEST_F(AdmittanceControllerTest, stop_escalates_when_feedback_becomes_invalid)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);

  joint_velocity_state_values_[0] = std::numeric_limits<double>::quiet_NaN();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(
    controller_->primary_stop_origin(), admittance_controller::StopOrigin::UserStop);
  EXPECT_EQ(
    controller_->secondary_fault_origin(), admittance_controller::StopOrigin::FeedbackInvalid);
  EXPECT_EQ(
    controller_->secondary_fault_reason(), admittance_controller::StopReason::InvalidInput);
  EXPECT_FALSE(controller_->cycle_command_written());
}

/// Stopping 升级到 Fault：发布、确认和恢复门控使用同一新代次，旧停止确认立即失效。
TEST_F(AdmittanceControllerTest, stopping_escalation_fault_uses_new_handoff_generation)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  const uint64_t stop_generation = controller_->pending_handoff_generation_for_test();
  ASSERT_GT(stop_generation, 0u);

  // 停止中反馈失效：升级 Fault，建立新的待交接代次。
  joint_velocity_state_values_[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  const uint64_t fault_generation = controller_->execution_generation_for_test();
  EXPECT_GT(fault_generation, stop_generation);
  EXPECT_EQ(controller_->pending_handoff_generation_for_test(), fault_generation);
  EXPECT_EQ(controller_->confirmed_handoff_generation_for_test(), 0u);

  // 恢复现场，但先只回显旧的停止代次：必须被丢弃，不能解锁 Fault 恢复。
  joint_velocity_state_values_.fill(0.0);
  controller_->set_driver_hold_confirmed(true);
  controller_->accept_upstream_handoff_for_test(stop_generation);
  EXPECT_EQ(controller_->confirmed_handoff_generation_for_test(), 0u);
  controller_->request_recover_for_test();
  EXPECT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);

  // 回显 Fault 代次后才允许恢复。
  controller_->accept_upstream_handoff_for_test(fault_generation);
  EXPECT_EQ(controller_->confirmed_handoff_generation_for_test(), fault_generation);
  controller_->request_recover_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
}

/// 停止过程中命令历史失效：不能继续差分生成停止命令，升级 Fault。
TEST_F(AdmittanceControllerTest, stop_escalates_when_history_becomes_invalid)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);

  controller_->command_history().valid = false;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(
    controller_->secondary_fault_origin(), admittance_controller::StopOrigin::HistoryInvalid);
  EXPECT_EQ(
    controller_->secondary_fault_reason(),
    admittance_controller::StopReason::CommandHistoryInvalid);
  EXPECT_FALSE(controller_->cycle_command_written());
}

/// 正常取消进入受控停止，但来源/事件与故障退出分开，且不锁存故障。
TEST_F(AdmittanceControllerTest, cancel_is_controlled_stop_and_not_a_fault)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.02)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->request_cancel_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
  EXPECT_EQ(controller_->primary_stop_origin(), admittance_controller::StopOrigin::UserCancel);
  EXPECT_EQ(controller_->primary_stop_reason(), admittance_controller::StopReason::Cancel);
  EXPECT_EQ(controller_->latched_fault_reason(), admittance_controller::StopReason::None);
}

/// 周期无效时不能伪造周期生成停止轨迹，直接升级 Fault 并记录来源。
TEST_F(AdmittanceControllerTest, period_anomaly_requests_fault_with_origin)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.0)),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(
    controller_->primary_stop_origin(), admittance_controller::StopOrigin::PeriodInvalid);
  EXPECT_EQ(
    controller_->primary_stop_reason(), admittance_controller::StopReason::PeriodAnomaly);
}

/// 命令接口不可用时不能假装写入停止命令。
TEST_F(AdmittanceControllerTest, unavailable_command_interface_prevents_stop)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->clear_command_interfaces_for_test();
  controller_->request_stop_for_test();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::None);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_FALSE(controller_->command_interfaces_available_for_test());
}

/// 外部变换/运动学失效不妨碍关节空间停止；停止过程不重新查询变换。
TEST_F(AdmittanceControllerTest, external_transform_failure_can_use_controlled_stop)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("base_transform_topic", std::string("/test/base_transform")),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.02),
    rclcpp::Parameter("stop.stop_position_tolerance", std::vector<double>(joint_names_.size(), 1e-6)),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6))};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();

  geometry_msgs::msg::TransformStamped msg;
  msg.header.frame_id = controller_->configured_world_frame();
  msg.child_frame_id = controller_->configured_base_frame();
  msg.header.stamp = builtin_interfaces::msg::Time();
  controller_->inject_base_transform(msg);
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), period),
    controller_interface::return_type::OK);

  controller_->clear_base_transform();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(controller_->command_source(), admittance_controller::CommandSource::ControlledStop);
  EXPECT_EQ(
    controller_->primary_stop_origin(), admittance_controller::StopOrigin::KinematicsError);

  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    joint_state_values_[i] = controller_->command_to_write().positions[i];
    joint_velocity_state_values_[i] = 0.0;
  }
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0, 0, RCL_ROS_TIME), period),
    controller_interface::return_type::OK);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
}

/// 停止确认超时升级 Fault，并保留原始停止原因与二次故障。
TEST_F(AdmittanceControllerTest, stop_confirmation_timeout_escalates_to_fault)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 0.03),
    rclcpp::Parameter("stop.stopped_velocity_tolerance", std::vector<double>(joint_names_.size(), 1e-6))};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 反馈始终有非零速度，停止曲线完成后也无法满足确认阈值。
  joint_velocity_state_values_[0] = 1.0;
  controller_->request_stop_for_test();
  for (int cycle = 0; cycle < 10; ++cycle)
  {
    controller_->update(rclcpp::Time(0), period);
    if (controller_->execution_state() == admittance_controller::ExecutionState::Fault)
    {
      break;
    }
  }
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(
    controller_->primary_stop_origin(), admittance_controller::StopOrigin::UserStop);
  EXPECT_EQ(
    controller_->secondary_fault_origin(), admittance_controller::StopOrigin::StopTimeout);
  EXPECT_EQ(
    controller_->secondary_fault_reason(),
    admittance_controller::StopReason::StopConfirmationTimeout);
}

/// Hold 不再调用正常导纳候选；无效周期仍由周期入口直接升级 Fault。
TEST_F(AdmittanceControllerTest, hold_rejects_invalid_period_without_normal_candidate)
{
  controller_->set_auto_start_on_activate(false);
  auto overrides = {rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
                    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Hold);
  EXPECT_TRUE(controller_->cycle_command_written());

  // Hold 分支不经过 prepare_candidate()，不能因此跳过周期检查。
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.0)),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(
    controller_->primary_stop_origin(), admittance_controller::StopOrigin::PeriodInvalid);
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::PeriodAnomaly);
}

/// Stopping 分支同样不调用正常候选；无效周期直接升级，不使用默认 dt 继续停止。
TEST_F(AdmittanceControllerTest, stopping_rejects_invalid_period_without_normal_candidate)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.0)),
    controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(
    controller_->secondary_fault_origin(), admittance_controller::StopOrigin::PeriodInvalid);
  EXPECT_EQ(
    controller_->secondary_fault_reason(), admittance_controller::StopReason::PeriodAnomaly);
}

/// 停止边界使用本周期快照，而不是配置时的旧 joint_limits_。
TEST_F(AdmittanceControllerTest, stop_uses_current_cycle_joint_limits)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 运行中更新边界，使其小于最后命令位置；停止目标应因当前边界不可行而升级 Fault。
  controller_->set_test_joint_limit(0, false, true, 0.0, 0.05);
  controller_->request_stop_for_test();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::BrakeInfeasible);
  EXPECT_GT(
    controller_->cycle_fault_detail().required_space,
    controller_->cycle_fault_detail().remaining_space);
}

/// 进入停止前必须确认反馈仍能跟踪最后已写命令；跟随误差超限直接拒绝停止。
TEST_F(AdmittanceControllerTest, stop_request_rejects_following_error_before_start)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  const std::vector<double> following_error(joint_names_.size(), 1e-2);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_following_error", following_error)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  joint_state_values_[0] += 0.1;
  controller_->request_stop_for_test();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::StopFollowingError);
  EXPECT_FALSE(controller_->stop_state().active);
}

/// 停止过程中反馈相对当前停止命令的跟随误差超限时升级 Fault。
TEST_F(AdmittanceControllerTest, stop_following_error_escalates_during_stop)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  const std::vector<double> following_error(joint_names_.size(), 1e-2);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_following_error", following_error)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  ASSERT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);

  // 已进入停止后反馈偏离停止命令；下一周期候选跟随误差超限。
  joint_state_values_[0] += 0.1;
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_FALSE(controller_->cycle_command_written());
  EXPECT_EQ(
    controller_->cycle_output_fault_reason(),
    admittance_controller::StopReason::StopFollowingError);
  EXPECT_EQ(
    controller_->secondary_fault_reason(),
    admittance_controller::StopReason::StopFollowingError);
}

/// 跟随误差必须对比上一条已写命令：新候选尚未下发，不能要求硬件提前到达。
TEST_F(AdmittanceControllerTest, stop_following_error_uses_last_written_command)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  const std::vector<double> following_error(joint_names_.size(), 0.003);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_following_error", following_error),
    rclcpp::Parameter("stop.stop_settle_duration", 0.01),
    rclcpp::Parameter("stop.stop_timeout", 2.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 让停止首步位移 0.4 * 0.01 = 0.004，大于跟随误差阈值 0.003。
  controller_->command_history().velocity[0] = 0.5;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  const double last_written = controller_->command_history().position[0];
  joint_state_values_[0] = last_written;
  controller_->request_stop_for_test();
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  // 反馈仍准确停在上一命令；新候选位移较大，但尚未写入，不应误判跟随误差。
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Stopping);
  EXPECT_EQ(controller_->cycle_output_fault_reason(), admittance_controller::StopReason::None);
  EXPECT_TRUE(controller_->cycle_command_written());
  EXPECT_GT(
    std::abs(controller_->command_to_write().positions[0] - last_written), 0.003);
  EXPECT_EQ(controller_->latched_fault_reason(), admittance_controller::StopReason::None);

  // 下一周期硬件已有机会执行上一条命令；反馈到位后继续通过。
  for (size_t i = 0; i < joint_names_.size(); ++i)
  {
    joint_state_values_[i] = controller_->command_to_write().positions[i];
    joint_velocity_state_values_[i] = 0.0;
  }
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);
  EXPECT_NE(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
}

/// 停止逐关节数组长度必须初始化/配置阶段校验，不能等到停止触发。
TEST_F(AdmittanceControllerTest, stop_arrays_must_match_joint_count)
{
  const std::vector<double> deceleration(joint_names_.size(), 1.0);
  const std::vector<double> wrong_length(joint_names_.size() - 1, 0.1);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_following_error", wrong_length)};
  EXPECT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::ERROR);
}

/// 停止减速度不得超过已配置的最终加速度上限。
TEST_F(AdmittanceControllerTest, stop_deceleration_must_respect_acceleration_limit)
{
  const std::vector<double> deceleration(joint_names_.size(), 4.0);
  const std::vector<double> acceleration_limit(joint_names_.size(), 1.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("admittance.enable_joint_acceleration_limit", true),
    rclcpp::Parameter("admittance.max_joint_acceleration", acceleration_limit),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  EXPECT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::ERROR);
}

/// 启用单周期速度变化限制时，停止减速度必须在最大周期内满足该限制。
TEST_F(AdmittanceControllerTest, stop_deceleration_must_respect_velocity_step_limit)
{
  const std::vector<double> deceleration(joint_names_.size(), 10.0);
  const std::vector<double> velocity_step_limit(joint_names_.size(), 0.01);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("control_period.max", 0.01),
    rclcpp::Parameter("admittance.max_joint_velocity_step_array", velocity_step_limit),
    rclcpp::Parameter("stop.stop_deceleration", deceleration)};
  EXPECT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::ERROR);
}

/// 制动可行性：接近上/下限向外运动不可行，向内运动可行。
TEST_F(AdmittanceControllerTest, brake_feasibility_checks_direction_and_boundary)
{
  const std::vector<double> deceleration(joint_names_.size(), 1.0);
  const std::vector<double> zero_margin(joint_names_.size(), 0.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_following_error", zero_margin),
    rclcpp::Parameter("stop.stop_position_margin", zero_margin),
    rclcpp::Parameter("stop.stop_settle_duration", 0.1),
    rclcpp::Parameter("stop.stop_timeout", 2.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  std::vector<double> position(joint_names_.size(), 0.0);
  std::vector<double> velocity(joint_names_.size(), 0.0);
  admittance_controller::FaultDetail detail;

  // 接近上限并向外运动。
  position[0] = 2.96;
  velocity[0] = 1.0;
  EXPECT_FALSE(controller_->check_brake_feasibility_for_test(position, velocity, 0.01, detail));
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::BrakeInfeasible);
  EXPECT_EQ(detail.joint, 0);
  EXPECT_GT(detail.required_space, detail.remaining_space);

  // 接近下限并向外运动。
  position[0] = -2.96;
  velocity[0] = -1.0;
  EXPECT_FALSE(controller_->check_brake_feasibility_for_test(position, velocity, 0.01, detail));
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::BrakeInfeasible);
  EXPECT_GT(detail.required_space, detail.remaining_space);

  // 接近上限但向内运动，制动空间充足。
  position[0] = 2.96;
  velocity[0] = -1.0;
  EXPECT_TRUE(controller_->check_brake_feasibility_for_test(position, velocity, 0.01, detail));
}

/// 最大停止时间必须覆盖离散减速时间与稳定确认时间。
TEST_F(AdmittanceControllerTest, brake_feasibility_checks_stop_time_budget)
{
  const std::vector<double> deceleration(joint_names_.size(), 1.0);
  const std::vector<double> zero_margin(joint_names_.size(), 0.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_following_error", zero_margin),
    rclcpp::Parameter("stop.stop_position_margin", zero_margin),
    rclcpp::Parameter("stop.stop_settle_duration", 0.1),
    rclcpp::Parameter("stop.stop_timeout", 0.5)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  std::vector<double> position(joint_names_.size(), 0.0);
  std::vector<double> velocity(joint_names_.size(), 0.0);
  velocity[0] = 1.0;
  admittance_controller::FaultDetail detail;
  EXPECT_FALSE(controller_->check_brake_feasibility_for_test(position, velocity, 0.01, detail));
  EXPECT_EQ(detail.reason, admittance_controller::StopReason::BrakeInfeasible);
  EXPECT_GT(detail.value, detail.limit);
}

/// 停止开始前即拒绝制动空间不足的请求，记录所需/剩余空间。
TEST_F(AdmittanceControllerTest, stop_request_rejects_insufficient_braking_space)
{
  state_interface_types_ = {"position", "velocity"};
  joint_velocity_state_values_.fill(0.0);
  const std::vector<double> deceleration(joint_names_.size(), 1.0);
  const std::vector<double> zero_margin(joint_names_.size(), 0.0);
  auto overrides = {
    rclcpp::Parameter("gravity_compensation.CoG.force", 0.0),
    rclcpp::Parameter("ft_sensor.filter_coefficient", 1.0),
    rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"}),
    rclcpp::Parameter("stop.stop_deceleration", deceleration),
    rclcpp::Parameter("stop.stop_following_error", zero_margin),
    rclcpp::Parameter("stop.stop_position_margin", zero_margin),
    rclcpp::Parameter("stop.stop_settle_duration", 0.1),
    rclcpp::Parameter("stop.stop_timeout", 2.0)};
  ASSERT_EQ(SetUpController("test_admittance_controller", overrides),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  broadcast_tfs();
  const auto period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(controller_->update(rclcpp::Time(0), period), controller_interface::return_type::OK);

  controller_->command_history().position[0] = 2.96;
  controller_->command_history().velocity[0] = 1.0;
  controller_->command_history().velocity_valid = true;
  controller_->command_history().acceleration_valid = true;
  joint_state_values_[0] = 2.96;
  joint_velocity_state_values_[0] = 1.0;

  controller_->request_stop_for_test();
  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), period), controller_interface::return_type::ERROR);
  EXPECT_EQ(controller_->execution_state(), admittance_controller::ExecutionState::Fault);
  EXPECT_EQ(
    controller_->cycle_fault_reason(), admittance_controller::StopReason::BrakeInfeasible);
  EXPECT_EQ(controller_->cycle_fault_detail().joint, 0);
  EXPECT_GT(
    controller_->cycle_fault_detail().required_space,
    controller_->cycle_fault_detail().remaining_space);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

// Add test, wrong interfaces
