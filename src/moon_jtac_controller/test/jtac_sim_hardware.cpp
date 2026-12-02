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

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "jtac_test_hardware_state.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/time.hpp"

namespace moon_jtac_controller_test
{
namespace
{
using FtBias = std::array<double, 6>;

/// 六维力 state 接口名称 -> 分量索引；其他接口返回 -1。
int ft_component_index(const std::string & name)
{
  if (name == "force.x") return 0;
  if (name == "force.y") return 1;
  if (name == "force.z") return 2;
  if (name == "torque.x") return 3;
  if (name == "torque.y") return 4;
  if (name == "torque.z") return 5;
  return -1;
}

/// 有效性元数据：0=valid, 1=age, 2=sequence。
int ft_meta_kind(const std::string & name)
{
  if (name == "valid") return 0;
  if (name == "age") return 1;
  if (name == "sequence") return 2;
  return -1;
}

/// 与实机驱动相同语义：URDF 中的 ft_bias 是接口层固定零偏。
bool parse_ft_bias(const std::string & text, FtBias & bias)
{
  std::stringstream stream(text);
  for (size_t index = 0; index < bias.size(); ++index)
  {
    std::string item;
    if (!std::getline(stream, item, ','))
    {
      return false;
    }
    try
    {
      bias[index] = std::stod(item);
    }
    catch (const std::exception &)
    {
      return false;
    }
    if (!std::isfinite(bias[index]))
    {
      return false;
    }
  }
  return true;
}
}  // namespace

/**
 * @brief 集成测试用一阶跟随硬件。
 *
 * 位置反馈以 alpha 比例跟随最后写入的位置命令，速度反馈是该周期位置差分的
 * 真实导数，而不是常数零。这样停止确认必须等到反馈速度实际衰减、位置实际
 * 收敛，才能通过；不能靠“速度永远为零”伪造停止。
 *
 * 故障模式来自测试进程的共享状态：
 * - Freeze：保持模型位置不变，速度报 0（位置滞后会触发跟随保护/停止失败）；
 * - Deviation：模型正常跟随，但发布的位置叠加固定偏差；
 * - Invalid：发布 NaN 位置/速度。
 * 从 Freeze/Invalid 恢复时，模型重新同步到当前命令，避免恢复后位置跳变。
 *
 * 同一系统组件内的传感器（如六维力）也由本类导出 state 接口：测试注入原始
 * 读数，read() 按 URDF `ft_bias` 扣除固定零偏后写入接口，模拟实机驱动语义。
 */
class JtacSimHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & hardware_info) override
  {
    if (hardware_interface::SystemInterface::on_init(hardware_info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (info_.joints.empty() || info_.joints.size() > jtac_test_hardware::kMaxTestJoints)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
    const size_t count = info_.joints.size();
    position_state_.assign(count, 0.0);
    velocity_state_.assign(count, 0.0);
    position_command_.assign(count, 0.0);
    model_position_.assign(count, 0.0);
    // 同一系统组件内的六维力传感器：导出 state 接口，数值来自测试进程
    // 注入的“原始读数”减去 URDF 固定零偏（ft_bias）。
    sensor_slots_.clear();
    sensor_state_.clear();
    ft_sim_sequence_ = 0;
    ft_sim_seen_ = false;
    ft_sim_last_change_ = std::chrono::steady_clock::time_point{};
    for (const auto & sensor : info_.sensors)
    {
      FtBias bias{};
      const auto parameter = sensor.parameters.find("ft_bias");
      if (parameter != sensor.parameters.end() && !parse_ft_bias(parameter->second, bias))
      {
        RCLCPP_ERROR(
          rclcpp::get_logger("JtacSimHardware"),
          "传感器 %s 的 ft_bias 必须是 6 个逗号分隔的有限数",
          sensor.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      for (const auto & state_interface : sensor.state_interfaces)
      {
        const int component = ft_component_index(state_interface.name);
        const int meta = component >= 0 ? -1 : ft_meta_kind(state_interface.name);
        if (component < 0 && meta < 0)
        {
          RCLCPP_ERROR(
            rclcpp::get_logger("JtacSimHardware"),
            "传感器 %s 未知 state_interface '%s'（应为六维力或 valid/age/sequence）",
            sensor.name.c_str(), state_interface.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        sensor_slots_.push_back(
          SensorSlot{
            component,
            component >= 0 ? bias[static_cast<size_t>(component)] : 0.0,
            meta});
        sensor_state_.push_back(0.0);
      }
    }
    previous_mode_ = jtac_test_hardware::feedback_mode();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    // 激活时从当前反馈建立命令，避免控制器接管瞬间产生位置阶跃。
    position_command_ = position_state_;
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> interfaces;
    interfaces.reserve(info_.joints.size() * 2 + sensor_state_.size());
    for (size_t joint = 0; joint < info_.joints.size(); ++joint)
    {
      const std::string & name = info_.joints[joint].name;
      interfaces.emplace_back(
        name, hardware_interface::HW_IF_POSITION, &position_state_[joint]);
      interfaces.emplace_back(
        name, hardware_interface::HW_IF_VELOCITY, &velocity_state_[joint]);
    }
    size_t slot = 0;
    for (const auto & sensor : info_.sensors)
    {
      for (const auto & state_interface : sensor.state_interfaces)
      {
        interfaces.emplace_back(
          sensor.name, state_interface.name, &sensor_state_[slot]);
        ++slot;
      }
    }
    return interfaces;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.reserve(info_.joints.size());
    for (size_t joint = 0; joint < info_.joints.size(); ++joint)
    {
      interfaces.emplace_back(
        info_.joints[joint].name, hardware_interface::HW_IF_POSITION,
        &position_command_[joint]);
    }
    return interfaces;
  }

  hardware_interface::return_type read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & period) override
  {
    const double dt = period.seconds();
    if (!std::isfinite(dt) || dt <= 0.0)
    {
      return hardware_interface::return_type::ERROR;
    }
    const auto mode = jtac_test_hardware::feedback_mode();
    if (mode == jtac_test_hardware::FeedbackMode::ReadError)
    {
      // 驱动失去反馈：不更新任何状态，也不伪造“已停止”。
      return hardware_interface::return_type::ERROR;
    }
    const double deviation = jtac_test_hardware::following_deviation();
    const double velocity_bias = jtac_test_hardware::velocity_bias();
    const bool recovered =
      (previous_mode_ == jtac_test_hardware::FeedbackMode::Freeze ||
      previous_mode_ == jtac_test_hardware::FeedbackMode::Invalid) &&
      mode != jtac_test_hardware::FeedbackMode::Freeze &&
      mode != jtac_test_hardware::FeedbackMode::Invalid;

    for (size_t joint = 0; joint < position_state_.size(); ++joint)
    {
      if (mode == jtac_test_hardware::FeedbackMode::Freeze)
      {
        velocity_state_[joint] = 0.0;
      }
      else if (mode == jtac_test_hardware::FeedbackMode::Invalid)
      {
        position_state_[joint] = std::numeric_limits<double>::quiet_NaN();
        velocity_state_[joint] = std::numeric_limits<double>::quiet_NaN();
      }
      else
      {
        if (recovered)
        {
          // 故障解除后把模型同步到当前命令，避免反馈位置跳回旧值。
          model_position_[joint] = position_command_[joint];
          velocity_state_[joint] = 0.0;
        }
        const double before = model_position_[joint];
        const double next =
          before + kFollowingGain * (position_command_[joint] - before);
        model_position_[joint] = next;
        // 速度反馈是位置差分的真实导数；偏置只叠加在发布的速度上，
        // 用于验证接管时“实际反馈不再静止”的拒绝路径。
        velocity_state_[joint] = (next - before) / dt + velocity_bias;
        position_state_[joint] =
          next + (mode == jtac_test_hardware::FeedbackMode::Deviation
          ? deviation : 0.0);
      }
      jtac_test_hardware::publish_simulated_state(
        joint, position_state_[joint], velocity_state_[joint]);
    }
    // 固定零偏在接口层只扣一次；控制器随后只做重力/质心补偿。
    // 元数据模拟真实硬件：正常每周期都有新序列；冻结时数值保持有限，
    // sequence 不变而 age 持续增长，最后由硬件新鲜度阈值把 valid 置 0。
    const auto ft_now = std::chrono::steady_clock::now();
    if (!jtac_test_hardware::ft_frozen())
    {
      ++ft_sim_sequence_;
      ft_sim_last_change_ = ft_now;
      ft_sim_seen_ = true;
    }
    const double ft_age = ft_sim_seen_
      ? std::chrono::duration<double>(ft_now - ft_sim_last_change_).count()
      : -1.0;
    const bool ft_valid = ft_sim_seen_ && ft_age <= 0.5;
    for (size_t slot = 0; slot < sensor_slots_.size(); ++slot)
    {
      const int component = sensor_slots_[slot].component;
      if (component >= 0)
      {
        sensor_state_[slot] = jtac_test_hardware::ft_raw(
          static_cast<size_t>(component)) - sensor_slots_[slot].bias;
      }
      else if (sensor_slots_[slot].meta_kind == 0)
      {
        sensor_state_[slot] = ft_valid ? 1.0 : 0.0;
      }
      else if (sensor_slots_[slot].meta_kind == 1)
      {
        sensor_state_[slot] = ft_age;
      }
      else if (sensor_slots_[slot].meta_kind == 2)
      {
        sensor_state_[slot] = ft_sim_seen_
          ? static_cast<double>(ft_sim_sequence_) : -1.0;
      }
    }
    previous_mode_ = mode;
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    // 命令接口直接由 ResourceManager 写入 position_command_；这里不需要复制。
    return hardware_interface::return_type::OK;
  }

private:
  struct SensorSlot
  {
    int component = -1;
    double bias = 0.0;
    int meta_kind = -1;
  };

  static constexpr double kFollowingGain = 0.5;
  std::vector<double> position_state_;
  std::vector<double> velocity_state_;
  std::vector<double> position_command_;
  std::vector<double> model_position_;
  std::vector<SensorSlot> sensor_slots_;
  std::vector<double> sensor_state_;
  uint64_t ft_sim_sequence_ = 0;
  bool ft_sim_seen_ = false;
  std::chrono::steady_clock::time_point ft_sim_last_change_{};
  jtac_test_hardware::FeedbackMode previous_mode_ =
    jtac_test_hardware::FeedbackMode::Normal;
};
}  // namespace moon_jtac_controller_test

PLUGINLIB_EXPORT_CLASS(
  moon_jtac_controller_test::JtacSimHardware,
  hardware_interface::SystemInterface)
