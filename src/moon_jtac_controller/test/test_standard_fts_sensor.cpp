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

#include <array>
#include <string>
#include <vector>

#include "hardware_interface/sensor_interface.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace admittance_controller_test
{
/// 仅供集成测试：导出 semantic_components::ForceTorqueSensor 期望的标准接口名。
class StandardFtsSensor : public hardware_interface::SensorInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & hardware_info) override
  {
    if (hardware_interface::SensorInterface::on_init(hardware_info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (info_.sensors.empty())
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
    values_.fill(0.0);
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> interfaces;
    const std::string & sensor_name = info_.sensors[0].name;
    const std::array<const char *, 6> names = {
      "force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"};
    for (size_t i = 0; i < names.size(); ++i)
    {
      interfaces.emplace_back(sensor_name, names[i], &values_[i]);
    }
    return interfaces;
  }

  hardware_interface::return_type read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    return hardware_interface::return_type::OK;
  }

private:
  std::array<double, 6> values_{};
};
}  // namespace admittance_controller_test

PLUGINLIB_EXPORT_CLASS(
  admittance_controller_test::StandardFtsSensor, hardware_interface::SensorInterface)
