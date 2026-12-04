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

#ifndef MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_ROS_HPP_
#define MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_ROS_HPP_

#include <memory>
#include <string>
#include <vector>

#include "moon_jtac_controller/admittance_input.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace moon_jtac_controller
{
/// ROS 工厂：读取 `admittance_controller` 参数块、创建插件与外部变换订阅，
/// 返回只暴露纯接口的 AdmittanceInput。核心不直接接触 Node、参数或消息。
/// 失败时返回 nullptr 并在 error 中给出原因（非实时配置路径）。
std::unique_ptr<AdmittanceInput> make_admittance_rule_input(
  const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node,
  const std::string & prefix,
  const std::vector<std::string> & joints,
  const std::vector<std::string> & command_interfaces,
  const std::vector<std::string> & state_interfaces,
  std::string & error);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__ADMITTANCE_INPUT_ROS_HPP_
