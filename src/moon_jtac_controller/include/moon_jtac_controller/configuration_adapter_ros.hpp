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

#ifndef MOON_JTAC_CONTROLLER__CONFIGURATION_ADAPTER_ROS_HPP_
#define MOON_JTAC_CONTROLLER__CONFIGURATION_ADAPTER_ROS_HPP_

/// ROS 配置适配层：只读取已生成的参数对象，填充纯 JtacConfigurationInput。
/// 纯校验和派生仍在 types/jtac_configuration.hpp 中，非 ROS 宿主可直接使用。

#include <string>

#include "admittance_controller/admittance_controller_parameters.hpp"
#include "moon_jtac_controller/moon_jtac_controller_parameters.hpp"
#include "moon_jtac_controller/types/jtac_configuration.hpp"

namespace moon_jtac_controller
{
/// 将 JTAC 与导纳参数对象转换为纯输入。admittance 为空表示导纳关闭。
/// admittance_parameters_external=true 时导纳数值/运动学字段由注入的运行对象
/// 自行校验，本适配器只解析 JTAC 顶层配置。
JtacConfigurationInput configuration_input_from_params(
  const Params & jtac, const admittance_controller::Params * admittance,
  const ParameterVersions & versions, const std::string & model_digest = "",
  bool admittance_parameters_external = false);

/// 转换后立即执行纯校验；失败原因带阶段与字段。
bool load_jtac_configuration(
  const Params & jtac, const admittance_controller::Params * admittance,
  const ParameterVersions & versions, JtacConfiguration & configuration,
  ConfigurationError & error, const std::string & model_digest = "",
  bool admittance_parameters_external = false);

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__CONFIGURATION_ADAPTER_ROS_HPP_
