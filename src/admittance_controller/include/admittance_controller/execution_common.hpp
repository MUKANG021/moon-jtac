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

#ifndef ADMITTANCE_CONTROLLER__EXECUTION_COMMON_HPP_
#define ADMITTANCE_CONTROLLER__EXECUTION_COMMON_HPP_

/// 公共执行库的聚合头：只包含共用实现，不包含任何控制器实例状态。
/// 每个控制器实例必须分别持有自己的状态机、命令历史与停止上下文；
/// 本库不提供单例、全局缓冲或跨实例共享的可变数据。

#include "admittance_controller/brake_feasibility.hpp"
#include "admittance_controller/command_history.hpp"
#include "admittance_controller/execution_state_machine.hpp"
#include "admittance_controller/fault_types.hpp"
#include "admittance_controller/stop_generator.hpp"

#endif  // ADMITTANCE_CONTROLLER__EXECUTION_COMMON_HPP_
