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

// 编译期边界检查：这些纯类型头只允许标准库，不得引入 ROS 头。
// standalone 构建不提供 /opt/ros 头路径；若纯头意外包含 ROS，此目标直接编译失败。

#include "admittance_controller/admittance_runtime.hpp"
#include "admittance_controller/joint_command_types.hpp"
#include "moon_jtac_controller/admittance_input.hpp"
#include "moon_jtac_controller/goal_ledger.hpp"
#include "moon_jtac_controller/goal_management.hpp"
#include "moon_jtac_controller/jtac_core.hpp"
#include "moon_jtac_controller/types/trajectory_request.hpp"

namespace
{
[[maybe_unused]] void instantiate_pure_types()
{
  admittance_controller::JointCommand command;
  command.position = {0.1, 0.2};
  command.position_available = true;
  const auto command_view = admittance_controller::view(command);
  static_cast<void>(command_view);

  admittance_controller::JointSample sample;
  sample.joint_count = 2;
  sample.position = {command.position.data(), command.position.size()};

  moon_jtac_controller::TrajectoryRequest request;
  request.joint_names = {"joint_a", "joint_b"};
  request.points.emplace_back();
  request.points[0].positions = {0.1, 0.2};
  request.points[0].positions_provided = true;
  request.points[0].time_from_start.nanoseconds = 0;
  request.path_tolerance.push_back({"joint_a", 0.0, -1.0, 0.0});

  admittance_controller::AdmittanceRuntimeInput runtime_input;
  runtime_input.input_sizes_valid = false;
  moon_jtac_controller::AdmittanceCycleInput cycle_input;
  cycle_input.measured_wrench.setZero();
}
}  // namespace
