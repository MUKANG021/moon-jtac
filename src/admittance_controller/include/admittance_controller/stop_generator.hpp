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

#ifndef ADMITTANCE_CONTROLLER__STOP_GENERATOR_HPP_
#define ADMITTANCE_CONTROLLER__STOP_GENERATOR_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace admittance_controller
{
/// 停止生成结果。不依赖 ROS，也不执行最终命令约束检查。
enum class StopGeneratorResult
{
  Ok = 0,
  NotConfigured,      // configure() 未成功，或输入尺寸不匹配
  HistoryUnavailable,  // 正式命令速度历史无效，无法确定停止初速度
  InvalidInput,        // 非有限状态、非法周期或非法减速度
  TargetOutOfBounds,   // 计算出的停止目标超出位置边界
};

/// 停止生成输入：只有数值数组和周期。所有指针由调用方保证长度等于 num_joints。
struct StopGeneratorInput
{
  size_t num_joints = 0;
  const double * position = nullptr;      // 最后写入命令位置
  const double * velocity = nullptr;      // 正式命令历史速度
  const double * lower = nullptr;         // 运行位置下界
  const double * upper = nullptr;         // 运行位置上界
  const double * deceleration = nullptr;  // 每关节停止减速度，有限正数
  const double * position_margin = nullptr;  // 额外制动距离，有限非负（目标预测用）
  // 可选逐关节上限；nullptr 表示对应限制未启用。
  const double * acceleration_limit = nullptr;
  const double * velocity_step_limit = nullptr;
  bool history_valid = false;
  bool velocity_valid = false;
};

/// 正式停止运动状态：只对应“最近一次成功写入”的停止命令。
struct StopState
{
  uint64_t stop_id = 0;
  double elapsed_time = 0.0;
  bool active = false;
  bool complete = false;
};

/// 停止生成输出：数组由 configure() 预分配，step() 只写元素。
/// next_state 是候选状态；调用方在写入成功后才能把它提交为正式 StopState。
struct StopGeneratorOutput
{
  double * position = nullptr;
  double * velocity = nullptr;
  double * acceleration = nullptr;
  double * target_position = nullptr;
  StopState next_state;
  bool profile_complete = false;
  double remaining_time = 0.0;
};

/**
 * @brief 无 ROS 依赖的停止候选生成器。
 *
 * start() 根据最后命令位置/速度和每关节减速度计算停止目标，并检查目标位置边界；
 * step(dt, ...) 生成匀速减速度曲线上的当前命令。整个过程中不访问反馈、不写接口、
 * 不执行最终约束检查，也不决定执行状态。
 */
class StopGenerator
{
public:
  /// 配置阶段分配所有缓冲；这是本类唯一的动态分配入口。
  bool configure(size_t num_joints);

  /// 开始一段停止轨迹；只建立停止计划，不推进运动状态，也不修改正式 StopState。
  StopGeneratorResult start(const StopGeneratorInput & input);

  /// 从给定正式状态与命令历史计算下一候选；const 且不修改任何成员。
  /// 采用逐关节离散减速：v_next = sign(v)*max(|v|-b*dt,0)，q_next = q + v_next*dt。
  /// dt 必须有限且大于 0，next_state 只在调用方写入成功后提交。
  StopGeneratorResult step(
    const StopState & state, const StopGeneratorInput & input, double dt,
    StopGeneratorOutput & output) const;

  /// 停止计划建立后的初始运动状态（尚未写入，不属于正式状态）。
  StopState initial_state(uint64_t stop_id) const;

  /// 清除停止计划，保留已分配缓冲。
  void reset();

  bool active() const { return active_; }
  size_t size() const { return num_joints_; }

  /// 最近一次 start() 计算出的停止目标；仅在 active() 为 true 时有意义。
  const std::vector<double> & target() const { return target_position_; }

private:
  bool buffers_ready() const;

  size_t num_joints_ = 0;
  std::vector<double> target_position_;
  bool active_ = false;
  bool initial_complete_ = false;
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__STOP_GENERATOR_HPP_
