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

#ifndef MOON_JTAC_CONTROLLER__TEST__JTAC_TEST_HARDWARE_STATE_HPP_
#define MOON_JTAC_CONTROLLER__TEST__JTAC_TEST_HARDWARE_STATE_HPP_

#include <array>
#include <cstddef>

namespace jtac_test_hardware
{
/// 测试硬件反馈模式；由测试进程设置，硬件插件的 read() 读取。
enum class FeedbackMode : int
{
  Normal = 0,
  Freeze = 1,
  Deviation = 2,
  Invalid = 3,
  ReadError = 4,  // read() 直接返回 ERROR，模拟关节反馈掉线/驱动失联
};

constexpr size_t kMaxTestJoints = 8;

void set_feedback_mode(FeedbackMode mode);
FeedbackMode feedback_mode();
void set_following_deviation(double deviation);
double following_deviation();

/// 在发布的速度反馈上叠加固定偏置。用于构造“目标已被接收、但在接管时刻
/// 实际速度不再满足静止条件”的场景；位置反馈保持不变。
void set_velocity_bias(double bias);
double velocity_bias();

/// 硬件 read() 把实际发布的反馈（叠加故障后）记录到共享状态，
/// 供测试断言“停止期间反馈确实非零/确实偏离”，而不是从命令推测。
void publish_simulated_state(
  size_t joint, double position, double velocity);
double simulated_position(size_t joint);
double simulated_velocity(size_t joint);

/// 六维力传感器的“硬件原始读数”（Fx,Fy,Fz,Tx,Ty,Tz），由测试进程设置。
/// 仿真传感器 read() 会扣除 URDF <param name="ft_bias"> 后再写入 state 接口，
/// 用来验证“固定零偏只在硬件层扣一次、重力补偿只在控制器扣一次”。
void set_ft_raw(const std::array<double, 6> & raw);
double ft_raw(size_t component);

/// 冻结 FT 帧序列：六维数值保持不变（仍有限），但 sequence 不再递增、
/// age 持续增长。用于验证控制器能识别“有限旧值”而不是靠数值变化猜测。
void set_ft_frozen(bool frozen);
bool ft_frozen();
}  // namespace jtac_test_hardware

#endif  // MOON_JTAC_CONTROLLER__TEST__JTAC_TEST_HARDWARE_STATE_HPP_
