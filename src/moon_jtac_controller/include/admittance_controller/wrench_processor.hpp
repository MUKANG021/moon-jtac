// Copyright (c) 2025 ros2_control Development Team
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

#ifndef ADMITTANCE_CONTROLLER__WRENCH_PROCESSOR_HPP_
#define ADMITTANCE_CONTROLLER__WRENCH_PROCESSOR_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace admittance_controller
{
using Wrench6d = Eigen::Matrix<double, 6, 1>;

/// 重力补偿与滤波参数。由 AdmittanceRule 从 ROS 参数转换后传入。
struct WrenchProcessorParameters
{
  /// 工具重量在 world 系 z 方向的补偿项（已含符号，沿用现有标定约定）。
  Eigen::Vector3d end_effector_weight = Eigen::Vector3d::Zero();
  /// 质心在 CoG 系中的位置，用于重力的力矩补偿。
  Eigen::Vector3d cog_pos = Eigen::Vector3d::Zero();
  /// 指数平滑系数 α：0 表示不更新，1 表示完全跟随新值。
  double filter_coefficient = 0.0;
};

/// 跨周期状态：只保存上一周期 world 系、已重力补偿、已滤波的六维力。
struct WrenchProcessorMemory
{
  Wrench6d world_filtered = Wrench6d::Zero();
};

/// 本周期输出：重力补偿后、滤波前/后的六维力（world 系与 base 系各一组）。
struct WrenchProcessorOutput
{
  Wrench6d world_raw = Wrench6d::Zero();
  Wrench6d world_filtered = Wrench6d::Zero();
  Wrench6d base_raw = Wrench6d::Zero();
  Wrench6d base_filtered = Wrench6d::Zero();
};

/// 力数据处理：传感器系 -> world 系 -> base 系，重力补偿与指数平滑。
/// 不订阅传感器、不读取硬件接口，也不决定停止或轨迹接管。
///
/// 提交约定（有效测量的滤波独立提交）：
/// - process() 在局部候选 WrenchProcessorOutput 中计算重力补偿与滤波结果；
/// - 先检查测量值、三个旋转矩阵和滤波参数是否全部有限；
/// - 再检查 world/base 两组的滤波前、滤波后四组六维输出是否全部有限；
/// - 全部通过后才把候选赋给正式 output_ 并提交 memory_.world_filtered；
/// - 任一检查失败返回 false，正式 output_ 与 memory_ 都保持上一次成功值；
/// - 调用方必须在测量、变换检查通过后才调用本函数；
/// - 滤波提交独立于积分提交：本函数成功后，即使随后导纳核心失败，滤波记忆也保持推进。
class WrenchProcessor
{
public:
  void set_parameters(const WrenchProcessorParameters & parameters) { parameters_ = parameters; }

  const WrenchProcessorParameters & parameters() const { return parameters_; }

  /// 清空滤波记忆与输出（仅生命周期重置时调用）。
  void reset()
  {
    memory_.world_filtered.setZero();
    output_ = WrenchProcessorOutput();
  }

  /// 处理一个周期的原始六维力（顺序 Fx,Fy,Fz,Tx,Ty,Tz，传感器系）。
  /// rot_world_sensor：传感器系 -> world 系的旋转。
  /// rot_world_cog：CoG 系 -> world 系的旋转。
  /// rot_world_base：base -> world 的旋转（base 在 world 中的姿态）；
  /// 函数内部转置后用于 world -> base。
  /// 力矩参考点沿用当前 CoG 坐标系原点，本轮不增加 TCP 力矩平移。
  /// \return true 表示输入检查、输出有限性检查与提交都完成；
  ///         false 表示本周期被拒绝，正式 memory_ 与 output_ 均未改变。
  bool process(
    const Wrench6d & measured_wrench, const Eigen::Matrix3d & rot_world_sensor,
    const Eigen::Matrix3d & rot_world_cog, const Eigen::Matrix3d & rot_world_base);

  const WrenchProcessorMemory & memory() const { return memory_; }
  const WrenchProcessorOutput & output() const { return output_; }

  /// base 系、滤波后、已做重力补偿的六维力（供导纳计算）。
  const Wrench6d & wrench_base() const { return output_.base_filtered; }
  /// base 系、滤波前、已做重力补偿的六维力（供诊断）。
  const Wrench6d & wrench_base_raw() const { return output_.base_raw; }
  /// world 系、滤波后、已做重力补偿的六维力。
  const Wrench6d & wrench_world() const { return output_.world_filtered; }
  /// world 系、滤波前、已做重力补偿的六维力。
  const Wrench6d & wrench_world_raw() const { return output_.world_raw; }

private:
  WrenchProcessorParameters parameters_;
  WrenchProcessorMemory memory_;
  WrenchProcessorOutput output_;
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__WRENCH_PROCESSOR_HPP_
