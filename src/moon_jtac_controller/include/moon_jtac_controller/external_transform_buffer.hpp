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

#ifndef MOON_JTAC_CONTROLLER__EXTERNAL_TRANSFORM_BUFFER_HPP_
#define MOON_JTAC_CONTROLLER__EXTERNAL_TRANSFORM_BUFFER_HPP_

#include <chrono>

#include <Eigen/Geometry>

#include "realtime_tools/realtime_buffer.hpp"

namespace moon_jtac_controller
{
/**
 * @brief 外部基座变换的非实时订阅 → 实时更新线程交接。
 *
 * 订阅回调只调用 update()，把完整、有限的变换和接收时刻写入 RealTimeBuffer；
 * 实时线程在 read() 中取一份完整副本，检查断流超时并返回。回调从不直接
 * 修改导纳规则，实时线程也不会与回调同时读写同一个 Eigen 对象。
 */
class ExternalTransformBuffer
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  /// 非实时线程调用；非有限变换被忽略，保留上一份有效样本。
  void update(const Eigen::Isometry3d & transform, TimePoint received);

  /// 实时线程调用；只有完整、有限且未超过 timeout_s 的样本才返回 true。
  bool read(TimePoint now, double timeout_s, Eigen::Isometry3d & transform);

  /// 清除已接收样本；生命周期切换时调用，RT 已停止。
  void reset();

private:
  struct Sample
  {
    Eigen::Isometry3d transform{Eigen::Isometry3d::Identity()};
    TimePoint received{};
    bool valid = false;
  };
  realtime_tools::RealtimeBuffer<Sample> buffer_;
};

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__EXTERNAL_TRANSFORM_BUFFER_HPP_
