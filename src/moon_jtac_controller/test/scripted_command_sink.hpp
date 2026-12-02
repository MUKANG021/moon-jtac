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

#ifndef MOON_JTAC_CONTROLLER__TEST__SCRIPTED_COMMAND_SINK_HPP_
#define MOON_JTAC_CONTROLLER__TEST__SCRIPTED_COMMAND_SINK_HPP_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "moon_jtac_controller/command_sink.hpp"

namespace jtac_test
{
/// 测试专用预分配命令出口：按调用次数返回脚本结果，并记录每次实际调用。
/// 成功的调用可以交给真实 ROS 出口执行，保证命令接口与状态提交仍按生产
/// 路径发生；拒绝/部分/未知结果只在本测试出口产生。
struct ScriptedSinkCall
{
  size_t joint_count = 0;
  std::array<double, 8> positions{};
  moon_jtac_controller::WriteOutcome scripted =
    moon_jtac_controller::WriteOutcome::Rejected;
  moon_jtac_controller::WriteResult result;
};

class ScriptedCommandSink final : public moon_jtac_controller::CommandSink
{
public:
  static constexpr size_t kCapacity = 8;

  void set_fallback(moon_jtac_controller::CommandSink & fallback) noexcept
  {
    fallback_ = &fallback;
  }

  void clear() noexcept
  {
    outcome_count_ = 0;
    call_count_ = 0;
  }

  /// 脚本按调用顺序消费；超出脚本的调用默认 Rejected。
  void set_outcomes(
    const moon_jtac_controller::WriteOutcome * outcomes,
    size_t count) noexcept
  {
    outcome_count_ = std::min(count, kCapacity);
    for (size_t i = 0; i < outcome_count_; ++i)
    {
      outcomes_[i] = outcomes[i];
    }
  }

  moon_jtac_controller::WriteResult write(
    const admittance_controller::JointCommandView & command) noexcept override
  {
    const size_t call_index = call_count_;
    const auto scripted = call_index < outcome_count_ ?
      outcomes_[call_index] : moon_jtac_controller::WriteOutcome::Rejected;

    moon_jtac_controller::WriteResult result;
    if (scripted == moon_jtac_controller::WriteOutcome::Accepted &&
      fallback_ != nullptr)
    {
      result = fallback_->write(command);
    }
    else
    {
      result.outcome = scripted;
      result.reason = moon_jtac_controller::WriteResult{}.reason;
    }

    if (call_index < kCapacity)
    {
      auto & call = calls_[call_index];
      call.joint_count = std::min<size_t>(command.position.size, call.positions.size());
      if (command.position.data != nullptr && call.joint_count != 0)
      {
        std::copy_n(
          command.position.data, call.joint_count, call.positions.begin());
      }
      call.scripted = scripted;
      call.result = result;
    }
    ++call_count_;
    return result;
  }

  size_t call_count() const noexcept { return call_count_; }

  const ScriptedSinkCall & call(size_t index) const noexcept
  {
    return calls_[index];
  }

private:
  moon_jtac_controller::CommandSink * fallback_ = nullptr;
  std::array<moon_jtac_controller::WriteOutcome, kCapacity> outcomes_{};
  size_t outcome_count_ = 0;
  std::array<ScriptedSinkCall, kCapacity> calls_{};
  size_t call_count_ = 0;
};

}  // namespace jtac_test

#endif  // MOON_JTAC_CONTROLLER__TEST__SCRIPTED_COMMAND_SINK_HPP_
