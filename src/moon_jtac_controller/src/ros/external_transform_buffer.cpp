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

#include "moon_jtac_controller/external_transform_buffer.hpp"

#include <cmath>

namespace moon_jtac_controller
{
void ExternalTransformBuffer::update(
  const Eigen::Isometry3d & transform, TimePoint received)
{
  if (!transform.matrix().allFinite() || !std::isfinite(transform.matrix().norm()))
  {
    // 无效消息不能覆盖上一份有效样本；若发布器持续发送无效值，
    // read() 会因超时判定断流，而不是继续使用坏数据。
    return;
  }
  Sample sample;
  sample.transform = transform;
  sample.received = received;
  sample.valid = true;
  buffer_.writeFromNonRT(sample);
}

bool ExternalTransformBuffer::snapshot(
  TimePoint now, Eigen::Isometry3d & transform, double & age_s)
{
  const Sample * sample = buffer_.readFromRT();
  if (
    sample == nullptr || !sample->valid ||
    !sample->transform.matrix().allFinite())
  {
    return false;
  }
  // steady_clock 是单调时钟；接收时刻在未来只可能来自异常调用，年龄按 0。
  age_s = now >= sample->received ?
    std::chrono::duration<double>(now - sample->received).count() : 0.0;
  transform = sample->transform;
  return true;
}

bool ExternalTransformBuffer::read(
  TimePoint now, double timeout_s, Eigen::Isometry3d & transform)
{
  if (!std::isfinite(timeout_s) || timeout_s <= 0.0)
  {
    return false;
  }
  double age_s = 0.0;
  if (!snapshot(now, transform, age_s))
  {
    return false;
  }
  return age_s <= timeout_s;
}

void ExternalTransformBuffer::reset()
{
  buffer_.writeFromNonRT(Sample{});
}

}  // namespace moon_jtac_controller
