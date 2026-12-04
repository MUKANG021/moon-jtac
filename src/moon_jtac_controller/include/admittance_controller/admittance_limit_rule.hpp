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

#ifndef ADMITTANCE_CONTROLLER__ADMITTANCE_LIMIT_RULE_HPP_
#define ADMITTANCE_CONTROLLER__ADMITTANCE_LIMIT_RULE_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace admittance_controller
{
/// 逐关节修正限值的统一规则错误。
enum class AdmittanceLimitRuleErrorKind : std::uint8_t
{
  None = 0,
  InvalidScalar,        // 标量非有限或为负
  ArrayLengthMismatch,  // 非空数组长度不等于关节数
  InvalidArrayValue,    // 数组项非有限或不大于零
};

struct AdmittanceLimitRuleError
{
  AdmittanceLimitRuleErrorKind kind = AdmittanceLimitRuleErrorKind::None;
  std::size_t index = 0;
  double value = 0.0;
};

/// 位置/速度/加速度逐关节修正限值的唯一规则实现。
///
/// - 空数组：回退到标量；标量必须有限且 >= 0，0 表示不施加数值限制。
/// - 非空数组：长度必须等于关节数，每项必须有限且严格大于零。
/// - 启用标志不参与合法性判断，只决定运行时是否执行该保护。
///
/// 本函数只校验、不分配内存，实时路径可每周期调用；解析结果由调用方写入
/// 自己已预分配的缓冲。配置构建器、最终配置验证器和运行模块都使用这同一
/// 份数组零值/负值语义。
inline bool validate_admittance_limit(
  const std::vector<double> & array, double scalar, std::size_t num_joints,
  AdmittanceLimitRuleError & error)
{
  error = AdmittanceLimitRuleError{};
  if (!std::isfinite(scalar) || scalar < 0.0)
  {
    error.kind = AdmittanceLimitRuleErrorKind::InvalidScalar;
    error.value = scalar;
    return false;
  }
  if (array.empty())
  {
    return true;
  }
  if (array.size() != num_joints)
  {
    error.kind = AdmittanceLimitRuleErrorKind::ArrayLengthMismatch;
    error.index = array.size();
    error.value = static_cast<double>(num_joints);
    return false;
  }
  for (std::size_t index = 0; index < array.size(); ++index)
  {
    if (!std::isfinite(array[index]) || array[index] <= 0.0)
    {
      error.kind = AdmittanceLimitRuleErrorKind::InvalidArrayValue;
      error.index = index;
      error.value = array[index];
      return false;
    }
  }
  return true;
}

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__ADMITTANCE_LIMIT_RULE_HPP_
