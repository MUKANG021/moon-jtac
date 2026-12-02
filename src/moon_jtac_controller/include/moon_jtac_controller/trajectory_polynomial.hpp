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

#ifndef MOON_JTAC_CONTROLLER__TRAJECTORY_POLYNOMIAL_HPP_
#define MOON_JTAC_CONTROLLER__TRAJECTORY_POLYNOMIAL_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace moon_jtac_controller
{
/// 段插补类型由原始输入字段决定，不由补齐后的数组长度推断。
enum class InterpolationType
{
  Cubic = 0,   // 位置 + 速度
  Quintic = 1, // 位置 + 速度 + 加速度
};

/// 段内秒数 u = t - segment_start 下的多项式系数：
/// q(u) = c0 + c1*u + c2*u^2 + c3*u^3 + c4*u^4 + c5*u^5
/// 三次段 c4 = c5 = 0。
using PolynomialCoefficients = std::array<double, 6>;

/// 与 ros2_controllers 2.54.1 joint_trajectory_controller 的插补公式一致，
/// 这里重新实现求值与系数构造，不引入 JTC 控制器对象或生命周期。
/// 本机安装版本：ros-humble-joint-trajectory-controller 2.54.1-1jammy；
/// 上游来源：ros-controls/ros2_controllers tag 2.54.1，
/// joint_trajectory_controller/src/trajectory.cpp（Apache-2.0）。
inline void evaluate_polynomial(
  const PolynomialCoefficients & coefficients, double u, double & position,
  double & velocity, double & acceleration)
{
  position =
    coefficients[0] + u * (coefficients[1] + u * (coefficients[2] +
      u * (coefficients[3] + u * (coefficients[4] + u * coefficients[5]))));
  velocity =
    coefficients[1] + u * (2.0 * coefficients[2] +
      u * (3.0 * coefficients[3] + u * (4.0 * coefficients[4] + u * 5.0 * coefficients[5])));
  acceleration =
    2.0 * coefficients[2] + u * (6.0 * coefficients[3] +
      u * (12.0 * coefficients[4] + u * 20.0 * coefficients[5]));
}

inline bool coefficients_finite(const PolynomialCoefficients & coefficients)
{
  for (const double coefficient : coefficients)
  {
    if (!std::isfinite(coefficient))
    {
      return false;
    }
  }
  return true;
}

/// 多项式（升幂系数、显式次数）在 u 处的值。
inline double evaluate_polynomial_value(
  const PolynomialCoefficients & coefficients, int degree, double u)
{
  double value = 0.0;
  for (int power = degree; power >= 0; --power)
  {
    value = value * u + coefficients[static_cast<size_t>(power)];
  }
  return value;
}

/// 求导并返回导数次数；系数写入 derivative。
inline int derivative_coefficients(
  const PolynomialCoefficients & coefficients, int degree,
  PolynomialCoefficients & derivative)
{
  derivative.fill(0.0);
  for (int power = 0; power < degree; ++power)
  {
    derivative[static_cast<size_t>(power)] =
      coefficients[static_cast<size_t>(power + 1)] * static_cast<double>(power + 1);
  }
  int derivative_degree = degree - 1;
  while (derivative_degree > 0 && derivative[static_cast<size_t>(derivative_degree)] == 0.0)
  {
    --derivative_degree;
  }
  return derivative_degree;
}

/**
 * @brief 找出多项式在 [lower, upper] 内的全部简单实根。
 *
 * 通过递归求导根的临界点把区间分成单调段，再在单调段内用二分求根。
 * 返回 false 表示数值求值非有限、递归或二分未收敛，调用方必须拒绝目标。
 * 只返回简单根；极值只可能出现在简单根或端点，切触根不改变单调性。
 */
inline bool find_real_roots(
  const PolynomialCoefficients & coefficients, int degree, double lower, double upper,
  std::vector<double> & roots)
{
  roots.clear();
  while (degree > 0 && coefficients[static_cast<size_t>(degree)] == 0.0)
  {
    --degree;
  }
  if (degree <= 0 || !(upper > lower) || !std::isfinite(lower) || !std::isfinite(upper))
  {
    return degree <= 0 || upper > lower;
  }
  if (!coefficients_finite(coefficients))
  {
    return false;
  }

  if (degree == 1)
  {
    const double root = -coefficients[0] / coefficients[1];
    if (!std::isfinite(root))
    {
      return false;
    }
    if (root >= lower - 1e-12 && root <= upper + 1e-12)
    {
      roots.push_back(std::clamp(root, lower, upper));
    }
    return true;
  }

  PolynomialCoefficients derivative;
  const int derivative_degree = derivative_coefficients(coefficients, degree, derivative);
  std::vector<double> critical_points;
  if (derivative_degree > 0)
  {
    if (!find_real_roots(derivative, derivative_degree, lower, upper, critical_points))
    {
      return false;
    }
  }
  std::sort(critical_points.begin(), critical_points.end());

  std::vector<double> boundaries;
  boundaries.push_back(lower);
  for (const double point : critical_points)
  {
    if (point > boundaries.back() + 1e-12 && point < upper - 1e-12)
    {
      boundaries.push_back(point);
    }
  }
  boundaries.push_back(upper);

  const auto value = [&coefficients, degree](double u) {
      return evaluate_polynomial_value(coefficients, degree, u);
    };
  const double tolerance = 1e-12 * std::max(1.0, upper - lower);
  for (size_t interval = 0; interval + 1 < boundaries.size(); ++interval)
  {
    double a = boundaries[interval];
    double b = boundaries[interval + 1];
    double fa = value(a);
    double fb = value(b);
    if (!std::isfinite(fa) || !std::isfinite(fb))
    {
      return false;
    }
    if (fa == 0.0)
    {
      roots.push_back(a);
    }
    if (fb == 0.0)
    {
      roots.push_back(b);
    }
    if ((fa > 0.0 && fb > 0.0) || (fa < 0.0 && fb < 0.0))
    {
      continue;
    }
    if (fa == 0.0 || fb == 0.0)
    {
      continue;
    }
    for (int iteration = 0; iteration < 200; ++iteration)
    {
      const double mid = 0.5 * (a + b);
      const double fm = value(mid);
      if (!std::isfinite(fm))
      {
        return false;
      }
      if ((fa > 0.0 && fm > 0.0) || (fa < 0.0 && fm < 0.0))
      {
        a = mid;
        fa = fm;
      }
      else
      {
        b = mid;
        fb = fm;
      }
      if (b - a <= tolerance)
      {
        roots.push_back(0.5 * (a + b));
        break;
      }
      if (iteration == 199)
      {
        return false;
      }
    }
  }

  std::sort(roots.begin(), roots.end());
  roots.erase(
    std::unique(
      roots.begin(), roots.end(),
      [tolerance](double lhs, double rhs) { return std::abs(lhs - rhs) <= tolerance; }),
    roots.end());
  return true;
}

}  // namespace moon_jtac_controller

#endif  // MOON_JTAC_CONTROLLER__TRAJECTORY_POLYNOMIAL_HPP_
