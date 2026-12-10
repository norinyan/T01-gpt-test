// 贝塞尔曲线辅助（算法内部使用，不对外暴露）：平面向量和 de Casteljau 求值。
#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace global_planning::detail
{

struct V
{
  double x{}, y{};
  V operator+(V a) const {return {x + a.x, y + a.y};}
  V operator-(V a) const {return {x - a.x, y - a.y};}
  V operator*(double t) const {return {x * t, y * t};}
};
inline double norm(V a) {return std::hypot(a.x, a.y);}
inline double cross(V a, V b) {return a.x * b.y - a.y * b.x;}

// N 个控制点的贝塞尔曲线在 t 处的值
template<std::size_t N> V bezier(std::array<V, N> p, double t)
{
  for (std::size_t n = N - 1; n; --n) {
    for (std::size_t i = 0; i < n; ++i) {p[i] = p[i] * (1 - t) + p[i + 1] * t;}
  }
  return p[0];
}

}  // namespace global_planning::detail
