// 시험 장면: 물체의 겉면이 지나는 칸을 막힌 칸으로 적은 costmap(실물 local costmap과 같은 칸 크기)
#ifndef SCENE_HPP_
#define SCENE_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

#include "pode_touch_guard/touch.hpp"

namespace scene
{
using pode_touch_guard::Grid;
using pode_touch_guard::Point;
using pode_touch_guard::Pose;

constexpr double kRes = 0.0125;
constexpr int kSide = 160;

// nav2_params.yaml local_costmap의 발자국
inline std::vector<Point> body()
{
  return {{0.040, 0.021}, {0.036, 0.031}, {0.029, 0.056}, {-0.029, 0.056}, {-0.049, 0.049},
    {-0.071, 0.042}, {-0.076, 0.037}, {-0.076, -0.037}, {-0.071, -0.042}, {-0.049, -0.049},
    {-0.029, -0.056}, {0.029, -0.056}, {0.036, -0.031}, {0.040, -0.021}};
}

struct Box {double x0, y0, x1, y1;};

// 로봇 틀에 그린 물체를 yaw만큼 돌린 odom 틀의 칸으로. shift는 칸 경계의 자리를 바꾼다
struct Map
{
  explicit Map(double yaw = 0.0, double shift = 0.0)
  : yaw(yaw), origin(-1.0 + shift), cost(kSide * kSide, 0) {}

  Pose at(double x, double y, double turn = 0.0) const
  {
    return {std::cos(yaw) * x - std::sin(yaw) * y, std::sin(yaw) * x + std::cos(yaw) * y,
      yaw + turn};
  }

  void add(const Box & b)
  {
    const auto put = [&](double x, double y) {
        const Pose p = at(x, y);
        const int i = static_cast<int>(std::floor((p.x - origin) / kRes));
        const int j = static_cast<int>(std::floor((p.y - origin) / kRes));
        if (i >= 0 && j >= 0 && i < kSide && j < kSide) {
          cost[j * kSide + i] = 254;
        }
      };
    for (double x = b.x0; x <= b.x1 + 1e-9; x += 0.002) {
      put(x, b.y0);
      put(x, b.y1);
    }
    for (double y = b.y0; y <= b.y1 + 1e-9; y += 0.002) {
      put(b.x0, y);
      put(b.x1, y);
    }
  }

  Grid grid() const {return {kRes, origin, origin, kSide, kSide, cost.data()};}

  // 처음 자리에서 (dx, dy, turn)까지 고르게 나눈 자리들
  std::vector<Pose> to(double dx, double dy, double turn = 0.0) const
  {
    std::vector<Pose> out;
    for (int i = 1; i <= 40; ++i) {
      out.push_back(at(dx * i / 40, dy * i / 40, turn * i / 40));
    }
    return out;
  }

  double yaw, origin;
  std::vector<unsigned char> cost;
};
}  // namespace scene

#endif  // SCENE_HPP_
