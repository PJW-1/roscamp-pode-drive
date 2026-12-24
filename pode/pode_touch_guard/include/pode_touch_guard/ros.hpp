// 두 플러그인이 함께 쓰는 것: ROS 값을 touch.hpp의 값으로, 속도로 앞을 내다보기
#ifndef PODE_TOUCH_GUARD__ROS_HPP_
#define PODE_TOUCH_GUARD__ROS_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "pode_touch_guard/touch.hpp"

namespace pode_touch_guard
{

inline std::vector<Point> bodyOf(const std::vector<geometry_msgs::msg::Point> & footprint)
{
  std::vector<Point> out;
  for (const auto & p : footprint) {
    out.push_back({p.x, p.y});
  }
  return out;
}

inline Pose poseOf(const geometry_msgs::msg::Pose & p)
{
  const auto & q = p.orientation;
  return {p.position.x, p.position.y,
    std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
}

// 부르는 쪽이 costmap의 잠금을 쥔다
inline Grid gridOf(const nav2_costmap_2d::Costmap2D & m)
{
  return {m.getResolution(), m.getOriginX(), m.getOriginY(), static_cast<int>(m.getSizeInCellsX()),
    static_cast<int>(m.getSizeInCellsY()), m.getCharMap()};
}

// 속도 (v, w)로 look_s 동안, 길로는 most_m까지 지날 자리들. 몸의 어느 점도 한 걸음에 4 mm 넘게 옮기지 않는다
inline std::vector<Pose> rollOut(const Pose & now, double v, double w, double look_s, double most_m)
{
  const double t = v != 0.0 ? std::min(look_s, most_m / std::abs(v)) : look_s;
  const int n = static_cast<int>(std::ceil(t * (std::abs(v) + 0.09 * std::abs(w)) / 0.004));
  std::vector<Pose> out;
  Pose p = now;
  for (int i = 0; i < n; ++i) {
    const double dt = t / n, mid = p.yaw + 0.5 * w * dt;
    p = {p.x + v * dt * std::cos(mid), p.y + v * dt * std::sin(mid), p.yaw + w * dt};
    out.push_back(p);
  }
  return out;
}

}  // namespace pode_touch_guard

#endif  // PODE_TOUCH_GUARD__ROS_HPP_
