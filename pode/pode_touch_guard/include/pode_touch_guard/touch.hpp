// 이미 겹쳐 보이는 물체에 더 가까워지지 않는 움직임만 받는 검사(ROS 없음).
// 진열대에 붙어 선 로봇은 costmap 칸(1.25 cm)이 몸과 겹쳐 보여, Nav2의 충돌 검사는 나란히 물러나는 것도 거절한다.
#ifndef PODE_TOUCH_GUARD__TOUCH_HPP_
#define PODE_TOUCH_GUARD__TOUCH_HPP_

#include <string>
#include <vector>

namespace pode_touch_guard
{

struct Point {double x, y;};
struct Pose {double x, y, yaw;};

// costmap 한 장(칸 값은 nav2_costmap_2d와 같다: 254 이상이 막힌 칸)
struct Grid
{
  double res, ox, oy;
  int width, height;
  const unsigned char * cost;
};

class Touch
{
public:
  static constexpr double kSlack = 0.002;  // 이만큼까지는 나란히 가는 것으로 본다 (m)

  static constexpr double kNoise = 0.006;  // 면의 점이 이만큼 튀어 찍힌 칸까지는 그 면으로 본다 (m)

  explicit Touch(const std::vector<Point> & footprint, double noise = kNoise);

  // 다음 check가 처음 자리를 새로 적는다(goal이 끝날 때)
  void reset();

  // now와 ahead의 자리마다 본다. 가도 되면 빈 글, 아니면 까닭.
  // reset 뒤 첫 부름에서 몸과 겹쳐 보이는 것을 적어 두고, 그 뒤로는 그때보다 kSlack 넘게 깊어지는 자리와
  // 그때 겹치지 않았던 칸에 닿는 자리를 거절한다. 처음에 겹친 것이 없으면 겹치는 자리는 모두 거절한다
  std::string check(const Grid & grid, const Pose & now, const std::vector<Pose> & ahead);

  int faces() const {return static_cast<int>(faces_.size());}
  int loose() const {return static_cast<int>(loose_.size());}

private:
  // 곧은 면: 로봇에서 면 쪽을 보는 법선, 자리, 처음 깊이, 면을 따라 칸이 이어진 두 끝
  struct Face {double nx, ny, c, depth, lo, hi;};
  struct Loose {double x, y, inside;};  // 면으로 묶이지 않은 칸: 가운데와 처음의 몸까지 거리(안이면 음수)
  struct Body;  // 한 자리에 놓은 몸

  std::string look(const Grid & grid, const Pose & at) const;
  void begin(const Grid & grid, const Pose & now);
  bool findFace(
    const std::vector<Point> & seeds, const std::vector<Point> & near, double res, const Pose & now,
    Face & out) const;
  double depthOf(double nx, double ny, double c, const Pose & at) const;
  bool ofFace(const Face & f, const Point & p, double res) const;
  void follow(const Grid & grid, const Pose & now);

  std::vector<Point> hull_;  // 몸의 볼록 껍질(반시계)
  std::vector<Face> hull_edges_;  // 껍질 변의 바깥 법선(nx, ny)과 자리(c)
  double reach_{0.0};  // 가운데에서 가장 먼 꼭짓점
  double noise_;
  bool started_{false};
  std::vector<Face> faces_;
  std::vector<Loose> loose_;
};

}  // namespace pode_touch_guard

#endif  // PODE_TOUCH_GUARD__TOUCH_HPP_
