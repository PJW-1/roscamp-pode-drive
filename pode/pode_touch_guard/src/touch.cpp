#include "pode_touch_guard/touch.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace pode_touch_guard
{

namespace
{
constexpr unsigned char kLethal = 254;
constexpr double kNear = 0.25;  // 면을 찾을 때 보는 둘레 (m)
constexpr double kBand = 1.0;  // 면을 맞출 때 선에서 이만큼(칸) 안의 칸을 쓴다
constexpr double kGap = 3.0;  // 면을 맞출 때 이보다 떨어진 칸(칸 수)은 다른 물체다
constexpr double kShort = 5.0;  // 이보다 짧은 줄(칸 수)은 면으로 보지 않는다
constexpr double kEnd = 1.5;  // 면의 끝에서 이만큼(칸) 안까지 그 면이다(모서리의 칸)
constexpr double kDeep = 1.0;  // 처음부터 이보다 깊이(칸 수) 들어와 있으면 붙어 선 것이 아니다

double cross(const Point & o, const Point & a, const Point & b)
{
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

std::vector<Point> hullOf(std::vector<Point> p)
{
  if (p.size() < 3) {
    return {};
  }
  std::sort(
    p.begin(), p.end(), [](const Point & a, const Point & b) {
      return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
  std::vector<Point> h(2 * p.size());
  std::size_t k = 0;
  for (std::size_t i = 0; i < p.size(); ++i) {
    while (k >= 2 && cross(h[k - 2], h[k - 1], p[i]) <= 0.0) {--k;}
    h[k++] = p[i];
  }
  for (std::size_t i = p.size() - 1, low = k + 1; i > 0; --i) {
    while (k >= low && cross(h[k - 2], h[k - 1], p[i - 1]) <= 0.0) {--k;}
    h[k++] = p[i - 1];
  }
  h.resize(k > 1 ? k - 1 : k);
  return h;
}

template<typename F>
void lethalAround(const Grid & g, double x, double y, double r, const F & f)
{
  const int i0 = std::max(0, static_cast<int>(std::floor((x - r - g.ox) / g.res)));
  const int j0 = std::max(0, static_cast<int>(std::floor((y - r - g.oy) / g.res)));
  const int i1 = std::min(g.width - 1, static_cast<int>(std::floor((x + r - g.ox) / g.res)));
  const int j1 = std::min(g.height - 1, static_cast<int>(std::floor((y + r - g.oy) / g.res)));
  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) {
      if (g.cost[static_cast<std::size_t>(j) * g.width + i] >= kLethal) {
        f(Point{g.ox + (i + 0.5) * g.res, g.oy + (j + 0.5) * g.res});
      }
    }
  }
}
}  // namespace

// ---- 한 자리에 놓은 몸 ----
struct Touch::Body
{
  Body(const Touch & t, const Pose & at)
  : t(t), at(at), c(std::cos(at.yaw)), s(std::sin(at.yaw))
  {
    lo_x = lo_y = 1e9;
    hi_x = hi_y = -1e9;
    for (const auto & p : t.hull_) {
      const double x = at.x + c * p.x - s * p.y, y = at.y + s * p.x + c * p.y;
      lo_x = std::min(lo_x, x);
      hi_x = std::max(hi_x, x);
      lo_y = std::min(lo_y, y);
      hi_y = std::max(hi_y, y);
    }
  }

  // 점에서 몸까지(안이면 음수)
  double inside(const Point & p) const
  {
    const double dx = p.x - at.x, dy = p.y - at.y;
    const double x = c * dx + s * dy, y = -s * dx + c * dy;
    double most = -1e9;
    for (const auto & e : t.hull_edges_) {
      most = std::max(most, e.nx * x + e.ny * y - e.c);
    }
    return most;
  }

  // 칸(네모)이 몸과 겹치는가
  bool over(const Point & p, double res) const
  {
    const double h = 0.5 * res;
    if (p.x + h <= lo_x || p.x - h >= hi_x || p.y + h <= lo_y || p.y - h >= hi_y) {
      return false;
    }
    const double dx = p.x - at.x, dy = p.y - at.y;
    const double x = c * dx + s * dy, y = -s * dx + c * dy;
    for (const auto & e : t.hull_edges_) {
      const double r = h * (std::abs(c * e.nx - s * e.ny) + std::abs(s * e.nx + c * e.ny));
      if (e.nx * x + e.ny * y - e.c - r >= 0.0) {
        return false;
      }
    }
    return true;
  }

  const Touch & t;
  Pose at;
  double c, s, lo_x, lo_y, hi_x, hi_y;
};

Touch::Touch(const std::vector<Point> & footprint, double noise)
: hull_(hullOf(footprint)), noise_(noise)
{
  if (hull_.size() < 3) {
    throw std::runtime_error("the footprint must be a polygon");
  }
  for (std::size_t i = 0; i < hull_.size(); ++i) {
    const Point & a = hull_[i], & b = hull_[(i + 1) % hull_.size()];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const double nx = (b.y - a.y) / len, ny = -(b.x - a.x) / len;
    hull_edges_.push_back({nx, ny, nx * a.x + ny * a.y, 0.0, 0.0, 0.0});
    reach_ = std::max(reach_, std::hypot(a.x, a.y));
  }
}

void Touch::reset()
{
  started_ = false;
  faces_.clear();
  loose_.clear();
}

double Touch::depthOf(double nx, double ny, double c, const Pose & at) const
{
  const double co = std::cos(at.yaw), si = std::sin(at.yaw);
  double most = -1e9;
  for (const auto & p : hull_) {
    most = std::max(most, nx * (at.x + co * p.x - si * p.y) + ny * (at.y + si * p.x + co * p.y));
  }
  return most - c;
}

// 칸의 가까운 모서리가 면에서 로봇 쪽으로 잡음보다 멀리 나와 있지 않으면 그 면의 칸이다. 면 뒤의 칸도 그렇다
// (몸이 면보다 깊이 들어가지 않는 것은 깊이로 따로 본다). 면의 끝을 넘어선 칸은 같은 선 위에 있어도 다른 물체다
bool Touch::ofFace(const Face & f, const Point & p, double res) const
{
  const double along = -f.ny * p.x + f.nx * p.y;
  if (along < f.lo - kEnd * res || along > f.hi + kEnd * res) {
    return false;
  }
  const double half = 0.5 * res * (std::abs(f.nx) + std::abs(f.ny));
  return f.nx * p.x + f.ny * p.y - f.c + half >= -noise_;
}

// 가면서 새로 보이는 만큼 면의 끝을 늘린다: 같은 선 위에서 kGap 넘게 비지 않고 이어진 칸까지만
void Touch::follow(const Grid & grid, const Pose & now)
{
  for (auto & f : faces_) {
    std::vector<double> on;
    lethalAround(
      grid, now.x, now.y, kNear, [&](const Point & p) {
        if (std::abs(f.nx * p.x + f.ny * p.y - f.c) <= kBand * grid.res) {
          on.push_back(-f.ny * p.x + f.nx * p.y);
        }
      });
    std::sort(on.begin(), on.end());
    for (const double a : on) {
      if (a > f.hi && a - f.hi <= kGap * grid.res) {f.hi = a;}
    }
    for (auto a = on.rbegin(); a != on.rend(); ++a) {
      if (*a < f.lo && f.lo - *a <= kGap * grid.res) {f.lo = *a;}
    }
  }
}

// ---- 처음 자리: 겹쳐 보이는 것을 곧은 면과 낱칸으로 적는다 ----

bool Touch::findFace(
  const std::vector<Point> & seeds, const std::vector<Point> & near, double res, const Pose & now,
  Face & out) const
{
  // 겹친 칸을 지나는 선 가운데 둘레의 칸이 가장 많이 놓이는 것
  double nx = 1.0, ny = 0.0, c = 0.0;
  Point seed{};
  int best = 0;
  for (int deg = 0; deg < 180; deg += 2) {
    const double x = std::cos(deg * M_PI / 180.0), y = std::sin(deg * M_PI / 180.0);
    for (const auto & p : seeds) {
      const double d = x * p.x + y * p.y;
      const int n = static_cast<int>(std::count_if(
          near.begin(), near.end(), [&](const Point & q) {
            return std::abs(x * q.x + y * q.y - d) <= 0.8 * res;
          }));
      if (n > best) {
        best = n;
        nx = x;
        ny = y;
        c = d;
        seed = p;
      }
    }
  }
  double length = 0.0;
  Point first{}, last{};
  for (int round = 0; round < 3; ++round) {
    // 겹친 칸에서 이어진 줄만 남긴다: 같은 선 위의 떨어진 물체는 넣지 않는다
    std::vector<std::pair<double, Point>> on;
    for (const auto & q : near) {
      if (std::abs(nx * q.x + ny * q.y - c) <= kBand * res) {
        on.push_back({-ny * (q.x - seed.x) + nx * (q.y - seed.y), q});
      }
    }
    std::sort(on.begin(), on.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
    std::size_t mid = 0;
    for (std::size_t i = 1; i < on.size(); ++i) {
      mid = std::abs(on[i].first) < std::abs(on[mid].first) ? i : mid;
    }
    std::size_t a = mid, b = mid;
    while (a > 0 && on[a].first - on[a - 1].first <= kGap * res) {--a;}
    while (b + 1 < on.size() && on[b + 1].first - on[b].first <= kGap * res) {++b;}
    if (on.empty() || b - a + 1 < static_cast<std::size_t>(kShort)) {
      return false;
    }
    length = on[b].first - on[a].first;
    first = on[a].second;
    last = on[b].second;
    double mx = 0.0, my = 0.0, xx = 0.0, xy = 0.0, yy = 0.0;
    const double n = static_cast<double>(b - a + 1);
    for (std::size_t i = a; i <= b; ++i) {
      mx += on[i].second.x / n;
      my += on[i].second.y / n;
    }
    for (std::size_t i = a; i <= b; ++i) {
      const double dx = on[i].second.x - mx, dy = on[i].second.y - my;
      xx += dx * dx;
      xy += dx * dy;
      yy += dy * dy;
    }
    const double along = 0.5 * std::atan2(2.0 * xy, xx - yy);
    nx = -std::sin(along);
    ny = std::cos(along);
    c = nx * mx + ny * my;
  }
  if (length < (kShort - 1.0) * res) {
    return false;
  }
  if (nx * now.x + ny * now.y > c) {
    nx = -nx;
    ny = -ny;
    c = -c;
  }
  const double p = -ny * first.x + nx * first.y, q = -ny * last.x + nx * last.y;
  out = {nx, ny, c, depthOf(nx, ny, c, now), std::min(p, q), std::max(p, q)};
  return out.depth <= kDeep * res;
}

void Touch::begin(const Grid & grid, const Pose & now)
{
  reset();
  started_ = true;
  const Body body(*this, now);
  std::vector<Point> near, seeds;
  lethalAround(
    grid, now.x, now.y, kNear, [&](const Point & p) {
      near.push_back(p);
      if (body.over(p, grid.res)) {
        seeds.push_back(p);
      }
    });
  Face face;
  while (!seeds.empty() && faces_.size() < 4 && findFace(seeds, near, grid.res, now, face)) {
    const std::size_t before = seeds.size();
    seeds.erase(
      std::remove_if(
        seeds.begin(), seeds.end(), [&](const Point & p) {return ofFace(face, p, grid.res);}),
      seeds.end());
    if (seeds.size() == before) {
      break;
    }
    faces_.push_back(face);
  }
  for (const auto & p : seeds) {
    loose_.push_back({p.x, p.y, body.inside(p)});
  }
}

// ---- 한 자리 ----

std::string Touch::look(const Grid & grid, const Pose & at) const
{
  char why[160];
  for (const auto & f : faces_) {
    const double more = depthOf(f.nx, f.ny, f.c, at) - f.depth;
    if (more > kSlack) {
      std::snprintf(
        why, sizeof(why), "gets %.1f mm closer to something it already touches", 1000.0 * more);
      return why;
    }
  }
  const Body body(*this, at);
  if (body.lo_x < grid.ox || body.lo_y < grid.oy || body.hi_x > grid.ox + grid.width * grid.res ||
    body.hi_y > grid.oy + grid.height * grid.res)
  {
    return "leaves the costmap";
  }
  std::string out;
  lethalAround(
    grid, at.x, at.y, reach_ + grid.res, [&](const Point & p) {
      if (!out.empty() || !body.over(p, grid.res)) {
        return;
      }
      for (const auto & f : faces_) {
        if (ofFace(f, p, grid.res)) {
          return;  // 처음부터 닿아 보이던 면의 칸(위에서 깊이를 보았다)
        }
      }
      for (const auto & l : loose_) {
        if (std::hypot(l.x - p.x, l.y - p.y) < 0.5 * grid.res) {
          const double more = l.inside - body.inside(p);
          if (more > kSlack) {
            std::snprintf(
              why, sizeof(why), "gets %.1f mm closer to a cell it already touches", 1000.0 * more);
            out = why;
          }
          return;
        }
      }
      std::snprintf(why, sizeof(why), "would touch something new at (%.3f, %.3f)", p.x, p.y);
      out = why;
    });
  return out;
}

std::string Touch::check(const Grid & grid, const Pose & now, const std::vector<Pose> & ahead)
{
  if (!started_) {
    begin(grid, now);
  }
  follow(grid, now);
  std::string why = look(grid, now);
  for (std::size_t i = 0; why.empty() && i < ahead.size(); ++i) {
    why = look(grid, ahead[i]);
  }
  return why;
}

}  // namespace pode_touch_guard
