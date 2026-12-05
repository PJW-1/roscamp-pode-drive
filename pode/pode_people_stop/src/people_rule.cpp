#include "pode_people_stop/people_rule.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

namespace pode_people_stop
{

// ---- 지도 표(static_watch.cpp에서 옮김, 입력만 원시 배열로) ----

void NearTable::build(
  int width, int height, double resolution, double origin_x, double origin_y,
  const std::vector<std::int8_t> & data, double radius, int occupied_threshold)
{
  width_ = width;
  height_ = height;
  res_ = resolution;
  ox_ = origin_x;
  oy_ = origin_y;
  if (width_ <= 0 || height_ <= 0 || res_ <= 0.0 ||
    data.size() < static_cast<std::size_t>(width_) * height_)
  {
    width_ = 0;
    near_.clear();
    return;
  }
  near_.assign(static_cast<std::size_t>(width_) * height_, 0);
  const int reach = static_cast<int>(std::ceil(radius / res_));
  const double limit = radius / res_ + 1e-9;
  std::vector<std::pair<int, int>> disk;
  for (int dj = -reach; dj <= reach; ++dj) {
    for (int di = -reach; di <= reach; ++di) {
      if (std::hypot(di, dj) <= limit) {
        disk.emplace_back(di, dj);
      }
    }
  }
  for (int j = 0; j < height_; ++j) {
    for (int i = 0; i < width_; ++i) {
      if (data[static_cast<std::size_t>(j) * width_ + i] < occupied_threshold) {
        continue;
      }
      for (const auto & [di, dj] : disk) {
        const int a = i + di, b = j + dj;
        if (a >= 0 && a < width_ && b >= 0 && b < height_) {
          near_[static_cast<std::size_t>(b) * width_ + a] = 1;
        }
      }
    }
  }
}

bool NearTable::near(double x, double y) const
{
  if (width_ <= 0) {
    return false;
  }
  const double fi = std::floor((x - ox_) / res_);
  const double fj = std::floor((y - oy_) / res_);
  if (fi < 0.0 || fj < 0.0 || fi >= width_ || fj >= height_) {
    return false;
  }
  return near_[static_cast<std::size_t>(fj) * width_ + static_cast<std::size_t>(fi)] != 0;
}

// ---- 띠 꺾은선 ----

namespace
{

double dist(const Point2 & a, const Point2 & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

// 선분 ab에 내린 점의 매개변수(자르지 않음)
double param(const Point2 & p, const Point2 & a, const Point2 & b)
{
  const double vx = b.x - a.x, vy = b.y - a.y;
  const double span = vx * vx + vy * vy;
  return span <= 1e-18 ? 0.0 : ((p.x - a.x) * vx + (p.y - a.y) * vy) / span;
}

Point2 at(const Point2 & a, const Point2 & b, double t)
{
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
}

// 띠 위 자리: 중심선까지 거리, 띠 시작부터 길이, 띠 앞뒤 밖인지
struct Place
{
  double lateral{0.0};
  double s{0.0};
  bool outside{false};
};

Place placeOn(const std::vector<Point2> & line, const std::vector<double> & cum, const Point2 & p)
{
  Place out;
  out.lateral = std::numeric_limits<double>::infinity();
  const std::size_t last = line.size() - 2;
  for (std::size_t i = 0; i + 1 < line.size(); ++i) {
    const double raw = param(p, line[i], line[i + 1]);
    const double t = std::clamp(raw, 0.0, 1.0);
    const double d = dist(at(line[i], line[i + 1], t), p);
    if (d < out.lateral) {
      out.lateral = d;
      out.s = cum[i] + t * (cum[i + 1] - cum[i]);
      // 띠 시작 뒤(몸 뒤)와 띠 끝 너머는 뺀다
      out.outside = (i == 0 && raw < 0.0) || (i == last && raw > 1.0);
    }
  }
  return out;
}

std::vector<double> lengths(const std::vector<Point2> & line)
{
  std::vector<double> cum{0.0};
  for (std::size_t i = 1; i < line.size(); ++i) {
    cum.push_back(cum.back() + dist(line[i - 1], line[i]));
  }
  return cum;
}

}  // namespace

std::vector<Point2> bandLine(
  const std::vector<Point2> & path, double x, double y, double length, double extra)
{
  std::vector<Point2> pts;
  pts.reserve(path.size());
  for (const auto & p : path) {
    if (pts.empty() || dist(pts.back(), p) > 1e-9) {
      pts.push_back(p);
    }
  }
  if (pts.empty()) {
    return {};
  }
  if (pts.size() == 1) {
    return {pts.front()};
  }
  // 경로 전체에서 로봇에 가장 가까운 구간에 내린다(같으면 앞 구간)
  const Point2 robot{x, y};
  std::size_t seg = 0;
  Point2 start = pts.front();
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    const double t = std::clamp(param(robot, pts[i], pts[i + 1]), 0.0, 1.0);
    const Point2 q = at(pts[i], pts[i + 1], t);
    const double d = dist(q, robot);
    if (d < best - 1e-12) {
      best = d;
      seg = i;
      start = q;
    }
  }
  std::vector<Point2> out{start};
  double left = length;
  Point2 cur = start;
  for (std::size_t i = seg + 1; i < pts.size() && left > 1e-12; ++i) {
    const double d = dist(cur, pts[i]);
    if (d <= 1e-9) {
      // 내린 점이 경로 점과 같으면 길이 0 구간을 만들지 않는다(그 구간은 몸 뒤 점을 띠 안으로 넣는다)
      continue;
    }
    if (d >= left) {
      out.push_back(at(cur, pts[i], left / d));
      return out;
    }
    out.push_back(pts[i]);
    left -= d;
    cur = pts[i];
  }
  // 경로 끝 너머: 마지막 구간 방향으로 extra까지(남은 길이를 넘지 않게)
  const Point2 & a = pts[pts.size() - 2];
  const Point2 & b = pts.back();
  const double span = dist(a, b);
  const double go = std::min(left, extra);
  if (span > 1e-9 && go > 1e-12) {
    out.push_back({b.x + (b.x - a.x) / span * go, b.y + (b.y - a.y) / span * go});
  }
  return out;
}

// ---- 띠 안의 지도에 없는 점 ----

BandHit findInBand(
  const std::vector<Point2> & map_points, const NearTable & table,
  const std::vector<Point2> & line, const std::vector<Circle> & peers,
  double front, double half, double cluster, int min_points)
{
  BandHit out;
  if (line.size() < 2) {
    return out;
  }
  const auto cum = lengths(line);
  std::vector<std::pair<double, Point2>> inside;
  for (const auto & p : map_points) {
    if (table.ready() && table.near(p.x, p.y)) {
      continue;
    }
    bool peer = false;
    for (const auto & c : peers) {
      if (std::hypot(p.x - c.x, p.y - c.y) <= c.r) {
        peer = true;
        break;
      }
    }
    if (peer) {
      continue;
    }
    const Place pl = placeOn(line, cum, p);
    if (pl.outside || pl.lateral > half) {
      continue;
    }
    inside.emplace_back(pl.s, p);
  }
  out.points = static_cast<int>(inside.size());
  if (inside.empty()) {
    return out;
  }
  // 경로를 따라 가까운 점부터 보아, 둘레 cluster 안에 min_points가 모이는 첫 점이 장애물이다
  std::sort(inside.begin(), inside.end(),
    [](const auto & a, const auto & b) {return a.first < b.first;});
  for (std::size_t i = 0; i < inside.size(); ++i) {
    int n = 0;
    for (const auto & q : inside) {
      if (dist(q.second, inside[i].second) <= cluster + 1e-12) {
        ++n;
      }
    }
    if (i == 0 || n >= min_points) {
      out.nearest = inside[i].second;
      out.distance = std::max(0.0, inside[i].first - front);
      out.cluster = n;
    }
    if (n >= min_points) {
      out.hit = true;
      break;
    }
  }
  return out;
}

double alongBand(const std::vector<Point2> & line, const Point2 & p, double front, double half)
{
  if (line.size() < 2) {
    return -1.0;
  }
  const Place pl = placeOn(line, lengths(line), p);
  if (pl.outside || pl.lateral > half) {
    return -1.0;
  }
  return std::max(0.0, pl.s - front);
}

BandHit findAround(
  const std::vector<Point2> & map_points, const NearTable & table, const Point2 & center,
  double radius, const std::vector<Circle> & peers, double cluster, int min_points)
{
  BandHit out;
  std::vector<std::pair<double, Point2>> inside;
  for (const auto & p : map_points) {
    const double d = dist(p, center);
    if (d > radius || (table.ready() && table.near(p.x, p.y))) {
      continue;
    }
    bool peer = false;
    for (const auto & c : peers) {
      if (std::hypot(p.x - c.x, p.y - c.y) <= c.r) {
        peer = true;
        break;
      }
    }
    if (!peer) {
      inside.emplace_back(d, p);
    }
  }
  out.points = static_cast<int>(inside.size());
  std::sort(inside.begin(), inside.end(),
    [](const auto & a, const auto & b) {return a.first < b.first;});
  for (const auto & [d, p] : inside) {
    int n = 0;
    for (const auto & q : inside) {
      if (dist(q.second, p) <= cluster + 1e-12) {
        ++n;
      }
    }
    if (n >= min_points) {
      out.hit = true;
      out.cluster = n;
      out.distance = d;
      out.nearest = p;
      break;
    }
  }
  return out;
}

BandHit findAroundAhead(
  const std::vector<Point2> & map_points, const NearTable & table, const Point2 & center,
  double radius, const std::vector<std::vector<Point2>> & lines, double half,
  const std::vector<Circle> & peers, double cluster, int min_points)
{
  std::vector<std::vector<double>> cums;
  for (const auto & line : lines) {
    cums.push_back(line.size() < 2 ? std::vector<double>() : lengths(line));
  }
  // 띠 앞쪽 · 경로 가까이의 점만 남기고 나머지는 findAround와 같다
  std::vector<Point2> ahead;
  for (const auto & p : map_points) {
    for (std::size_t i = 0; i < lines.size(); ++i) {
      if (lines[i].size() < 2) {
        continue;
      }
      const Place pl = placeOn(lines[i], cums[i], p);
      if (!pl.outside && pl.lateral <= half) {
        ahead.push_back(p);
        break;
      }
    }
  }
  return findAround(ahead, table, center, radius, peers, cluster, min_points);
}

// ---- 이어짐(static_watch.cpp에서 옮김) ----

bool ObstacleFilter::update(const BandHit & h, int k, double same)
{
  if (h.hit) {
    hits_ = (have_prev_ && dist(prev_, h.nearest) <= same) ? hits_ + 1 : 1;
    prev_ = h.nearest;
    have_prev_ = true;
    misses_ = 0;
    // 판정이 서 있는 동안 다른 자리는 k번 이어지기 전까지 더 가까운 쪽만 쓴다
    const bool elsewhere = obstacle_ && dist(last_.nearest, h.nearest) > same;
    if (!elsewhere || hits_ >= k || h.distance < last_.distance) {
      last_ = h;
    }
    if (hits_ >= k) {
      obstacle_ = true;
    }
  } else {
    have_prev_ = false;
    hits_ = 0;
    ++misses_;
    if (misses_ >= k) {
      obstacle_ = false;
    }
  }
  return obstacle_;
}

void ObstacleFilter::clear()
{
  *this = ObstacleFilter();
}

// ---- 허용 속도와 시각 ----

double speedCap(double distance, const PeopleParams & p)
{
  if (distance <= p.stop_m) {
    return 0.0;
  }
  if (distance >= p.slow_m || p.slow_m <= p.stop_m) {
    return kNoCap;
  }
  const double f = (distance - p.stop_m) / (p.slow_m - p.stop_m);
  return p.min_speed + f * (p.max_speed - p.min_speed);
}

Decision WaitGate::update(double t, bool obstacle, double distance, bool person_near, bool sensing)
{
  Decision d;
  d.blind = !sensing;
  if (!waiting_ && sensing && (person_near || (obstacle && distance <= p_.stop_m))) {
    waiting_ = true;
    since_ = t;
    clearing_ = false;
  }
  if (waiting_) {
    // 띠 전체가 비고 person_near도 아닌 때만 시계를 센다. 볼 수 없는 동안은 비었다고 치지 않는다
    const bool clear = sensing && !obstacle && !person_near;
    if (!clear) {
      clearing_ = false;
    } else if (!clearing_) {
      clearing_ = true;
      clear_since_ = t;
    }
    if (clearing_ && t - clear_since_ >= p_.resume_s - 1e-9) {
      waiting_ = false;
      clearing_ = false;
    }
  }
  if (waiting_) {
    d.waiting = true;
    d.waited = t - since_;
    d.cap = 0.0;
    return d;
  }
  if (!sensing) {
    d.cap = 0.0;
    return d;
  }
  d.cap = obstacle ? speedCap(distance, p_) : kNoCap;
  return d;
}

void WaitGate::reset()
{
  waiting_ = false;
  clearing_ = false;
}

Twist2 applyCap(const Twist2 & cmd, double cap)
{
  if (cap <= 0.0) {
    return {0.0, 0.0};
  }
  const double v = std::abs(cmd.v);
  if (!std::isfinite(cap) || v <= cap) {
    return cmd;
  }
  const double k = cap / v;
  return {cmd.v * k, cmd.w * k};
}

std::string jsonEscape(const std::string & s)
{
  std::string out;
  out.reserve(s.size());
  for (const char ch : s) {
    const unsigned char c = static_cast<unsigned char>(ch);
    if (c == '"' || c == '\\') {
      out += '\\';
      out += ch;
    } else if (c < 0x20) {
      char buf[8];
      std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(c));
      out += buf;
    } else {
      out += ch;
    }
  }
  return out;
}

}  // namespace pode_people_stop
