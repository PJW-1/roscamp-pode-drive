#include "pode_follow_wall/static_watch.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace pode_follow_wall
{

// ---- 지도 표 ----

void NearTable::build(
  const nav_msgs::msg::OccupancyGrid & grid, double radius, int occupied_threshold)
{
  width_ = static_cast<int>(grid.info.width);
  height_ = static_cast<int>(grid.info.height);
  res_ = grid.info.resolution;
  ox_ = grid.info.origin.position.x;
  oy_ = grid.info.origin.position.y;
  near_.assign(static_cast<std::size_t>(width_) * height_, 0);
  if (width_ <= 0 || height_ <= 0 || res_ <= 0.0) {
    width_ = 0;
    return;
  }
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
      if (grid.data[static_cast<std::size_t>(j) * width_ + i] < occupied_threshold) {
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

Point2 xy(const geometry_msgs::msg::PoseStamped & p)
{
  return {p.pose.position.x, p.pose.position.y};
}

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

}  // namespace

std::vector<Point2> bandLine(
  const nav_msgs::msg::Path & path, std::size_t nearest, double x, double y, double length,
  double extra)
{
  std::vector<Point2> pts;
  pts.reserve(path.poses.size());
  for (const auto & p : path.poses) {
    if (pts.empty() || dist(pts.back(), xy(p)) > 1e-9) {
      pts.push_back(xy(p));
    }
  }
  if (pts.empty()) {
    return {};
  }
  const Point2 robot{x, y};
  if (pts.size() == 1) {
    return {pts.front()};
  }
  // nearest 앞뒤 구간 가운데 로봇에 가까운 곳에 내린다(원래 경로 번호를 줄인 점 번호로 옮긴다)
  std::size_t k = std::min(nearest, pts.size() - 1);
  std::size_t seg = 0;
  Point2 start = pts.front();
  double best = std::numeric_limits<double>::infinity();
  const std::size_t lo = k > 0 ? k - 1 : 0;
  const std::size_t hi = std::min(k + 1, pts.size() - 1);
  for (std::size_t i = lo; i < hi; ++i) {
    const double t = std::clamp(param(robot, pts[i], pts[i + 1]), 0.0, 1.0);
    const Point2 q = at(pts[i], pts[i + 1], t);
    const double d = dist(q, robot);
    if (d < best) {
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
  const std::vector<Point2> & map_points, const NearTable & table, const std::vector<Point2> & line,
  double front, double half, double cluster, int min_points)
{
  BandHit out;
  if (line.size() < 2) {
    return out;
  }
  std::vector<double> cum{0.0};
  for (std::size_t i = 1; i < line.size(); ++i) {
    cum.push_back(cum.back() + dist(line[i - 1], line[i]));
  }
  const std::size_t last = line.size() - 2;
  std::vector<std::pair<double, Point2>> inside;
  for (const auto & p : map_points) {
    if (table.near(p.x, p.y)) {
      continue;
    }
    double best = std::numeric_limits<double>::infinity(), s_best = 0.0;
    bool outside = false;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
      const double raw = param(p, line[i], line[i + 1]);
      const double t = std::clamp(raw, 0.0, 1.0);
      const double d = dist(at(line[i], line[i + 1], t), p);
      if (d < best) {
        best = d;
        s_best = cum[i] + t * (cum[i + 1] - cum[i]);
        // 띠 시작 뒤(몸 뒤)와 띠 끝 너머는 뺀다
        outside = (i == 0 && raw < 0.0) || (i == last && raw > 1.0);
      }
    }
    if (outside || best > half) {
      continue;
    }
    inside.emplace_back(s_best, p);
  }
  out.points = static_cast<int>(inside.size());
  if (inside.empty()) {
    return out;
  }
  // 경로를 따라 가까운 점부터 보아, 둘레 cluster 안에 min_points가 모이는 첫 점이 장애물이다.
  // 그런 점이 없으면 가장 가까운 점과 그 둘레 수를 알린다(hit 거짓)
  std::sort(inside.begin(), inside.end(),
    [](const auto & a, const auto & b) {return a.first < b.first;});
  for (std::size_t i = 0; i < inside.size(); ++i) {
    int n = 0;
    for (const auto & [s, p] : inside) {
      (void)s;
      if (dist(p, inside[i].second) <= cluster + 1e-12) {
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

double speedCap(double distance, double accel, double stop_distance)
{
  if (distance <= stop_distance) {
    return 0.0;
  }
  return std::sqrt(2.0 * accel * (distance - stop_distance));
}

Pose2 wallFixedPose(const Pose2 & pose, const WallMeasurement & m)
{
  if (!m.valid) {
    return pose;
  }
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double nx = c * m.measured.nx - s * m.measured.ny;
  const double ny = s * m.measured.nx + c * m.measured.ny;
  return {pose.x - m.error * nx, pose.y - m.error * ny, pose.yaw};
}

std::vector<Point2> toMap(const std::vector<Point2> & body, const Pose2 & pose)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  std::vector<Point2> out;
  out.reserve(body.size());
  for (const auto & p : body) {
    out.push_back({pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y});
  }
  return out;
}

// ---- 이어짐 ----

bool ObstacleFilter::update(const BandHit & h, int k, double same)
{
  if (h.hit) {
    hits_ = (have_prev_ && dist(prev_, h.nearest) <= same) ? hits_ + 1 : 1;
    prev_ = h.nearest;
    have_prev_ = true;
    misses_ = 0;
    // 판정이 서 있는 동안 다른 자리는 k번 이어지기 전까지 더 가까운 쪽만 쓴다(먼 점 한 번에 제한이 풀리지 않게)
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

void ObstacleFilter::advance(double travel)
{
  last_.distance = std::max(0.0, last_.distance - travel);
}

void ObstacleFilter::clear()
{
  *this = ObstacleFilter();
}

// ---- 끼임 ----

void ProgressWatch::addOdom(double t, double v, double w, double dt)
{
  odom_.push_back({t, std::abs(v) * dt, std::abs(w) * dt});
  while (!odom_.empty() && odom_.front().t < t - p_.window - 1.0) {
    odom_.pop_front();
  }
}

void ProgressWatch::addScan(
  double t, const std::vector<float> & ranges, double range_min, double range_max)
{
  Scan s{t, {}};
  s.r.reserve(ranges.size());
  const double top = std::min(range_max, p_.scan_range);
  for (float r : ranges) {
    s.r.push_back(std::isfinite(r) && r >= range_min && r <= top ?
      r : std::numeric_limits<float>::quiet_NaN());
  }
  scans_.push_back(std::move(s));
  while (!scans_.empty() && scans_.front().t < t - p_.window - 1.0) {
    scans_.pop_front();
  }
}

bool ProgressWatch::measure(double t, ProgressState & s) const
{
  const double from = t - p_.window;
  if (odom_.empty() || odom_.front().t > from + 0.25) {
    return false;
  }
  for (const auto & o : odom_) {
    if (o.t > from) {
      s.travel += o.ds;
      s.turn += o.dth;
    }
  }
  std::vector<const Scan *> in;
  for (const auto & sc : scans_) {
    if (sc.t >= from) {
      in.push_back(&sc);
    }
  }
  const std::size_t n = static_cast<std::size_t>(std::max(1, p_.scan_average));
  if (in.size() < 2 * n || in.front()->t > from + 0.5) {
    return false;
  }
  const std::size_t beams = in.front()->r.size();
  for (const auto * sc : in) {
    if (sc->r.size() != beams) {
      return false;
    }
  }
  double sum = 0.0;
  int used = 0;
  for (std::size_t i = 0; i < beams; ++i) {
    double a = 0.0, b = 0.0;
    bool ok = true;
    for (std::size_t j = 0; j < n && ok; ++j) {
      const double ra = in[j]->r[i], rb = in[in.size() - n + j]->r[i];
      ok = std::isfinite(ra) && std::isfinite(rb);
      a += ra;
      b += rb;
    }
    if (ok) {
      sum += std::abs(a - b) / static_cast<double>(n);
      ++used;
    }
  }
  if (used < p_.min_beams) {
    return false;
  }
  s.scan_change = sum / used;
  return true;
}

bool ProgressWatch::condition(double travel, double turn, double change) const
{
  return (travel >= p_.travel_min && change < p_.ratio * travel) ||
         (turn >= p_.turn_min && change < p_.turn_scan);
}

ProgressState ProgressWatch::evaluate(double t)
{
  ProgressState s;
  s.ready = measure(t, s);
  if (latched_) {
    s.suspect = s.no_progress = true;
    return s;
  }
  if (!suspect_) {
    if (s.ready && condition(s.travel, s.turn, s.scan_change)) {
      suspect_ = true;
      since_ = t;
      frozen_travel_ = s.travel;
      frozen_turn_ = s.turn;
    }
  } else if (!(s.ready && condition(std::max(s.travel, frozen_travel_),
    std::max(s.turn, frozen_turn_), s.scan_change)))
  {
    suspect_ = false;
  }
  if (suspect_ && t - since_ >= p_.hold - 1e-9) {
    latched_ = true;
  }
  s.suspect = suspect_ || latched_;
  s.no_progress = latched_;
  return s;
}

void ProgressWatch::clearLatch()
{
  latched_ = suspect_ = false;
  frozen_travel_ = frozen_turn_ = 0.0;
}

// ---- 끼임 match(12-05) ----

namespace
{

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {-c * a.x - s * a.y, s * a.x - c * a.y, -a.yaw};
}

double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

// 이웃 두 빔 거리 차가 이보다 크면(물체 가장자리) 그 사이를 잇지 않는다
constexpr double kEdgeJump = 0.05;
// 그 방향에 처음 scan 면이 없음(빔 없음 · 범위 밖 · 가장자리): 그 빔은 어느 가설도 가르지 못한다
constexpr double kNoSurface = std::numeric_limits<double>::quiet_NaN();
// 잔차 상한
constexpr double kFar = 1.0;
// controller 주기가 이만큼(s) 끊기면 끼임 창을 새로 시작한다(20 Hz 주기의 10배)
constexpr double kCycleGap = 0.5;

}  // namespace

MatchVotes matchVotes(
  const std::vector<float> & from, const std::vector<float> & to, double angle_min,
  double angle_increment, const Pose2 & laser, const Pose2 & rel, double inlier, double margin)
{
  MatchVotes out;
  const std::size_t n = from.size();
  if (n < 2 || to.size() != n || angle_increment <= 0.0) {
    return out;
  }
  const bool full = static_cast<double>(n) * angle_increment >= 2.0 * M_PI - 1e-6;
  // 끝 라이다 점 → 처음 라이다 틀: 그대로 있음은 같은 틀, 움직임은 laser⁻¹ ⊕ rel ⊕ laser
  const Pose2 moved = compose(compose(inverse(laser), rel), laser);
  auto residual = [&](const Pose2 & tf, double px, double py) {
      const double c = std::cos(tf.yaw), s = std::sin(tf.yaw);
      const double qx = tf.x + c * px - s * py, qy = tf.y + s * px + c * py;
      double f;
      if (full) {
        f = wrapAngle(std::atan2(qy, qx) - angle_min) / angle_increment;
        f = std::fmod(f + static_cast<double>(n), static_cast<double>(n));
      } else {
        // 360°가 아니면 angle_min부터 0..2π로 접어 빔 범위 안인지 본다
        double a = std::fmod(std::atan2(qy, qx) - angle_min, 2.0 * M_PI);
        if (a < 0.0) {
          a += 2.0 * M_PI;
        }
        f = a / angle_increment;
        if (f > static_cast<double>(n - 1)) {
          return kNoSurface;
        }
      }
      const std::size_t i0 = static_cast<std::size_t>(std::floor(f)) % n;
      const std::size_t i1 = (i0 + 1) % n;
      const double r0 = from[i0], r1 = from[i1];
      if (!std::isfinite(r0) || !std::isfinite(r1) || std::abs(r0 - r1) > kEdgeJump) {
        return kNoSurface;
      }
      const double u = f - std::floor(f);
      return std::min(kFar, std::abs(std::hypot(qx, qy) - (r0 + u * (r1 - r0))));
    };
  const Pose2 same{0.0, 0.0, 0.0};
  for (std::size_t i = 0; i < n; ++i) {
    const double r = to[i];
    if (!std::isfinite(r)) {
      continue;
    }
    const double a = angle_min + static_cast<double>(i) * angle_increment;
    const double px = r * std::cos(a), py = r * std::sin(a);
    const double rs = residual(same, px, py), rm = residual(moved, px, py);
    if (!std::isfinite(rs) || !std::isfinite(rm) || std::min(rs, rm) > inlier) {
      continue;  // 두 가설 모두 설명하지 못하는 점(움직이는 물체, 가려졌던 곳)
    }
    if (rm - rs > margin) {
      ++out.stay;
    } else if (rs - rm > margin) {
      ++out.move;
    }
  }
  return out;
}

void MatchWatch::addOdom(double t, double v, double w, double dt)
{
  if (!odom_.empty() && t - odom_.back().t > kCycleGap) {
    // controller가 불리지 않은 동안(goal 사이, 다른 controller) 이동은 적분에 없다: 창을 새로 시작한다
    odom_.clear();
    scans_.clear();
    pinned_ = suspect_ = false;
  }
  Odom o{t, 0.0, 0.0, 0.0};
  if (!odom_.empty()) {
    const Odom & b = odom_.back();
    // 주기 동안 가운데 방향으로 적분
    const double mid = b.yaw + 0.5 * w * dt;
    o = {t, b.x + v * dt * std::cos(mid), b.y + v * dt * std::sin(mid), b.yaw + w * dt};
  }
  odom_.push_back(o);
  while (!odom_.empty() && odom_.front().t < t - p_.window - 2.0) {
    odom_.pop_front();
  }
}

Pose2 MatchWatch::odomAt(double t) const
{
  if (odom_.empty()) {
    return {0.0, 0.0, 0.0};
  }
  if (t <= odom_.front().t) {
    return {odom_.front().x, odom_.front().y, odom_.front().yaw};
  }
  for (std::size_t i = 1; i < odom_.size(); ++i) {
    const Odom & a = odom_[i - 1];
    const Odom & b = odom_[i];
    if (t <= b.t) {
      const double u = b.t > a.t ? (t - a.t) / (b.t - a.t) : 1.0;
      return {a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), a.yaw + u * (b.yaw - a.yaw)};
    }
  }
  return {odom_.back().x, odom_.back().y, odom_.back().yaw};
}

void MatchWatch::addScan(
  double t, const std::vector<float> & ranges, double angle_min, double angle_increment,
  double range_min, double range_max, const Pose2 & laser)
{
  Scan s{t, {}, angle_min, angle_increment, laser, odomAt(t)};
  s.r.reserve(ranges.size());
  const double top = std::min(range_max, p_.match_range);
  for (float r : ranges) {
    s.r.push_back(std::isfinite(r) && r >= range_min && r <= top ?
      r : std::numeric_limits<float>::quiet_NaN());
  }
  scans_.push_back(std::move(s));
  while (!scans_.empty() && scans_.front().t < t - p_.window - 1.0) {
    scans_.pop_front();
  }
}

bool MatchWatch::measure(double t, ProgressState & s)
{
  if (scans_.empty() || odom_.empty() || odom_.front().t > t - p_.window + 0.25) {
    return false;
  }
  const Scan * first = nullptr;
  if (pinned_) {
    first = &pin_;
  } else {
    for (const auto & sc : scans_) {
      if (sc.t >= t - p_.window) {
        first = &sc;
        break;
      }
    }
    if (!first || first->t > t - p_.window + 0.5) {
      return false;
    }
  }
  const Scan & last = scans_.back();
  // scan이 끊겼다: 같은 마지막 scan으로 같은 표를 되풀이하지 않는다(모름)
  if (t - last.t > kCycleGap) {
    return false;
  }
  if (&last == first || last.t <= first->t || last.r.size() != first->r.size()) {
    return false;
  }
  last_scan_t_ = last.t;
  const Pose2 rel = compose(inverse(first->odom), last.odom);
  s.travel = std::hypot(rel.x, rel.y);
  s.turn = std::abs(wrapAngle(rel.yaw));
  if (s.travel < p_.travel_min && s.turn < p_.turn_min) {
    return true;  // 견줄 만큼 움직이지 않았다고 odom이 말한다: 표를 세지 않는다
  }
  const MatchVotes v = matchVotes(first->r, last.r, first->angle_min, first->angle_increment,
    first->laser, rel, p_.match_inlier, p_.match_margin);
  s.stay_votes = v.stay;
  s.move_votes = v.move;
  return true;
}

ProgressState MatchWatch::evaluate(double t)
{
  ProgressState s;
  s.ready = measure(t, s);
  if (latched_) {
    s.suspect = s.no_progress = true;
    return s;
  }
  const int votes = s.stay_votes + s.move_votes;
  const bool known = s.ready && votes >= p_.match_votes;
  const bool stay = known && s.stay_votes >= p_.match_stay * votes;
  s.moving = known && s.move_votes >= p_.match_stay * votes;
  if (stay && !suspect_) {
    suspect_ = true;
    since_ = last_scan_t_;
    // 처음 scan을 묶는다: 바퀴를 세운 뒤에도 같은 처음 scan과 새 끝 scan으로 다시 본다
    for (const auto & sc : scans_) {
      if (sc.t >= t - p_.window) {
        pin_ = sc;
        pinned_ = true;
        break;
      }
    }
  } else if (!stay && suspect_) {
    suspect_ = false;
    pinned_ = false;
  }
  // 새 scan이 의심 시작부터 hold만큼 이어져 덮었을 때만 건다(scan 없이 시계만 흘러서는 안 건다)
  if (suspect_ && last_scan_t_ - since_ >= p_.hold - 1e-9) {
    latched_ = true;
  }
  s.suspect = suspect_ || latched_;
  s.no_progress = latched_;
  return s;
}

void MatchWatch::clearLatch()
{
  latched_ = suspect_ = pinned_ = false;
}

}  // namespace pode_follow_wall
