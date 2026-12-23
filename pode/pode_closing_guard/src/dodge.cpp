#include "pode_closing_guard/dodge.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace pode_closing_guard
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kStepM = 0.01;
constexpr double kStepRad = 0.05;
constexpr double kSlack = 0.005;  // 지금 거리에서 이만큼까지는 줄어도 받는다(잡음)

void require(bool ok, const std::string & what, double value)
{
  if (!ok) {
    throw std::runtime_error("ClosingGuard dodge: " + what + ", got " + std::to_string(value));
  }
}

Pose2 advance(const Pose2 & a, double v, double w, double t)
{
  if (std::abs(w) < 1e-9) {
    return {a.x + v * t * std::cos(a.yaw), a.y + v * t * std::sin(a.yaw), a.yaw};
  }
  const double yaw = a.yaw + w * t;
  return {a.x + v / w * (std::sin(yaw) - std::sin(a.yaw)),
    a.y - v / w * (std::cos(yaw) - std::cos(a.yaw)), yaw};
}

double seg_time(const Segment & s)
{
  if (s.v != 0.0) {
    return s.length / std::abs(s.v);
  }
  return std::abs(s.w) > 1e-9 ? s.length / std::abs(s.w) : 0.0;
}

bool inside(const std::vector<Pt> & poly, const Pt & p)
{
  bool in = false;
  const size_t n = poly.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const Pt & a = poly[i];
    const Pt & b = poly[j];
    if (((a.y > p.y) != (b.y > p.y)) &&
      (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x))
    {
      in = !in;
    }
  }
  return in;
}

double seg_distance(const Pt & a, const Pt & b, const Pt & p)
{
  const double ex = b.x - a.x;
  const double ey = b.y - a.y;
  const double len2 = ex * ex + ey * ey;
  double t = len2 > 0.0 ? ((p.x - a.x) * ex + (p.y - a.y) * ey) / len2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(a.x + t * ex - p.x, a.y + t * ey - p.y);
}
}  // namespace

void check_dodge_params(const DodgeParams & p)
{
  require(std::isfinite(p.speed) && p.speed > 0.0 && p.speed <= 0.3,
    "closing_dodge_speed must be in (0, 0.3]", p.speed);
  require(std::isfinite(p.back_m) && p.back_m > 0.0 && p.back_m <= 1.0,
    "closing_dodge_back_m must be in (0, 1]", p.back_m);
  require(std::isfinite(p.side_m) && p.side_m > 0.0 && p.side_m <= 1.0,
    "closing_dodge_side_m must be in (0, 1]", p.side_m);
  require(std::isfinite(p.arc_w) && p.arc_w > 0.0 && p.arc_w <= 3.0,
    "closing_dodge_arc_w must be in (0, 3]", p.arc_w);
  require(std::isfinite(p.turn_w) && p.turn_w > 0.0 && p.turn_w <= 3.0,
    "closing_dodge_turn_w must be in (0, 3]", p.turn_w);
  require(std::isfinite(p.margin_m) && p.margin_m >= 0.0 && p.margin_m <= 0.3,
    "closing_dodge_margin_m must be in [0, 0.3]", p.margin_m);
  require(std::isfinite(p.keep_m) && p.keep_m >= 0.0 && p.keep_m <= 1.0,
    "closing_dodge_keep_m must be in [0, 1]", p.keep_m);
  require(std::isfinite(p.self_m) && p.self_m >= 0.0 && p.self_m <= 0.2,
    "closing_dodge_self_m must be in [0, 0.2]", p.self_m);
  require(std::isfinite(p.away_m) && p.away_m >= 0.0 && p.away_m <= 0.5,
    "closing_dodge_away_m must be in [0, 0.5]", p.away_m);
}

const char * kind_name(DodgeKind kind)
{
  switch (kind) {
    case DodgeKind::kBack: return "back";
    case DodgeKind::kBackLeft: return "back_left";
    case DodgeKind::kBackRight: return "back_right";
    case DodgeKind::kSideLeft: return "side_left";
    case DodgeKind::kSideRight: return "side_right";
  }
  return "?";
}

// ---- 모양 ----
std::vector<Pt> place(const std::vector<Pt> & footprint, const Pose2 & pose)
{
  std::vector<Pt> out;
  out.reserve(footprint.size());
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (const auto & q : footprint) {
    out.push_back({pose.x + c * q.x - s * q.y, pose.y + s * q.x + c * q.y});
  }
  return out;
}

double polygon_distance(const std::vector<Pt> & polygon, const Pt & p)
{
  if (polygon.size() < 3) {
    return kInf;
  }
  if (inside(polygon, p)) {
    return 0.0;
  }
  double best = kInf;
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    best = std::min(best, seg_distance(polygon[j], polygon[i], p));
  }
  return best;
}

double signed_polygon_distance(const std::vector<Pt> & polygon, const Pt & p)
{
  if (polygon.size() < 3) {
    return kInf;
  }
  double best = kInf;
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    best = std::min(best, seg_distance(polygon[j], polygon[i], p));
  }
  return inside(polygon, p) ? -best : best;
}

double clearance(const std::vector<Pt> & footprint, const Pose2 & pose, const std::vector<Pt> & points)
{
  const auto poly = place(footprint, pose);
  double best = kInf;
  for (const auto & p : points) {
    best = std::min(best, polygon_distance(poly, p));
  }
  return best;
}

std::vector<Pose2> trace(const std::vector<Segment> & segs, double step_m, double step_rad)
{
  std::vector<Pose2> out{{0.0, 0.0, 0.0}};
  for (const auto & s : segs) {
    const double t = seg_time(s);
    const double dist = std::abs(s.v) * t;
    const double turn = std::abs(s.w) * t;
    const int n = std::max(
      1, static_cast<int>(std::ceil(std::max(dist / step_m, turn / step_rad))));
    const Pose2 from = out.back();
    for (int k = 1; k <= n; ++k) {
      out.push_back(advance(from, s.v, s.w, t * k / n));
    }
  }
  return out;
}

std::vector<Pt> drop_self(const std::vector<Pt> & footprint, const std::vector<Pt> & points, double self_m)
{
  std::vector<Pt> out;
  out.reserve(points.size());
  for (const auto & p : points) {
    if (polygon_distance(footprint, p) > self_m) {
      out.push_back(p);
    }
  }
  return out;
}

// ---- 후보 고르기 ----
std::optional<DodgePlan> plan_dodge(
  const std::vector<Pt> & footprint, const std::vector<Pt> & points, const std::vector<Pt> & threat,
  const DodgeParams & p, const std::function<bool(const Pose2 &)> & pose_ok,
  std::vector<Candidate> * report)
{
  // 다가오는 것의 점도 지나는 자리 검사에 넣는다. 이미 가까우면 need가 지금 거리에 맞춰져 멀어지는 길은 막지 않는다.
  // 그 둘레를 빼면 바로 옆의 다른 물체(카트 다리, 벽)도 함께 사라진다
  const std::vector<Pt> & others = points;
  Pt at{0.30, 0.0};
  if (!threat.empty()) {
    at = {0.0, 0.0};
    for (const auto & t : threat) {
      at.x += t.x / threat.size();
      at.y += t.y / threat.size();
    }
  }
  const double d0 = std::hypot(at.x, at.y);
  const Pt u{d0 > 1e-6 ? -at.x / d0 : -1.0, d0 > 1e-6 ? -at.y / d0 : 0.0};
  const Pose2 here{0.0, 0.0, 0.0};
  const double c0 = clearance(footprint, here, others);
  // 지나는 자리마다 남길 거리. 이미 그보다 가까이 붙어 있으면 지금 거리에서 더 줄지만 않으면 된다
  const double need = std::min(p.margin_m, c0 - kSlack);

  const double s = p.speed;
  struct Raw
  {
    std::vector<Segment> segs;
    bool side;
  };
  const std::vector<Raw> raws{
    {{{-s, 0.0, p.back_m}}, false},
    {{{-s, p.arc_w, p.back_m}}, false},
    {{{-s, -p.arc_w, p.back_m}}, false},
    {{{0.0, p.turn_w, 0.5 * kPi}, {s, 0.0, p.side_m}}, true},
    {{{0.0, -p.turn_w, 0.5 * kPi}, {s, 0.0, p.side_m}}, true},
  };
  std::optional<DodgePlan> best;
  for (const auto & raw : raws) {
    const auto poses = trace(raw.segs, kStepM, kStepRad);
    const Pose2 end = poses.back();
    DodgeKind kind = DodgeKind::kBack;
    if (raw.side) {
      kind = end.y > 0.0 ? DodgeKind::kSideLeft : DodgeKind::kSideRight;
    } else if (raw.segs[0].w != 0.0) {
      kind = end.y > 0.0 ? DodgeKind::kBackLeft : DodgeKind::kBackRight;
    }
    std::string why;
    for (size_t k = 1; k < poses.size() && why.empty(); ++k) {
      if (clearance(footprint, poses[k], others) < need) {
        why = "blocked";
      } else if (pose_ok && !pose_ok(poses[k])) {
        why = "costmap";
      }
    }
    // 끝에서 같은 쪽으로 keep_m 더 가도 비어 있어야 한다(벽 · 다른 로봇 바로 앞으로 비키지 않는다)
    if (why.empty() && p.keep_m > 0.0) {
      const Segment & last = raw.segs.back();
      const auto beyond = trace({last.v != 0.0 ? Segment{last.v, last.w, p.keep_m} :
        Segment{last.v, last.w, 0.0}}, kStepM, kStepRad);
      const double c = std::cos(end.yaw);
      const double sn = std::sin(end.yaw);
      for (size_t k = 1; k < beyond.size() && why.empty(); ++k) {
        const Pose2 q{end.x + c * beyond[k].x - sn * beyond[k].y,
          end.y + sn * beyond[k].x + c * beyond[k].y, end.yaw + beyond[k].yaw};
        if (clearance(footprint, q, others) < need || (pose_ok && !pose_ok(q))) {
          why = "no_room_beyond";
        }
      }
    }
    const double d_end = std::hypot(end.x - at.x, end.y - at.y);
    if (why.empty() && d_end < d0 + p.away_m) {
      why = "not_away";
    }
    const double lateral = std::abs(u.x * (end.y - at.y) - u.y * (end.x - at.x));
    // 다가오는 것의 진행선에서 옆으로 벗어나는 거리를 먼저 본다. 멀어지는 거리는 시간을 버는 만큼만 조금 더한다
    const double score = lateral + 0.25 * (d_end - d0);
    if (report) {
      report->push_back({kind, why.empty(), why, score});
    }
    if (why.empty() && (!best || score > best->score + 1e-9)) {
      best = DodgePlan{kind, raw.segs, end, score};
    }
  }
  return best;
}

bool step_safe(
  const std::vector<Pt> & footprint, const std::vector<Pt> & points, double v, double w,
  double horizon_s, double margin_m)
{
  // 부호 있는 거리(몸 안이면 음수): 몸 안으로 들어온 점도 더 깊이 들어가는 움직임은 막는다
  const auto now = place(footprint, {0.0, 0.0, 0.0});
  std::vector<double> d0;
  d0.reserve(points.size());
  for (const auto & p : points) {
    d0.push_back(signed_polygon_distance(now, p));
  }
  const int n = std::max(1, static_cast<int>(std::ceil(horizon_s / 0.05)));
  for (int k = 1; k <= n; ++k) {
    const auto poly = place(footprint, advance({0.0, 0.0, 0.0}, v, w, horizon_s * k / n));
    for (size_t i = 0; i < points.size(); ++i) {
      const double d1 = signed_polygon_distance(poly, points[i]);
      if (d1 < margin_m && d1 < d0[i] - 1e-4) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace pode_closing_guard
