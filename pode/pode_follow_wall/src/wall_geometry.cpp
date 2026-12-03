#include "pode_follow_wall/wall_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace pode_follow_wall
{

namespace
{

// 쿼터니언의 yaw
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// 인라이어에 최소제곱(주성분) 직선을 맞춘다
LineFit leastSquares(const std::vector<Point2> & pts)
{
  LineFit fit;
  const double n = static_cast<double>(pts.size());
  for (const auto & p : pts) {
    fit.cx += p.x;
    fit.cy += p.y;
  }
  fit.cx /= n;
  fit.cy /= n;
  double sxx = 0.0, syy = 0.0, sxy = 0.0;
  for (const auto & p : pts) {
    const double ux = p.x - fit.cx;
    const double uy = p.y - fit.cy;
    sxx += ux * ux;
    syy += uy * uy;
    sxy += ux * uy;
  }
  const double angle = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  fit.dx = std::cos(angle);
  fit.dy = std::sin(angle);
  fit.nx = -fit.dy;
  fit.ny = fit.dx;
  double d = fit.nx * fit.cx + fit.ny * fit.cy;
  if (d < 0.0) {
    fit.nx = -fit.nx;
    fit.ny = -fit.ny;
    d = -d;
  }
  fit.dist = d;
  double sq = 0.0;
  double tmin = std::numeric_limits<double>::max();
  double tmax = std::numeric_limits<double>::lowest();
  for (const auto & p : pts) {
    const double r = fit.nx * p.x + fit.ny * p.y - d;
    sq += r * r;
    const double t = fit.dx * (p.x - fit.cx) + fit.dy * (p.y - fit.cy);
    tmin = std::min(tmin, t);
    tmax = std::max(tmax, t);
  }
  fit.rms = std::sqrt(sq / n);
  fit.inliers = static_cast<int>(pts.size());
  fit.start = {fit.cx + tmin * fit.dx, fit.cy + tmin * fit.dy};
  fit.end = {fit.cx + tmax * fit.dx, fit.cy + tmax * fit.dy};
  return fit;
}

}  // namespace

// ---- 직선 맞추기 ----

LineFit fitLine(const std::vector<Point2> & points, const FitParams & params)
{
  LineFit none;
  const int n = static_cast<int>(points.size());
  if (n < std::max(2, params.min_points)) {
    none.inliers = n;
    return none;
  }
  // RANSAC: 두 점 직선 가운데 인라이어가 가장 많은 것
  std::mt19937 rng(42);
  std::uniform_int_distribution<int> pick(0, n - 1);
  std::vector<Point2> best;
  for (int it = 0; it < params.ransac_iterations; ++it) {
    const int i = pick(rng);
    int j = pick(rng);
    if (i == j) {
      j = (j + 1) % n;
    }
    const double ux = points[j].x - points[i].x;
    const double uy = points[j].y - points[i].y;
    const double len = std::hypot(ux, uy);
    if (len < 1e-6) {
      continue;
    }
    const double nx = -uy / len;
    const double ny = ux / len;
    std::vector<Point2> in;
    for (const auto & p : points) {
      if (std::abs(nx * (p.x - points[i].x) + ny * (p.y - points[i].y)) <= params.ransac_threshold) {
        in.push_back(p);
      }
    }
    if (in.size() > best.size()) {
      best.swap(in);
    }
  }
  if (static_cast<int>(best.size()) < std::max(2, params.min_points)) {
    none.inliers = static_cast<int>(best.size());
    return none;
  }
  LineFit fit = leastSquares(best);
  fit.ok = fit.rms <= params.max_rms;
  return fit;
}

// ---- 창 고르기 ----

std::vector<Point2> selectWindow(
  const std::vector<Point2> & points, int side, const WindowParams & params)
{
  std::vector<Point2> out;
  for (const auto & p : points) {
    const double r = std::hypot(p.x, p.y);
    if (!(r > 0.0) || r > params.range) {
      continue;
    }
    const double a = std::atan2(p.y, p.x) * static_cast<double>(side);
    if (a >= params.min_angle && a <= params.max_angle) {
      out.push_back(p);
    }
  }
  return out;
}

std::vector<Point2> selectFront(
  const std::vector<Point2> & points, double half_angle, double range)
{
  std::vector<Point2> out;
  for (const auto & p : points) {
    const double r = std::hypot(p.x, p.y);
    if (!(r > 0.0) || r > range) {
      continue;
    }
    if (std::abs(std::atan2(p.y, p.x)) <= half_angle) {
      out.push_back(p);
    }
  }
  return out;
}

// ---- 지도 광선 ----

double raycast(
  const nav_msgs::msg::OccupancyGrid & grid, double x0, double y0, double theta,
  double max_range, int occupied_threshold)
{
  const double res = grid.info.resolution;
  const int w = static_cast<int>(grid.info.width);
  const int h = static_cast<int>(grid.info.height);
  if (res <= 0.0 || w == 0 || h == 0 || grid.data.size() < static_cast<std::size_t>(w * h)) {
    return -1.0;
  }
  // 지도 칸 좌표로 바꾼다
  const double oyaw = yawOf(grid.info.origin.orientation);
  const double rx = x0 - grid.info.origin.position.x;
  const double ry = y0 - grid.info.origin.position.y;
  const double gx = (std::cos(oyaw) * rx + std::sin(oyaw) * ry) / res;
  const double gy = (-std::sin(oyaw) * rx + std::cos(oyaw) * ry) / res;
  const double dx = std::cos(theta - oyaw);
  const double dy = std::sin(theta - oyaw);
  int ix = static_cast<int>(std::floor(gx));
  int iy = static_cast<int>(std::floor(gy));
  auto cell = [&](int cx, int cy) {return grid.data[static_cast<std::size_t>(cy) * w + cx];};
  if (ix < 0 || iy < 0 || ix >= w || iy >= h || cell(ix, iy) < 0) {
    return -1.0;
  }
  if (cell(ix, iy) >= occupied_threshold) {
    return 0.0;
  }
  // 칸 경계를 하나씩 넘는다(DDA)
  const double inf = std::numeric_limits<double>::infinity();
  const int sx = dx > 0.0 ? 1 : -1;
  const int sy = dy > 0.0 ? 1 : -1;
  double tmax_x = std::abs(dx) < 1e-12 ? inf : ((ix + (dx > 0.0 ? 1 : 0)) - gx) / dx;
  double tmax_y = std::abs(dy) < 1e-12 ? inf : ((iy + (dy > 0.0 ? 1 : 0)) - gy) / dy;
  const double tdx = std::abs(dx) < 1e-12 ? inf : 1.0 / std::abs(dx);
  const double tdy = std::abs(dy) < 1e-12 ? inf : 1.0 / std::abs(dy);
  const double tlimit = max_range / res;
  while (true) {
    double t;
    if (tmax_x < tmax_y) {
      t = tmax_x;
      tmax_x += tdx;
      ix += sx;
    } else {
      t = tmax_y;
      tmax_y += tdy;
      iy += sy;
    }
    // 지도 밖이나 미지 칸을 만나면 기대 거리 없음
    if (t > tlimit || ix < 0 || iy < 0 || ix >= w || iy >= h || cell(ix, iy) < 0) {
      return -1.0;
    }
    if (cell(ix, iy) >= occupied_threshold) {
      return t * res;
    }
  }
}

bool isOuterWall(
  const nav_msgs::msg::OccupancyGrid & grid, double x0, double y0, double theta,
  int occupied_threshold)
{
  const double res = grid.info.resolution;
  const int w = static_cast<int>(grid.info.width);
  const int h = static_cast<int>(grid.info.height);
  if (res <= 0.0 || w == 0 || h == 0 || grid.data.size() < static_cast<std::size_t>(w * h)) {
    return false;
  }
  const double oyaw = yawOf(grid.info.origin.orientation);
  const double rx = x0 - grid.info.origin.position.x;
  const double ry = y0 - grid.info.origin.position.y;
  const double gx = (std::cos(oyaw) * rx + std::sin(oyaw) * ry) / res;
  const double gy = (-std::sin(oyaw) * rx + std::cos(oyaw) * ry) / res;
  const double dx = std::cos(theta - oyaw);
  const double dy = std::sin(theta - oyaw);
  // 광선이 지나는 칸을 하나씩(DDA) 보며 점유 → 비점유 → 다시 점유(안쪽 벽)인지 본다. 미지 칸은 비점유로 본다
  int ix = static_cast<int>(std::floor(gx));
  int iy = static_cast<int>(std::floor(gy));
  const double inf = std::numeric_limits<double>::infinity();
  const int sx = dx > 0.0 ? 1 : -1;
  const int sy = dy > 0.0 ? 1 : -1;
  double tmax_x = std::abs(dx) < 1e-12 ? inf : ((ix + (dx > 0.0 ? 1 : 0)) - gx) / dx;
  double tmax_y = std::abs(dy) < 1e-12 ? inf : ((iy + (dy > 0.0 ? 1 : 0)) - gy) / dy;
  const double tdx = std::abs(dx) < 1e-12 ? inf : 1.0 / std::abs(dx);
  const double tdy = std::abs(dy) < 1e-12 ? inf : 1.0 / std::abs(dy);
  int phase = 0;  // 0 벽 앞, 1 벽 안, 2 벽 뒤
  while (true) {
    if (ix < 0 || iy < 0 || ix >= w || iy >= h) {
      return phase > 0;
    }
    const bool occupied = grid.data[static_cast<std::size_t>(iy) * w + ix] >= occupied_threshold;
    if (phase == 0 && occupied) {
      phase = 1;
    } else if (phase == 1 && !occupied) {
      phase = 2;
    } else if (phase == 2 && occupied) {
      return false;
    }
    if (tmax_x < tmax_y) {
      tmax_x += tdx;
      ix += sx;
    } else {
      tmax_y += tdy;
      iy += sy;
    }
  }
}

std::vector<Point2> expectedPoints(
  const nav_msgs::msg::OccupancyGrid & grid, const Pose2 & pose,
  const std::vector<Point2> & directions, double max_range, int occupied_threshold)
{
  std::vector<Point2> out;
  for (const auto & p : directions) {
    const double a = std::atan2(p.y, p.x);
    const double d = raycast(grid, pose.x, pose.y, pose.yaw + a, max_range, occupied_threshold);
    if (d > 0.0) {
      out.push_back({d * std::cos(a), d * std::sin(a)});
    }
  }
  return out;
}

// ---- 벽 판정 ----

namespace
{

// 창 안의 점 pts로 벽 하나를 판정한다(range: 그 창의 거리, max_expected_dist: 0이면 보지 않는다)
WallMeasurement measurePoints(
  const std::vector<Point2> & pts, const nav_msgs::msg::OccupancyGrid & grid,
  const Pose2 & pose, int side, const WallParams & params, double range, double max_expected_dist)
{
  WallMeasurement m;
  m.side = side;
  m.measured = fitLine(pts, params.fit);
  if (!m.measured.ok) {
    return m;
  }
  // 같은 추정 자세에서 같은 방향으로 지도를 본다
  const auto exp_pts =
    expectedPoints(grid, pose, pts, range + params.max_error, params.occupied_threshold);
  m.expected = fitLine(exp_pts, params.fit);
  if (!m.expected.ok) {
    return m;
  }
  const double dot = m.measured.dx * m.expected.dx + m.measured.dy * m.expected.dy;
  m.angle_diff = std::acos(std::min(1.0, std::abs(dot)));
  m.error = m.measured.dist - m.expected.dist;
  m.valid = m.angle_diff <= params.max_angle_diff && std::abs(m.error) <= params.max_error;
  if (m.valid && max_expected_dist > 0.0 && m.expected.dist > max_expected_dist) {
    m.valid = false;
  }
  if (m.valid && params.outer_only) {
    // 지도 벽 쪽 법선(몸 기준)을 지도 방향으로 바꿔 그 벽 뒤를 본다. 법선 광선은 진열대 끝 옆
    // 틈으로 빠질 수 있어, 기대 직선 양 끝 쪽 광선도 모두 바깥 벽이어야 믿는다
    const double normal = pose.yaw + std::atan2(m.expected.ny, m.expected.nx);
    const double to_start = pose.yaw + std::atan2(m.expected.start.y, m.expected.start.x);
    const double to_end = pose.yaw + std::atan2(m.expected.end.y, m.expected.end.x);
    m.valid = isOuterWall(grid, pose.x, pose.y, normal, params.occupied_threshold) &&
      isOuterWall(grid, pose.x, pose.y, to_start, params.occupied_threshold) &&
      isOuterWall(grid, pose.x, pose.y, to_end, params.occupied_threshold);
  }
  return m;
}

}  // namespace

WallMeasurement measureSide(
  const std::vector<Point2> & scan_points, const nav_msgs::msg::OccupancyGrid & grid,
  const Pose2 & pose, int side, const WallParams & params)
{
  return measurePoints(
    selectWindow(scan_points, side, params.window), grid, pose, side, params,
    params.window.range, params.max_expected_dist);
}

WallMeasurement measureFront(
  const std::vector<Point2> & scan_points, const nav_msgs::msg::OccupancyGrid & grid,
  const Pose2 & pose, const WallParams & params, double half_angle, double range)
{
  auto m = measurePoints(selectFront(scan_points, half_angle, range), grid, pose, 0, params, range, 0.0);
  // 비스듬히 본 벽은 앞 벽이 아니다
  if (m.valid && m.measured.nx < std::abs(m.measured.ny)) {
    m.valid = false;
  }
  return m;
}

WallMeasurement measureWall(
  const std::vector<Point2> & scan_points, const nav_msgs::msg::OccupancyGrid & grid,
  const Pose2 & pose, const WallParams & params)
{
  const auto left = measureSide(scan_points, grid, pose, 1, params);
  const auto right = measureSide(scan_points, grid, pose, -1, params);
  if (left.valid && right.valid) {
    return left.measured.dist <= right.measured.dist ? left : right;
  }
  if (left.valid) {
    return left;
  }
  if (right.valid) {
    return right;
  }
  WallMeasurement none;
  return none;
}

// ---- 보정량 ----

double shapeCorrection(double filtered_error, double deadband, double max_correction)
{
  if (std::abs(filtered_error) < deadband) {
    return 0.0;
  }
  return std::clamp(filtered_error, -max_correction, max_correction);
}

// ---- 경로 ----

std::size_t rppClosestIndex(
  const nav_msgs::msg::Path & path, std::size_t start, double x, double y, double search_dist)
{
  const auto & ps = path.poses;
  if (ps.empty()) {
    return 0;
  }
  start = std::min(start, ps.size() - 1);
  // 찾는 끝: 적분 거리가 search_dist를 처음 넘는 점(그 점은 빼고)
  std::size_t upper = ps.size();
  double dist = 0.0;
  for (std::size_t i = start; i + 1 < ps.size(); ++i) {
    dist += std::hypot(
      ps[i].pose.position.x - ps[i + 1].pose.position.x,
      ps[i].pose.position.y - ps[i + 1].pose.position.y);
    if (dist > search_dist) {
      upper = i + 1;
      break;
    }
  }
  // 가장 가까운 점, 같으면 뒤의 것
  std::size_t best = start;
  double lowest = std::hypot(x - ps[start].pose.position.x, y - ps[start].pose.position.y);
  for (std::size_t i = start + 1; i < upper; ++i) {
    const double d = std::hypot(x - ps[i].pose.position.x, y - ps[i].pose.position.y);
    if (d <= lowest) {
      lowest = d;
      best = i;
    }
  }
  // 끝 방향을 구할 점 두 개를 남긴다
  if (ps.size() - start > 1 && best + 1 == upper) {
    best = upper >= start + 2 ? upper - 2 : start;
  }
  return best;
}

nav_msgs::msg::Path shiftPath(
  const nav_msgs::msg::Path & path, std::size_t start, std::size_t nearest,
  double offset_x, double offset_y, double full_length, double taper_length)
{
  nav_msgs::msg::Path out;
  out.header = path.header;
  const auto & ps = path.poses;
  if (ps.empty()) {
    return out;
  }
  start = std::min(start, ps.size() - 1);
  // 각 점에서 경로 끝까지 남은 길이
  std::vector<double> left(ps.size(), 0.0);
  for (std::size_t i = ps.size() - 1; i > start; --i) {
    left[i - 1] = left[i] + std::hypot(
      ps[i].pose.position.x - ps[i - 1].pose.position.x,
      ps[i].pose.position.y - ps[i - 1].pose.position.y);
  }
  double s = 0.0;
  for (std::size_t i = start; i < ps.size(); ++i) {
    if (i > nearest) {
      s += std::hypot(
        ps[i].pose.position.x - ps[i - 1].pose.position.x,
        ps[i].pose.position.y - ps[i - 1].pose.position.y);
    }
    double wgt = 1.0;
    if (s > full_length) {
      wgt = taper_length > 0.0 ? std::max(0.0, 1.0 - (s - full_length) / taper_length) : 0.0;
    }
    // 끝으로 가며 줄여 끝점은 그대로 둔다
    wgt = std::min(wgt, taper_length > 0.0 ? left[i] / taper_length : (left[i] > 0.0 ? 1.0 : 0.0));
    auto p = ps[i];
    p.pose.position.x += wgt * offset_x;
    p.pose.position.y += wgt * offset_y;
    out.poses.push_back(p);
  }
  return out;
}

}  // namespace pode_follow_wall
