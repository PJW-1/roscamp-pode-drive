// 기준 3 원인 재현: 표본마다 실제 wall_geometry.cpp 함수(expectedPoints, fitLine, isOuterWall, raycast)를
// 실제 map_fine(nav2_map_server loadMapFromYaml)으로 부른다. 플러그인 코드는 바꾸지 않고 그대로 함께 컴파일한다.
//
// repro <map.yaml> <samples.csv> <out.csv>
// samples.csv 열: key,x,y,yaw,side,ls_x,ls_y,le_x,le_y,lidar_x
//   (x, y, yaw): 지도 틀 자세, side: 기록된 쪽, ls/le: 기록된 잰 직선 끝(몸 기준), lidar_x: 몸 기준 라이다 x
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "nav2_map_server/map_io.hpp"
#include "pode_follow_wall/wall_geometry.hpp"

using pode_follow_wall::Point2;

namespace
{

// params/cleaner_follow_wall.yaml과 같은 값
pode_follow_wall::WallParams params()
{
  pode_follow_wall::WallParams p;
  p.window.min_angle = 1.0472;
  p.window.max_angle = 2.0944;
  p.window.range = 0.30;
  p.fit.ransac_iterations = 40;
  p.fit.ransac_threshold = 0.01;
  p.fit.min_points = 8;
  p.fit.max_rms = 0.008;
  p.max_angle_diff = 0.15;
  p.max_error = 0.06;
  p.occupied_threshold = 65;
  p.outer_only = true;
  p.max_expected_dist = 0.15;
  return p;
}

// Gazebo 라이다(640빔, -pi~pi, 라이다 yaw pi) 빔 가운데 기록된 잰 선분을 비추는 빔의 점(몸 기준)
std::vector<Point2> beamPointsOnSegment(Point2 a, Point2 b, double lidar_x)
{
  std::vector<Point2> out;
  const int n = 640;
  const double inc = 2.0 * M_PI / (n - 1);
  const double ux = b.x - a.x, uy = b.y - a.y;
  for (int k = 0; k < n; ++k) {
    const double ang = -M_PI + k * inc + M_PI;
    const double dx = std::cos(ang), dy = std::sin(ang);
    // lidar + r*d = a + s*u
    const double den = dx * (-uy) - dy * (-ux);
    if (std::abs(den) < 1e-12) {
      continue;
    }
    const double qx = a.x - lidar_x, qy = a.y;
    const double r = (qx * (-uy) - qy * (-ux)) / den;
    const double s = (dx * qy - dy * qx) / den;
    if (r > 0.0 && s >= 0.0 && s <= 1.0) {
      out.push_back({lidar_x + r * dx, r * dy});
    }
  }
  return out;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 4) {
    std::cerr << "usage: repro <map.yaml> <samples.csv> <out.csv>\n";
    return 2;
  }
  nav_msgs::msg::OccupancyGrid grid;
  if (nav2_map_server::loadMapFromYaml(argv[1], grid) != nav2_map_server::LOAD_MAP_SUCCESS) {
    std::cerr << "map load failed\n";
    return 1;
  }
  const auto wp = params();
  const int thr = wp.occupied_threshold;
  std::ifstream in(argv[2]);
  std::ofstream out(argv[3]);
  out.precision(9);
  out << "key,n_dirs,n_exp,exp_ok,exp_dist,exp_rms,exp_dx,exp_dy,exp_nx,exp_ny,exp_sx,exp_sy,exp_ex,exp_ey,"
    "normal_theta,outer,hit_dist,hit_x,hit_y,"
    "cand_ends_dir,cand_all_dirs,cand_parallel_ends\n";
  std::string line;
  std::getline(in, line);  // 머리줄
  int rows = 0;
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    std::string key, f;
    std::getline(ss, key, ',');
    std::vector<double> v;
    while (std::getline(ss, f, ',')) {
      v.push_back(std::stod(f));
    }
    const pode_follow_wall::Pose2 pose{v[0], v[1], v[2]};
    const int side = static_cast<int>(v[3]);
    const Point2 a{v[4], v[5]}, b{v[6], v[7]};
    const double lidar_x = v[8];
    // 플러그인처럼: 창 안 점 → 같은 방향으로 지도 광선 → 기대 직선
    const auto pts = pode_follow_wall::selectWindow(beamPointsOnSegment(a, b, lidar_x), side, wp.window);
    const auto exp_pts = pode_follow_wall::expectedPoints(
      grid, pose, pts, wp.window.range + wp.max_error, thr);
    const auto e = pode_follow_wall::fitLine(exp_pts, wp.fit);
    // measureSide 289~290행과 같은 법선과 판정
    const double normal = pose.yaw + std::atan2(e.ny, e.nx);
    const bool outer = e.ok && pode_follow_wall::isOuterWall(grid, pose.x, pose.y, normal, thr);
    // 그 광선이 처음 닿는 점유 칸(지도 밖이면 -1)
    const double hit = pode_follow_wall::raycast(grid, pose.x, pose.y, normal, 10.0, thr);
    const double hx = hit > 0.0 ? pose.x + hit * std::cos(normal) : NAN;
    const double hy = hit > 0.0 ? pose.y + hit * std::sin(normal) : NAN;
    // 고칠 방법 후보(구현하지 않고 실제 isOuterWall을 여러 번 불러 센다): 참이면 통과
    // 1) 기대 직선 양 끝 방향 광선 둘이 모두 참
    bool c_ends = false, c_all = false, c_par = false;
    if (e.ok) {
      c_ends =
        pode_follow_wall::isOuterWall(grid, pose.x, pose.y, pose.yaw + std::atan2(e.start.y, e.start.x), thr) &&
        pode_follow_wall::isOuterWall(grid, pose.x, pose.y, pose.yaw + std::atan2(e.end.y, e.end.x), thr);
      // 2) 기대 점을 낸 창 방향 광선이 모두 참
      c_all = true;
      for (const auto & p : pts) {
        if (!pode_follow_wall::isOuterWall(grid, pose.x, pose.y, pose.yaw + std::atan2(p.y, p.x), thr)) {
          c_all = false;
          break;
        }
      }
      // 3) 법선 방향 광선 둘을 기대 직선 양 끝 옆(몸을 지나는 평행선 위)에서 쏘아 모두 참
      c_par = true;
      const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
      for (const auto & q : {e.start, e.end}) {
        const double bx = q.x - e.dist * e.nx, by = q.y - e.dist * e.ny;  // 몸 기준
        const double wx = pose.x + c * bx - s * by, wy = pose.y + s * bx + c * by;
        if (!pode_follow_wall::isOuterWall(grid, wx, wy, normal, thr)) {
          c_par = false;
        }
      }
    }
    out << key << ',' << pts.size() << ',' << exp_pts.size() << ',' << e.ok << ',' << e.dist << ',' << e.rms << ','
        << e.dx << ',' << e.dy << ',' << e.nx << ',' << e.ny << ',' << e.start.x << ',' << e.start.y << ','
        << e.end.x << ',' << e.end.y << ',' << normal << ',' << outer << ',' << hit << ',' << hx << ',' << hy << ','
        << c_ends << ',' << c_all << ',' << c_par << '\n';
    ++rows;
  }
  std::cerr << "rows " << rows << "\n";
  return 0;
}
