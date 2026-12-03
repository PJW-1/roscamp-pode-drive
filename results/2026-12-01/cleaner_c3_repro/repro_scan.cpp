// 기준 3 원인 재현(실제 scan·TF 길, 보고서 11.7.1): 표본마다 bag의 scan 점(몸 기준)과 TF 자세로
// 실제 wall_geometry.cpp 함수를 부른다. 지도는 map_fine(nav2_map_server loadMapFromYaml).
//
// repro_scan <map.yaml> <scan_samples.csv> <out.csv>
// scan_samples.csv 줄: key,x,y,yaw,n,px0,py0,...,px(n-1),py(n-1)  (머리줄 하나)
//
// 쪽(왼 1, 오른 -1)마다: outer_only 없이 measureSide(각도·오차·max_expected_dist까지의 판정 = pre),
// 광선 셋(몸 중심 → 기대 직선 법선, 시작 끝, 끝 끝)의 isOuterWall, 법선 광선이 처음 닿는 칸.
// 끝에 함께 컴파일한 measureWall(outer_only 참: 이 빌드의 판정)의 결과.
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

// params/cleaner_follow_wall.yaml과 같은 값(outer_only는 부르는 쪽이 정한다)
pode_follow_wall::WallParams params(bool outer_only)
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
  p.outer_only = outer_only;
  p.max_expected_dist = 0.15;
  return p;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 4) {
    std::cerr << "usage: repro_scan <map.yaml> <scan_samples.csv> <out.csv>\n";
    return 2;
  }
  nav_msgs::msg::OccupancyGrid grid;
  if (nav2_map_server::loadMapFromYaml(argv[1], grid) != nav2_map_server::LOAD_MAP_SUCCESS) {
    std::cerr << "map load failed\n";
    return 1;
  }
  const auto pre = params(false);
  const auto now = params(true);
  const int thr = pre.occupied_threshold;
  std::ifstream in(argv[2]);
  std::ofstream out(argv[3]);
  out.precision(9);
  out << "key";
  for (const char * s : {"L", "R"}) {
    for (const char * c : {"meas_ok", "meas_dist", "exp_ok", "exp_dist", "angle_diff", "error", "pre_valid",
        "ray_n", "ray_s", "ray_e", "hit_dist", "hit_x", "hit_y", "exp_sx", "exp_sy", "exp_ex", "exp_ey"})
    {
      out << ',' << s << '_' << c;
    }
  }
  out << ",W_side,W_valid,W_meas,W_exp\n";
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
    const int n = static_cast<int>(v[3]);
    std::vector<Point2> pts;
    for (int i = 0; i < n; ++i) {
      pts.push_back({v[4 + 2 * i], v[5 + 2 * i]});
    }
    out << key;
    for (int side : {1, -1}) {
      const auto m = pode_follow_wall::measureSide(pts, grid, pose, side, pre);
      const auto & e = m.expected;
      bool rn = false, rs = false, re = false;
      double hit = -1.0, hx = NAN, hy = NAN;
      if (m.measured.ok && e.ok) {
        const double normal = pose.yaw + std::atan2(e.ny, e.nx);
        rn = pode_follow_wall::isOuterWall(grid, pose.x, pose.y, normal, thr);
        rs = pode_follow_wall::isOuterWall(grid, pose.x, pose.y, pose.yaw + std::atan2(e.start.y, e.start.x), thr);
        re = pode_follow_wall::isOuterWall(grid, pose.x, pose.y, pose.yaw + std::atan2(e.end.y, e.end.x), thr);
        hit = pode_follow_wall::raycast(grid, pose.x, pose.y, normal, 10.0, thr);
        if (hit > 0.0) {
          hx = pose.x + hit * std::cos(normal);
          hy = pose.y + hit * std::sin(normal);
        }
      }
      out << ',' << m.measured.ok << ',' << m.measured.dist << ',' << e.ok << ',' << e.dist << ','
          << m.angle_diff << ',' << m.error << ',' << m.valid << ',' << rn << ',' << rs << ',' << re << ','
          << hit << ',' << hx << ',' << hy << ',' << e.start.x << ',' << e.start.y << ',' << e.end.x << ','
          << e.end.y;
    }
    const auto w = pode_follow_wall::measureWall(pts, grid, pose, now);
    out << ',' << w.side << ',' << w.valid << ',' << w.measured.dist << ',' << w.expected.dist << '\n';
    ++rows;
  }
  std::cerr << "rows " << rows << "\n";
  return 0;
}
