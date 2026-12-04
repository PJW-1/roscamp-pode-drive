// static_watch 계산부(TT-75): 앞 띠의 지도에 없는 점, 감속, 끼임(odom 이동과 scan 변화의 비율)
// 설계 docs/design_cleaner_static_obstacle_2026-12-03.md 2 · 3.3절. ROS 노드 없이 시험한다
#ifndef PODE_FOLLOW_WALL__STATIC_WATCH_HPP_
#define PODE_FOLLOW_WALL__STATIC_WATCH_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pode_follow_wall/wall_geometry.hpp"

namespace pode_follow_wall
{

struct StaticWatchParams
{
  bool enabled{false};
  bool detect{true};  // 앞 띠 감지와 감속
  bool progress{true};  // 끼임 판정
  bool wall_fix{true};  // 벽 오차만큼 자세를 옆으로 고친 뒤 지도와 견준다
  double tau{0.05};  // 지도 여유
  double half_width{0.076};  // 띠 반폭
  double look{0.30};  // 몸 앞면에서 띠 길이
  double front{0.04};  // 몸 앞면(중심에서)
  double end_margin{0.03};  // 경로 끝 너머로 front + 이만큼까지 본다
  double cluster{0.10};  // 덩어리 반지름
  double same_place{0.10};  // 이어지는 scan의 가장 가까운 점이 이 안이면 같은 자리
  int min_points{5};
  int scans{2};  // 이어짐 k
  double slow_accel{0.05};  // 허용 속도 sqrt(2 a (d - stop))
  double stop_distance{0.06};
  double window{3.0};  // 끼임 창(s)
  double travel_min{0.06};
  double ratio{0.3};
  double turn_min{0.5};
  double turn_scan{0.02};
  double hold{1.0};  // 의심이 이만큼 이어지면 진행 없음
  double scan_range{2.0};  // 이 안의 빔만 scan 변화에 쓴다
  int scan_average{3};
  int min_beams{20};
  double republish{0.5};  // 참인 동안 다시 내는 간격(s)
  // 끼임 판정 방식: "scan_change"(12-03, 빔별 거리 변화 비율), "match"(12-05, 처음 · 끝 scan 맞춤 투표).
  // 설계 docs/design_cleaner_stall_2026-12-05.md
  std::string progress_mode{"scan_change"};
  double match_range{3.0};  // 이 안의 빔만 맞춤에 쓴다
  double match_inlier{0.03};  // 두 가설 가운데 나은 쪽 잔차가 이보다 크면 그 빔은 투표하지 않는다
  double match_margin{0.02};  // 두 가설 잔차 차가 이보다 커야 투표한다
  int match_votes{15};  // 표가 이보다 적으면 모름(판별할 빔이 없음)
  double match_stay{0.8};  // "그대로 있음" 표 비율이 이 이상이면 의심
};

// 지도에서 radius 안에 막힌 칸이 있는 칸 표
class NearTable
{
public:
  void build(const nav_msgs::msg::OccupancyGrid & grid, double radius, int occupied_threshold);
  bool ready() const {return width_ > 0;}
  bool near(double x, double y) const;  // 지도 밖이면 false

private:
  double ox_{0.0}, oy_{0.0}, res_{1.0};
  int width_{0}, height_{0};
  std::vector<std::uint8_t> near_;
};

// 로봇(x, y)을 남은 경로에 내린 점부터 length까지의 꺾은선. 경로 끝 너머로는 마지막 구간 방향으로 extra까지
std::vector<Point2> bandLine(
  const nav_msgs::msg::Path & path, std::size_t nearest, double x, double y, double length,
  double extra);

struct BandHit
{
  bool hit{false};
  int points{0};  // 띠 안의 지도에 없는 점
  int cluster{0};  // 장애물 덩어리의 점(hit가 거짓이면 가장 가까운 점 둘레의 점)
  double distance{0.0};  // 몸 앞면부터 띠를 따라 잰 거리(nearest까지)
  Point2 nearest{0.0, 0.0};
};

// 지도 틀 점 가운데 띠(line에서 half 안, line 시작부터 front + 남은 길이 안) 안의 지도에 없는 점.
// 띠를 따라 가까운 점부터 보아 둘레 cluster 안에 min_points가 모이는 첫 점이 장애물(nearest)이다
BandHit findInBand(
  const std::vector<Point2> & map_points, const NearTable & table, const std::vector<Point2> & line,
  double front, double half, double cluster, int min_points);

// 몸 앞면에서 distance 앞 물체에 대한 허용 속도
double speedCap(double distance, double accel, double stop_distance);

// 벽 판정이 믿을 만하면 자세를 벽 법선 쪽으로 -e만큼 옮긴다
Pose2 wallFixedPose(const Pose2 & pose, const WallMeasurement & m);

// 몸 기준 점을 지도 틀로
std::vector<Point2> toMap(const std::vector<Point2> & body, const Pose2 & pose);

// 같은 자리 k번 이어짐으로 "있음", 덩어리 없는 scan k번으로 "없음".
// "있음"인 동안 다른 자리의 hit는 k번 이어지기 전까지 last()보다 가까울 때만 last()를 바꾼다
class ObstacleFilter
{
public:
  bool update(const BandHit & h, int k, double same);
  bool obstacle() const {return obstacle_;}
  const BandHit & last() const {return last_;}
  void advance(double travel);  // 마지막 hit 뒤 odom 이동만큼 last().distance를 줄인다
  void clear();

private:
  bool obstacle_{false};
  bool have_prev_{false};
  Point2 prev_{0.0, 0.0};
  int hits_{0};
  int misses_{0};
  BandHit last_;
};

struct ProgressState
{
  bool ready{false};
  bool suspect{false};
  bool no_progress{false};
  double travel{0.0};
  double turn{0.0};
  double scan_change{0.0};
  // match 방식만: 표 수(판별 빔이 모자라면 둘 다 작다)
  int stay_votes{0};
  int move_votes{0};
  bool moving{false};  // match만: "odom대로 움직임" 표가 match_stay 이상(움직임을 확인함)
};

// 끼임: 창 동안 odom 이동에 견줘 scan이 거의 그대로면 의심, 의심이 hold 이어지면 진행 없음(걸어 둠)
class ProgressWatch
{
public:
  explicit ProgressWatch(const StaticWatchParams & p = StaticWatchParams()) : p_(p) {}
  void addOdom(double t, double v, double w, double dt);
  void addScan(double t, const std::vector<float> & ranges, double range_min, double range_max);
  ProgressState evaluate(double t);
  void clearLatch();

private:
  struct Odom
  {
    double t, ds, dth;
  };
  struct Scan
  {
    double t;
    std::vector<float> r;  // 쓸 수 없는 빔은 NaN
  };
  bool measure(double t, ProgressState & s) const;
  bool condition(double travel, double turn, double change) const;

  StaticWatchParams p_;
  std::deque<Odom> odom_;
  std::deque<Scan> scans_;
  bool suspect_{false};
  bool latched_{false};
  double since_{0.0};
  double frozen_travel_{0.0};
  double frozen_turn_{0.0};
};

// ---- 끼임 판정 match 방식(12-05) ----

struct MatchVotes
{
  int stay{0};  // "그대로 있음"이 더 잘 맞는 빔
  int move{0};  // "odom대로 움직임"이 더 잘 맞는 빔
};

// 끝 scan(to)의 점을 두 가설(몸이 그대로 · 몸이 rel만큼 움직임)로 처음 scan(from)의 라이다 틀에 옮기고,
// 그 방향 처음 scan 거리(이웃 두 빔 사이를 이음)와의 차를 잔차로 본다. 나은 쪽 잔차가 inlier 안이고
// 두 잔차 차가 margin보다 큰 빔만 한 표. 이동 방향과 나란한 면에 닿는 빔은 두 가설에서 같은 면에
// 떨어져 표를 내지 않는다. ranges는 쓸 수 없는 빔이 NaN이고, laser는 몸 틀의 라이다 자세,
// rel은 처음 몸 틀에서 본 끝 몸 자세다
MatchVotes matchVotes(
  const std::vector<float> & from, const std::vector<float> & to, double angle_min,
  double angle_increment, const Pose2 & laser, const Pose2 & rel, double inlier, double margin);

// 끼임 match: 창(window) 처음과 끝 scan을 맞춰 "그대로 있음" 표가 match_stay 이상이면 의심.
// odom 순 이동이 travel_min · turn_min 밑이거나 표가 match_votes 밑이면 모름(의심하지 않음).
// 의심이 서면 처음 scan을 그때 것으로 묶어 두고(controller가 바로 서서 새 이동이 없다) 끝 scan만 새로 받는다.
// 의심이 hold 이어지면 진행 없음(걸어 둠)
class MatchWatch
{
public:
  explicit MatchWatch(const StaticWatchParams & p = StaticWatchParams()) : p_(p) {}
  void addOdom(double t, double v, double w, double dt);  // 부호 있는 속도
  void addScan(
    double t, const std::vector<float> & ranges, double angle_min, double angle_increment,
    double range_min, double range_max, const Pose2 & laser);
  ProgressState evaluate(double t);
  void clearLatch();

private:
  struct Odom
  {
    double t, x, y, yaw;
  };
  struct Scan
  {
    double t;
    std::vector<float> r;
    double angle_min, angle_increment;
    Pose2 laser;
    Pose2 odom;  // scan 시각의 odom 적분 자세
  };
  Pose2 odomAt(double t) const;
  bool measure(double t, ProgressState & s);

  StaticWatchParams p_;
  std::deque<Odom> odom_;
  std::deque<Scan> scans_;
  bool suspect_{false};
  bool latched_{false};
  double since_{0.0};  // 의심을 시작한 판정의 끝 scan 시각
  double last_scan_t_{0.0};  // 마지막 판정(measure)이 쓴 끝 scan 시각
  bool pinned_{false};
  Scan pin_{};
};

}  // namespace pode_follow_wall

#endif  // PODE_FOLLOW_WALL__STATIC_WATCH_HPP_
