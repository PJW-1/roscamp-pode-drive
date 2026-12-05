// 사람 앞 정지 규칙(띠 · 거리 · 시각)의 시험. ROS 없이 돈다
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "pode_people_stop/people_rule.hpp"

namespace pp = pode_people_stop;

namespace
{

// x축을 따라 0.05 m 간격의 곧은 경로
std::vector<pp::Point2> straight(double x0, double x1, double y = 0.0)
{
  std::vector<pp::Point2> out;
  for (double x = x0; x <= x1 + 1e-9; x += 0.05) {
    out.push_back({x, y});
  }
  return out;
}

// (cx, cy) 둘레 반지름 r 원 위의 점 n개(사람 대역 원기둥의 라이다 점 흉내)
std::vector<pp::Point2> disc(double cx, double cy, double r, int n)
{
  std::vector<pp::Point2> out;
  for (int i = 0; i < n; ++i) {
    const double a = 2.0 * M_PI * i / n;
    out.push_back({cx + r * std::cos(a), cy + r * std::sin(a)});
  }
  return out;
}

// 1 cm 칸 2 m x 1 m 빈 지도 표(막힌 칸 없음)
pp::NearTable emptyTable()
{
  pp::NearTable t;
  t.build(200, 100, 0.01, -0.5, -0.5, std::vector<std::int8_t>(200 * 100, 0), 0.05, 65);
  return t;
}

pp::PeopleParams params()
{
  return pp::PeopleParams();
}

}  // namespace

// ---- 지도 표 ----

TEST(NearTable, MarksCellsWithinRadiusOfAnOccupiedCell)
{
  std::vector<std::int8_t> data(100 * 100, 0);
  data[50 * 100 + 50] = 100;  // (0.505, 0.505) 칸
  pp::NearTable t;
  t.build(100, 100, 0.01, 0.0, 0.0, data, 0.05, 65);
  ASSERT_TRUE(t.ready());
  EXPECT_TRUE(t.near(0.505, 0.505));
  EXPECT_TRUE(t.near(0.545, 0.505));
  EXPECT_FALSE(t.near(0.575, 0.505));
  EXPECT_FALSE(t.near(-0.1, 0.5));  // 지도 밖
}

TEST(NearTable, NotReadyBeforeBuild)
{
  pp::NearTable t;
  EXPECT_FALSE(t.ready());
  EXPECT_FALSE(t.near(0.0, 0.0));
}

// ---- 띠 꺾은선 ----

TEST(BandLine, StartsAtTheRobotProjectionAndRunsTheLength)
{
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.20, 0.03, 0.34, 0.07);
  ASSERT_GE(line.size(), 2u);
  EXPECT_NEAR(line.front().x, 0.20, 1e-9);
  EXPECT_NEAR(line.front().y, 0.0, 1e-9);
  EXPECT_NEAR(line.back().x, 0.54, 1e-9);
}

TEST(BandLine, ExtendsPastThePathEndByExtraOnly)
{
  const auto line = pp::bandLine(straight(0.0, 0.30), 0.20, 0.0, 0.34, 0.07);
  EXPECT_NEAR(line.back().x, 0.37, 1e-9);
}

TEST(BandLine, EmptyPathGivesNoLine)
{
  EXPECT_TRUE(pp::bandLine({}, 0.0, 0.0, 0.3, 0.07).empty());
}

// ---- 띠 안의 지도에 없는 점 ----

TEST(FindInBand, APersonOnThePathIsHitAtItsNearSide)
{
  const auto p = params();
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.0, 0.0, p.front + p.slow_m, 0.07);
  const auto pts = disc(0.30, 0.0, 0.04, 36);
  const auto h = pp::findInBand(pts, emptyTable(), line, {}, p.front, p.half_width, p.cluster,
      p.min_points);
  ASSERT_TRUE(h.hit);
  EXPECT_NEAR(h.distance, 0.30 - 0.04 - p.front, 0.005);
}

TEST(FindInBand, APersonBesideTheBandIsIgnored)
{
  const auto p = params();
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.0, 0.0, p.front + p.slow_m, 0.07);
  // 중심이 0.15 m 옆: 가까운 면이 0.11 m로 띠(0.076) 밖
  const auto pts = disc(0.25, 0.15, 0.04, 36);
  const auto h = pp::findInBand(pts, emptyTable(), line, {}, p.front, p.half_width, p.cluster,
      p.min_points);
  EXPECT_FALSE(h.hit);
  EXPECT_EQ(h.points, 0);
}

TEST(FindInBand, PointsOnTheMapAreIgnored)
{
  const auto p = params();
  std::vector<std::int8_t> data(200 * 100, 0);
  for (int i = 0; i < 200; ++i) {
    data[55 * 200 + i] = 100;  // y = 0.055 줄의 벽(경로에서 0.055 m, 띠 안)
  }
  pp::NearTable t;
  t.build(200, 100, 0.01, -0.5, -0.5, data, p.tau, 65);
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.0, 0.0, p.front + p.slow_m, 0.07);
  std::vector<pp::Point2> wall;
  for (double x = 0.05; x < 0.4; x += 0.01) {
    wall.push_back({x, 0.055 + 0.02});  // 잡음 2 cm, 띠(0.076) 안
  }
  const auto h = pp::findInBand(wall, t, line, {}, p.front, p.half_width, p.cluster, p.min_points);
  EXPECT_FALSE(h.hit);
  EXPECT_EQ(h.points, 0);
}

TEST(FindInBand, WithoutAMapEveryBandPointCounts)
{
  const auto p = params();
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.0, 0.0, p.front + p.slow_m, 0.07);
  std::vector<pp::Point2> wall;
  for (double x = 0.05; x < 0.4; x += 0.01) {
    wall.push_back({x, 0.06});
  }
  const auto h = pp::findInBand(wall, pp::NearTable(), line, {}, p.front, p.half_width,
      p.cluster, p.min_points);
  EXPECT_TRUE(h.hit);
}

TEST(FindInBand, PointsBehindTheRobotAndBeyondTheBandAreIgnored)
{
  const auto p = params();
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.30, 0.0, p.front + p.slow_m, 0.07);
  auto pts = disc(0.20, 0.0, 0.04, 36);  // 몸 뒤
  const auto far = disc(0.80, 0.0, 0.04, 36);  // 띠 끝(0.64) 너머
  pts.insert(pts.end(), far.begin(), far.end());
  const auto h = pp::findInBand(pts, emptyTable(), line, {}, p.front, p.half_width, p.cluster,
      p.min_points);
  EXPECT_FALSE(h.hit);
}

TEST(FindInBand, AFewStrayPointsAreNotAnObstacle)
{
  const auto p = params();
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.0, 0.0, p.front + p.slow_m, 0.07);
  const std::vector<pp::Point2> pts{{0.20, 0.0}, {0.32, 0.05}};  // 서로 0.10 m 넘게 떨어진 두 점
  const auto h = pp::findInBand(pts, emptyTable(), line, {}, p.front, p.half_width, p.cluster,
      p.min_points);
  EXPECT_FALSE(h.hit);
  EXPECT_EQ(h.points, 2);
}

TEST(FindInBand, ANearStrayPointDoesNotHideTheObstacleBehindIt)
{
  const auto p = params();
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.0, 0.0, p.front + p.slow_m, 0.07);
  auto pts = disc(0.30, 0.0, 0.04, 36);
  pts.push_back({0.10, 0.0});
  const auto h = pp::findInBand(pts, emptyTable(), line, {}, p.front, p.half_width, p.cluster,
      p.min_points);
  ASSERT_TRUE(h.hit);
  EXPECT_NEAR(h.distance, 0.30 - 0.04 - p.front, 0.005);
}

TEST(FindInBand, AnotherRobotIsLeftOut)
{
  const auto p = params();
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.0, 0.0, p.front + p.slow_m, 0.07);
  const auto pts = disc(0.30, 0.0, 0.06, 36);
  const std::vector<pp::Circle> peers{{0.30, 0.0, p.peer_radius}};
  const auto h = pp::findInBand(pts, emptyTable(), line, peers, p.front, p.half_width, p.cluster,
      p.min_points);
  EXPECT_FALSE(h.hit);
  EXPECT_EQ(h.points, 0);
}

TEST(FindInBand, FollowsABendInThePath)
{
  const auto p = params();
  // (0,0) -> (0.10,0) -> (0.10,0.40): 꺾인 뒤 위쪽
  std::vector<pp::Point2> path{{0.0, 0.0}, {0.05, 0.0}, {0.10, 0.0}, {0.10, 0.05}, {0.10, 0.10},
    {0.10, 0.15}, {0.10, 0.20}, {0.10, 0.25}, {0.10, 0.30}, {0.10, 0.35}, {0.10, 0.40}};
  const auto line = pp::bandLine(path, 0.0, 0.0, p.front + p.slow_m, 0.07);
  // 꺾인 뒤 경로 위의 사람은 잡고, 꺾이기 전 방향으로 곧게 앞(0.30, 0)의 사람은 잡지 않는다
  const auto on = pp::findInBand(disc(0.10, 0.25, 0.04, 36), emptyTable(), line, {}, p.front,
      p.half_width, p.cluster, p.min_points);
  EXPECT_TRUE(on.hit);
  EXPECT_NEAR(on.distance, 0.10 + 0.21 - p.front, 0.01);
  const auto off = pp::findInBand(disc(0.30, 0.0, 0.04, 36), emptyTable(), line, {}, p.front,
      p.half_width, p.cluster, p.min_points);
  EXPECT_FALSE(off.hit);
}

TEST(AlongBand, GivesTheDistanceFromTheBodyFrontOrNegativeOutside)
{
  const auto line = pp::bandLine(straight(0.0, 1.0), 0.0, 0.0, 0.34, 0.07);
  EXPECT_NEAR(pp::alongBand(line, {0.20, 0.02}, 0.04, 0.10), 0.16, 1e-9);
  EXPECT_LT(pp::alongBand(line, {0.20, 0.20}, 0.04, 0.10), 0.0);
  EXPECT_LT(pp::alongBand(line, {0.50, 0.0}, 0.04, 0.10), 0.0);
}

// ---- 이어짐 ----

TEST(ObstacleFilter, NeedsKScansAtTheSamePlace)
{
  pp::ObstacleFilter f;
  pp::BandHit h;
  h.hit = true;
  h.nearest = {0.3, 0.0};
  h.distance = 0.22;
  EXPECT_FALSE(f.update(h, 2, 0.15));
  EXPECT_TRUE(f.update(h, 2, 0.15));
  pp::BandHit none;
  EXPECT_TRUE(f.update(none, 2, 0.15));
  EXPECT_FALSE(f.update(none, 2, 0.15));
}

TEST(ObstacleFilter, AWalkingPersonStaysTheSamePlace)
{
  pp::ObstacleFilter f;
  pp::BandHit h;
  h.hit = true;
  h.nearest = {0.3, -0.10};
  EXPECT_FALSE(f.update(h, 2, 0.15));
  h.nearest = {0.3, -0.09};  // 0.1 m/s로 scan 사이 1 cm
  EXPECT_TRUE(f.update(h, 2, 0.15));
}

TEST(ObstacleFilter, JumpingPointsDoNotConfirm)
{
  pp::ObstacleFilter f;
  pp::BandHit h;
  h.hit = true;
  h.nearest = {0.3, 0.0};
  EXPECT_FALSE(f.update(h, 2, 0.15));
  h.nearest = {0.6, 0.0};
  EXPECT_FALSE(f.update(h, 2, 0.15));
}

// ---- 허용 속도 ----

TEST(SpeedCap, StopsInsideStopSlowsInsideSlowFreeOutside)
{
  const auto p = params();
  EXPECT_EQ(pp::speedCap(0.10, p), 0.0);
  EXPECT_EQ(pp::speedCap(p.stop_m, p), 0.0);
  EXPECT_TRUE(std::isinf(pp::speedCap(p.slow_m, p)));
  EXPECT_TRUE(std::isinf(pp::speedCap(0.50, p)));
  const double mid = pp::speedCap(0.5 * (p.slow_m + p.stop_m), p);
  EXPECT_NEAR(mid, 0.5 * (p.min_speed + p.max_speed), 1e-9);
  EXPECT_NEAR(pp::speedCap(p.stop_m + 1e-6, p), p.min_speed, 1e-6);
}

TEST(ApplyCap, ScalesBothSpeedsAndKeepsCurvature)
{
  EXPECT_DOUBLE_EQ(pp::applyCap({0.12, 0.6}, pp::kNoCap).v, 0.12);
  const auto s = pp::applyCap({0.12, 0.6}, 0.06);
  EXPECT_NEAR(s.v, 0.06, 1e-12);
  EXPECT_NEAR(s.w, 0.3, 1e-12);
  const auto z = pp::applyCap({0.0, 1.0}, 0.0);
  EXPECT_EQ(z.v, 0.0);
  EXPECT_EQ(z.w, 0.0);
  const auto slow = pp::applyCap({0.03, 0.2}, 0.06);
  EXPECT_DOUBLE_EQ(slow.v, 0.03);
  EXPECT_DOUBLE_EQ(slow.w, 0.2);
  const auto back = pp::applyCap({-0.10, 0.2}, 0.05);
  EXPECT_NEAR(back.v, -0.05, 1e-12);
  EXPECT_NEAR(back.w, 0.1, 1e-12);
}

// ---- 시각 ----

TEST(WaitGate, SlowsInTheSlowZoneWithoutWaiting)
{
  pp::WaitGate g;
  const auto d = g.update(0.0, true, 0.25, false, true);
  EXPECT_FALSE(d.waiting);
  EXPECT_GT(d.cap, 0.0);
  EXPECT_LT(d.cap, 0.12);
}

TEST(WaitGate, NothingInTheBandMeansNoCap)
{
  pp::WaitGate g;
  const auto d = g.update(0.0, false, 0.0, false, true);
  EXPECT_FALSE(d.waiting);
  EXPECT_TRUE(std::isinf(d.cap));
}

TEST(WaitGate, StopsInsideTheStopDistanceAndRestartsOneSecondAfterTheBandClears)
{
  pp::WaitGate g;
  auto d = g.update(0.0, true, 0.12, false, true);
  EXPECT_TRUE(d.waiting);
  EXPECT_EQ(d.cap, 0.0);
  d = g.update(3.0, true, 0.12, false, true);
  EXPECT_TRUE(d.waiting);
  EXPECT_NEAR(d.waited, 3.0, 1e-9);
  d = g.update(4.0, false, 0.0, false, true);  // 띠가 비기 시작
  EXPECT_TRUE(d.waiting);
  d = g.update(4.95, false, 0.0, false, true);
  EXPECT_TRUE(d.waiting);
  EXPECT_EQ(d.cap, 0.0);
  d = g.update(5.0, false, 0.0, false, true);
  EXPECT_FALSE(d.waiting);
  EXPECT_TRUE(std::isinf(d.cap));
}

TEST(WaitGate, KeepsWaitingWhileTheObjectIsAnywhereInTheBand)
{
  pp::WaitGate g;
  g.update(0.0, true, 0.12, false, true);
  auto d = g.update(1.0, true, 0.28, false, true);  // 물러났지만 띠 안
  EXPECT_TRUE(d.waiting);
  EXPECT_EQ(d.cap, 0.0);
  d = g.update(5.0, true, 0.28, false, true);
  EXPECT_TRUE(d.waiting);
}

TEST(WaitGate, AReturnRestartsTheClearClock)
{
  pp::WaitGate g;
  g.update(0.0, true, 0.12, false, true);
  g.update(1.0, false, 0.0, false, true);
  g.update(1.5, true, 0.20, false, true);  // 다시 들어옴
  g.update(1.6, false, 0.0, false, true);
  auto d = g.update(2.5, false, 0.0, false, true);  // 1.6부터 0.9 s
  EXPECT_TRUE(d.waiting);
  d = g.update(2.6, false, 0.0, false, true);
  EXPECT_FALSE(d.waiting);
}

TEST(WaitGate, PersonNearStopsAndHoldsLikeTheBand)
{
  pp::WaitGate g;
  auto d = g.update(0.0, false, 0.0, true, true);
  EXPECT_TRUE(d.waiting);
  EXPECT_EQ(d.cap, 0.0);
  d = g.update(2.0, false, 0.0, false, true);
  EXPECT_TRUE(d.waiting);
  d = g.update(3.0, false, 0.0, false, true);
  EXPECT_FALSE(d.waiting);
}

TEST(WaitGate, LostSensingStopsWithoutCallingItAWait)
{
  pp::WaitGate g;
  auto d = g.update(0.0, false, 0.0, false, false);
  EXPECT_EQ(d.cap, 0.0);
  EXPECT_TRUE(d.blind);
  EXPECT_FALSE(d.waiting);
  d = g.update(0.1, false, 0.0, false, true);
  EXPECT_FALSE(d.blind);
  EXPECT_TRUE(std::isinf(d.cap));
}

TEST(WaitGate, LostSensingDuringAWaitDoesNotCountAsClear)
{
  pp::WaitGate g;
  g.update(0.0, true, 0.12, false, true);
  g.update(1.0, false, 0.0, false, true);  // 비기 시작
  auto d = g.update(1.5, false, 0.0, false, false);  // scan 끊김
  EXPECT_TRUE(d.waiting);
  EXPECT_EQ(d.cap, 0.0);
  d = g.update(2.2, false, 0.0, false, true);  // 다시 옴: 시계는 여기서 다시
  EXPECT_TRUE(d.waiting);
  d = g.update(3.2, false, 0.0, false, true);
  EXPECT_FALSE(d.waiting);
}

TEST(WaitGate, ResetForgetsTheWait)
{
  pp::WaitGate g;
  g.update(0.0, true, 0.12, false, true);
  g.reset();
  EXPECT_FALSE(g.waiting());
  const auto d = g.update(0.1, false, 0.0, false, true);
  EXPECT_FALSE(d.waiting);
}

// ---- 기다림 고정 띠의 둘레 검사(12-05 Gazebo 실패: 기다리는 동안 경로가 사람을 비켜 가게 바뀜) ----
TEST(FindAround, APersonInsideTheRadiusIsFoundWhereverItIs)
{
  // 띠 밖(옆) 사람: 중심 (0.12, 0.15), 로봇 중심에서 가까운 면 약 0.15 m
  const auto h = pp::findAround(disc(0.12, 0.15, 0.04, 24), emptyTable(), {0.0, 0.0}, 0.27, {},
      0.10, 3);
  EXPECT_TRUE(h.hit);
  EXPECT_GE(h.cluster, 3);
  EXPECT_NEAR(h.distance, std::hypot(0.12, 0.15) - 0.04, 0.01);
}

TEST(FindAround, APersonOutsideTheRadiusIsNotFound)
{
  // 남쪽 틈으로 돌아간 사람(12-05 판: 로봇 (0.903, 0.570), 사람 (1.139, 0.31))
  pp::NearTable t;
  t.build(300, 150, 0.01, 0.0, 0.0, std::vector<std::int8_t>(300 * 150, 0), 0.05, 65);
  const auto h = pp::findAround(disc(1.139, 0.31, 0.04, 24), t, {0.903, 0.570}, 0.27, {}, 0.10, 3);
  EXPECT_FALSE(h.hit);
  EXPECT_EQ(h.points, 0);
}

TEST(FindAround, MapPointsAnotherRobotAndStrayPointsAreLeftOut)
{
  pp::NearTable t;
  std::vector<std::int8_t> data(200 * 100, 0);
  data[50 * 200 + 65] = 100;  // 칸 (65, 50) = (0.15, 0.0) 언저리가 막혔다
  t.build(200, 100, 0.01, -0.5, -0.5, data, 0.05, 65);
  EXPECT_FALSE(pp::findAround(disc(0.155, 0.005, 0.02, 12), t, {0.0, 0.0}, 0.27, {}, 0.10, 3).hit);
  const std::vector<pp::Circle> peers{{0.0, 0.18, 0.15}};
  EXPECT_FALSE(pp::findAround(disc(0.0, 0.18, 0.04, 24), emptyTable(), {0.0, 0.0}, 0.27, peers,
      0.10, 3).hit);
  const std::vector<pp::Point2> stray{{0.10, 0.0}, {0.0, -0.15}};
  EXPECT_FALSE(pp::findAround(stray, emptyTable(), {0.0, 0.0}, 0.27, {}, 0.10, 3).hit);
}

// ---- 감지 상태 기록의 문자열 이스케이프(12-05 Codex: ctl 이름을 그대로 넣었다) ----
TEST(JsonEscape, QuotesBackslashesAndControlCharactersAreEscaped)
{
  EXPECT_EQ(pp::jsonEscape("FollowPath"), "FollowPath");
  EXPECT_EQ(pp::jsonEscape("a\"b\\c"), "a\\\"b\\\\c");
  EXPECT_EQ(pp::jsonEscape(std::string("x\n\t\x01\x1f", 5) + std::string(1, '\0')),
    "x\\u000a\\u0009\\u0001\\u001f\\u0000");
  EXPECT_EQ(pp::jsonEscape("\x20~"), " ~");  // 0x20부터는 그대로
}

// ---- 둘레 검사의 앞쪽 판(12-06, resume_clear_ahead): 띠 앞쪽 · 경로 가까이의 점만 센다 ----
namespace
{
// 로봇 (0, 0)에서 +x로 가는 띠(0.34 m)
const std::vector<pp::Point2> kAheadLine{{0.0, 0.0}, {0.34, 0.0}};
}  // namespace

TEST(FindAroundAhead, APersonBesideThePathWithinTheRadiusIsNotCounted)
{
  // 12-05 p_pass 반복 5 꼴: 옆(가로 0.24 m, 가까운 면 0.20 m)에 선 사람. 반경 0.27 m 안이다
  const auto pts = disc(0.12, 0.24, 0.04, 24);
  ASSERT_TRUE(pp::findAround(pts, emptyTable(), {0.0, 0.0}, 0.27, {}, 0.10, 3).hit);
  const auto h = pp::findAroundAhead(pts, emptyTable(), {0.0, 0.0}, 0.27, {kAheadLine}, 0.12, {},
      0.10, 3);
  EXPECT_FALSE(h.hit);
  EXPECT_EQ(h.points, 0);
}

TEST(FindAroundAhead, APersonBehindTheRobotIsNotCounted)
{
  const auto pts = disc(-0.15, 0.0, 0.04, 24);
  ASSERT_TRUE(pp::findAround(pts, emptyTable(), {0.0, 0.0}, 0.27, {}, 0.10, 3).hit);
  EXPECT_FALSE(pp::findAroundAhead(pts, emptyTable(), {0.0, 0.0}, 0.27, {kAheadLine}, 0.12, {},
      0.10, 3).hit);
}

TEST(FindAroundAhead, APersonAheadCloseToThePathIsCounted)
{
  // 띠 바로 옆(가로 0.15 m, 가까운 면 0.11 m): 가로 0.12 m 안의 점이 있다
  const auto h = pp::findAroundAhead(disc(0.12, 0.15, 0.04, 24), emptyTable(), {0.0, 0.0}, 0.27,
      {kAheadLine}, 0.12, {}, 0.10, 3);
  EXPECT_TRUE(h.hit);
  EXPECT_NEAR(h.distance, std::hypot(0.12, 0.15) - 0.04, 0.01);
  // 띠 위 앞쪽 사람
  EXPECT_TRUE(pp::findAroundAhead(disc(0.20, 0.0, 0.04, 24), emptyTable(), {0.0, 0.0}, 0.27,
      {kAheadLine}, 0.12, {}, 0.10, 3).hit);
  // 띠 위지만 반경 밖
  EXPECT_FALSE(pp::findAroundAhead(disc(0.33, 0.0, 0.04, 24), emptyTable(), {0.0, 0.0}, 0.27,
      {kAheadLine}, 0.12, {}, 0.10, 3).hit);
}

TEST(FindAroundAhead, AnyOfTheLinesCountsAndNoLineCountsNothing)
{
  // 고정 띠(+x)와 지금 띠(-y): 남쪽 띠 위의 사람은 둘째 띠로 센다
  const std::vector<pp::Point2> south{{0.0, 0.0}, {0.0, -0.34}};
  const auto pts = disc(0.0, -0.20, 0.04, 24);
  EXPECT_FALSE(pp::findAroundAhead(pts, emptyTable(), {0.0, 0.0}, 0.27, {kAheadLine}, 0.12, {},
      0.10, 3).hit);
  EXPECT_TRUE(pp::findAroundAhead(pts, emptyTable(), {0.0, 0.0}, 0.27, {kAheadLine, south}, 0.12,
      {}, 0.10, 3).hit);
  EXPECT_FALSE(pp::findAroundAhead(pts, emptyTable(), {0.0, 0.0}, 0.27, {}, 0.12, {}, 0.10,
      3).hit);
}
