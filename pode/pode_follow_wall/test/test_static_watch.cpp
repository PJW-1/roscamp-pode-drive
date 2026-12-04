// static_watch 계산부 시험(TT-75, 설계 docs/design_cleaner_static_obstacle_2026-12-03.md 2 · 3.3절)
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <vector>

#include "pode_follow_wall/static_watch.hpp"

using pode_follow_wall::BandHit;
using pode_follow_wall::NearTable;
using pode_follow_wall::ObstacleFilter;
using pode_follow_wall::Point2;
using pode_follow_wall::Pose2;
using pode_follow_wall::ProgressState;
using pode_follow_wall::ProgressWatch;
using pode_follow_wall::StaticWatchParams;

namespace
{

// 칸 0.01 m, 300 x 300, 가로 벽 칸 줄 [row, row + 3)
nav_msgs::msg::OccupancyGrid wallMap(double wall_y)
{
  nav_msgs::msg::OccupancyGrid g;
  g.header.frame_id = "map";
  g.info.resolution = 0.01;
  g.info.width = 300;
  g.info.height = 300;
  g.info.origin.orientation.w = 1.0;
  g.data.assign(300 * 300, 0);
  const int row = static_cast<int>(std::lround(wall_y / 0.01));
  for (int r = row; r < row + 3; ++r) {
    for (int c = 0; c < 300; ++c) {
      g.data[r * 300 + c] = 100;
    }
  }
  return g;
}

nav_msgs::msg::Path line(double x0, double x1, double y)
{
  nav_msgs::msg::Path p;
  p.header.frame_id = "map";
  for (double x = x0; x <= x1 + 1e-9; x += 0.05) {
    geometry_msgs::msg::PoseStamped s;
    s.header.frame_id = "map";
    s.pose.position.x = x;
    s.pose.position.y = y;
    s.pose.orientation.w = 1.0;
    p.poses.push_back(s);
  }
  return p;
}

double length(const std::vector<Point2> & pts)
{
  double s = 0.0;
  for (std::size_t i = 1; i < pts.size(); ++i) {
    s += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  }
  return s;
}

// 경로 앞 x0에 0.08 m 상자의 가까운 면(점 n개)
std::vector<Point2> boxFace(double x0, double y, int n = 9)
{
  std::vector<Point2> pts;
  for (int i = 0; i < n; ++i) {
    pts.push_back({x0, y - 0.04 + 0.08 * i / (n - 1)});
  }
  return pts;
}

}  // namespace

// ---- 지도 표: tau 안에 막힌 칸이 있는가 ----
TEST(NearTable, MarksCellsWithinTheRadiusOfOccupiedCells)
{
  NearTable t;
  EXPECT_FALSE(t.ready());
  t.build(wallMap(1.0), 0.05, 65);
  ASSERT_TRUE(t.ready());
  EXPECT_TRUE(t.near(1.5, 1.005));
  EXPECT_TRUE(t.near(1.5, 0.96));   // 벽 칸 아래 면(1.00)에서 4 cm
  EXPECT_FALSE(t.near(1.5, 0.94));  // 6 cm
  EXPECT_TRUE(t.near(1.5, 1.07));   // 벽 칸 위 면(1.03)에서 4 cm
  EXPECT_FALSE(t.near(1.5, 1.09));
  EXPECT_FALSE(t.near(-1.0, 1.0));  // 지도 밖
}

// ---- 띠 꺾은선: 로봇 투영점부터, 경로 끝 너머로는 extra까지 ----
TEST(BandLine, FollowsTheRestOfThePathFromTheRobot)
{
  const auto p = line(1.0, 2.0, 0.5);
  const auto b = pode_follow_wall::bandLine(p, 4, 1.21, 0.52, 0.34, 0.07);
  ASSERT_GE(b.size(), 2u);
  EXPECT_NEAR(b.front().x, 1.21, 1e-9);
  EXPECT_NEAR(b.front().y, 0.5, 1e-9);
  EXPECT_NEAR(length(b), 0.34, 1e-9);
  EXPECT_NEAR(b.back().x, 1.55, 1e-9);
}

TEST(BandLine, ReachesPastThePathEndByExtraOnly)
{
  const auto p = line(1.0, 2.0, 0.5);
  const auto b = pode_follow_wall::bandLine(p, 19, 1.98, 0.5, 0.34, 0.07);
  EXPECT_NEAR(length(b), 0.02 + 0.07, 1e-9);
  EXPECT_NEAR(b.back().x, 2.07, 1e-9);
  // 경로 끝에 서 있어도 앞 0.07 m는 본다
  const auto at_end = pode_follow_wall::bandLine(p, 20, 2.0, 0.5, 0.34, 0.07);
  EXPECT_NEAR(length(at_end), 0.07, 1e-9);
}

// ---- 띠 안의 지도에 없는 점 ----
class BandTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    table_.build(wallMap(0.6), 0.05, 65);  // 벽 면 y 0.60(경로 y 0.5에서 0.10)
    band_ = pode_follow_wall::bandLine(line(1.0, 2.0, 0.5), 2, 1.1, 0.5, 0.34, 0.07);
  }
  BandHit find(const std::vector<Point2> & pts)
  {
    return pode_follow_wall::findInBand(pts, table_, band_, 0.04, 0.076, 0.10, 5);
  }
  NearTable table_;
  std::vector<Point2> band_;
};

TEST_F(BandTest, ABoxOnThePathIsAHitAtItsDistanceFromTheBodyFront)
{
  const auto h = find(boxFace(1.30, 0.5));
  EXPECT_TRUE(h.hit);
  EXPECT_EQ(h.cluster, 9);
  EXPECT_NEAR(h.distance, 1.30 - 1.1 - 0.04, 1e-9);
  EXPECT_NEAR(h.nearest.x, 1.30, 1e-9);
}

TEST_F(BandTest, MapPointsOutsidePointsAndFewPointsAreNotHits)
{
  std::vector<Point2> wall;
  for (int i = 0; i < 40; ++i) {
    wall.push_back({1.1 + 0.01 * i, 0.57});  // 지도 벽에서 3 cm: 지도에 있는 점
  }
  EXPECT_FALSE(find(wall).hit);
  EXPECT_FALSE(find(boxFace(1.30, 0.62)).hit);  // 옆으로 띠 밖
  EXPECT_FALSE(find(boxFace(1.60, 0.5)).hit);  // 앞으로 띠(0.34 m) 밖
  EXPECT_FALSE(find(boxFace(1.30, 0.5, 4)).hit);  // 점 4개
  // 흩어진 점 다섯(덩어리 0.10 m 안에 다 모이지 않음)
  EXPECT_FALSE(find({{1.15, 0.5}, {1.27, 0.5}, {1.39, 0.5}, {1.41, 0.45}, {1.42, 0.55}}).hit);
}

TEST_F(BandTest, ALonePointInFrontDoesNotHideTheBoxBehindIt)
{
  // 상자보다 12 cm 앞의 고립 잡음 점 하나: 경로를 따라 처음으로 min_points를 채우는 덩어리가 장애물이다
  auto pts = boxFace(1.30, 0.5);
  pts.push_back({1.18, 0.5});
  const auto h = find(pts);
  EXPECT_TRUE(h.hit);
  EXPECT_EQ(h.points, 10);
  EXPECT_EQ(h.cluster, 9);
  EXPECT_NEAR(h.nearest.x, 1.30, 1e-9);
  EXPECT_NEAR(h.distance, 1.30 - 1.1 - 0.04, 1e-9);
}

TEST_F(BandTest, OfTwoBoxesTheNearerOneIsTheObstacle)
{
  auto pts = boxFace(1.36, 0.5);
  const auto near = boxFace(1.22, 0.5);
  pts.insert(pts.end(), near.begin(), near.end());
  const auto h = find(pts);
  EXPECT_TRUE(h.hit);
  EXPECT_NEAR(h.nearest.x, 1.22, 1e-9);
  EXPECT_NEAR(h.distance, 1.22 - 1.1 - 0.04, 1e-9);
}

TEST_F(BandTest, APointPastThePathEndWithinTheExtensionIsAHit)
{
  const auto b = pode_follow_wall::bandLine(line(1.0, 2.0, 0.5), 19, 1.98, 0.5, 0.34, 0.07);
  auto h = pode_follow_wall::findInBand(boxFace(2.04, 0.5), table_, b, 0.04, 0.076, 0.10, 5);
  EXPECT_TRUE(h.hit);
  EXPECT_NEAR(h.distance, 2.04 - 1.98 - 0.04, 1e-9);
  h = pode_follow_wall::findInBand(boxFace(2.09, 0.5), table_, b, 0.04, 0.076, 0.10, 5);
  EXPECT_FALSE(h.hit);
}

// ---- 감속 ----
TEST(SpeedCap, StopsAtTheStopDistanceAndReachesFullSpeedNearTwentyCentimetres)
{
  EXPECT_DOUBLE_EQ(pode_follow_wall::speedCap(0.06, 0.05, 0.06), 0.0);
  EXPECT_DOUBLE_EQ(pode_follow_wall::speedCap(0.03, 0.05, 0.06), 0.0);
  EXPECT_NEAR(pode_follow_wall::speedCap(0.204, 0.05, 0.06), 0.12, 1e-3);
  EXPECT_LT(pode_follow_wall::speedCap(0.10, 0.05, 0.06),
    pode_follow_wall::speedCap(0.15, 0.05, 0.06));
}

TEST(Wall, TheWallErrorMovesThePoseAwayFromTheWall)
{
  pode_follow_wall::WallMeasurement m;
  m.valid = true;
  m.error = 0.03;  // 실제 벽이 3 cm 더 멀다
  m.measured.nx = 0.0;
  m.measured.ny = 1.0;  // 몸 왼쪽 벽
  const Pose2 p = pode_follow_wall::wallFixedPose({1.0, 2.0, M_PI / 2}, m);
  EXPECT_NEAR(p.x, 1.03, 1e-9);  // 몸 왼쪽은 지도 -x
  EXPECT_NEAR(p.y, 2.0, 1e-9);
  m.valid = false;
  const Pose2 q = pode_follow_wall::wallFixedPose({1.0, 2.0, 0.0}, m);
  EXPECT_DOUBLE_EQ(q.x, 1.0);
  EXPECT_DOUBLE_EQ(q.y, 2.0);
}

// ---- 이어짐: 같은 자리에서 k번 ----
TEST(ObstacleFilter, NeedsKHitsAtTheSamePlaceAndKMissesToClear)
{
  ObstacleFilter f;
  BandHit h;
  h.hit = true;
  h.nearest = {1.0, 1.0};
  EXPECT_FALSE(f.update(h, 2, 0.10));
  h.nearest = {1.3, 1.0};  // 자리가 튀었다
  EXPECT_FALSE(f.update(h, 2, 0.10));
  h.nearest = {1.31, 1.0};
  EXPECT_TRUE(f.update(h, 2, 0.10));
  BandHit miss;
  EXPECT_TRUE(f.update(miss, 2, 0.10));
  EXPECT_TRUE(f.update(h, 2, 0.10));
  EXPECT_TRUE(f.update(miss, 2, 0.10));
  EXPECT_FALSE(f.update(miss, 2, 0.10));
}

namespace
{

BandHit hitAt(double x, double distance)
{
  BandHit h;
  h.hit = true;
  h.nearest = {x, 1.0};
  h.distance = distance;
  return h;
}

}  // namespace

TEST(ObstacleFilter, AFarClusterSeenOnceDoesNotLiftTheLimitOfTheNearerObstacle)
{
  // 가까운 물체 앞에 섰다(거리 0.02 m, 허용 속도 0)
  ObstacleFilter f;
  f.update(hitAt(1.0, 0.02), 2, 0.10);
  ASSERT_TRUE(f.update(hitAt(1.0, 0.02), 2, 0.10));
  ASSERT_DOUBLE_EQ(pode_follow_wall::speedCap(f.last().distance, 0.05, 0.06), 0.0);
  // 다른 자리의 먼 덩어리가 한 번 잡혀도 가까운 쪽을 쓴다
  EXPECT_TRUE(f.update(hitAt(1.3, 0.26), 2, 0.10));
  EXPECT_DOUBLE_EQ(f.last().distance, 0.02);
  EXPECT_NEAR(f.last().nearest.x, 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(pode_follow_wall::speedCap(f.last().distance, 0.05, 0.06), 0.0);
  // 새 자리가 k번 이어지면 그 자리를 쓴다
  EXPECT_TRUE(f.update(hitAt(1.31, 0.25), 2, 0.10));
  EXPECT_DOUBLE_EQ(f.last().distance, 0.25);
  EXPECT_NEAR(f.last().nearest.x, 1.31, 1e-12);
}

TEST(ObstacleFilter, TheKeptDistanceShrinksWithTheTravelSinceItsHit)
{
  ObstacleFilter f;
  f.update(hitAt(1.0, 0.10), 2, 0.10);
  ASSERT_TRUE(f.update(hitAt(1.0, 0.10), 2, 0.10));
  f.advance(0.05);
  EXPECT_DOUBLE_EQ(f.last().distance, 0.05);
  // 다른 자리의 0.08 m는 간 만큼 줄인 0.05 m보다 멀다
  f.update(hitAt(1.3, 0.08), 2, 0.10);
  EXPECT_DOUBLE_EQ(f.last().distance, 0.05);
  f.advance(0.2);
  EXPECT_DOUBLE_EQ(f.last().distance, 0.0);
}

TEST(ObstacleFilter, ANearerClusterAndTheSamePlaceAreTakenAtOnce)
{
  ObstacleFilter f;
  f.update(hitAt(1.3, 0.20), 2, 0.10);
  ASSERT_TRUE(f.update(hitAt(1.3, 0.18), 2, 0.10));
  EXPECT_DOUBLE_EQ(f.last().distance, 0.18);
  // 같은 자리가 다가오면 바로 따른다
  f.update(hitAt(1.31, 0.15), 2, 0.10);
  EXPECT_DOUBLE_EQ(f.last().distance, 0.15);
  // 다른 자리라도 더 가까우면 바로 쓴다
  f.update(hitAt(1.0, 0.05), 2, 0.10);
  EXPECT_DOUBLE_EQ(f.last().distance, 0.05);
}

// ---- 끼임: odom 이동과 scan 변화의 비율 ----
namespace
{

// 2.0 x 1.5 m 방 안 자세에서 본 scan(빔 360개)
std::vector<float> roomScan(double x, double y, double yaw, std::mt19937 & rng, double sigma)
{
  std::normal_distribution<double> noise(0.0, sigma);
  std::vector<float> r;
  for (int i = 0; i < 360; ++i) {
    const double a = yaw - M_PI + i * 2.0 * M_PI / 360.0;
    const double c = std::cos(a), s = std::sin(a);
    double best = std::numeric_limits<double>::infinity();
    if (c > 1e-9) {best = std::min(best, (2.0 - x) / c);}
    if (c < -1e-9) {best = std::min(best, -x / c);}
    if (s > 1e-9) {best = std::min(best, (1.5 - y) / s);}
    if (s < -1e-9) {best = std::min(best, -y / s);}
    r.push_back(static_cast<float>(best + noise(rng)));
  }
  return r;
}

struct Drive
{
  double v;  // odom이 말하는 속도
  double true_v;  // 실제 속도
  double w{0.0};
};

// dt 0.05 s 주기, scan 0.1 s. 끝까지 돌며 처음 의심 · 진행 없음 시각을 적는다
struct Seen
{
  double suspect{-1.0};
  double no_progress{-1.0};
  ProgressState last;
};

Seen run(ProgressWatch & pw, double seconds, const std::function<Drive(double)> & drive,
  unsigned seed = 1)
{
  std::mt19937 rng(seed);
  Seen seen;
  double x = 0.5, y = 0.75, yaw = 0.0;
  for (int k = 0; k * 0.05 <= seconds + 1e-9; ++k) {
    const double t = k * 0.05;
    const Drive d = drive(t);
    pw.addOdom(t, d.v, d.w, 0.05);
    x += d.true_v * 0.05;
    if (k % 2 == 0) {
      pw.addScan(t, roomScan(x, y, yaw, rng, 0.02), 0.05, 12.0);
    }
    seen.last = pw.evaluate(t);
    if (seen.last.suspect && seen.suspect < 0) {seen.suspect = t;}
    if (seen.last.no_progress && seen.no_progress < 0) {seen.no_progress = t;}
  }
  return seen;
}

}  // namespace

TEST(ProgressWatch, DefaultsMatchTheDesign)
{
  const StaticWatchParams p;
  EXPECT_FALSE(p.enabled);
  EXPECT_TRUE(p.detect);
  EXPECT_TRUE(p.progress);
  EXPECT_DOUBLE_EQ(p.window, 3.0);
  EXPECT_DOUBLE_EQ(p.ratio, 0.3);
  EXPECT_DOUBLE_EQ(p.travel_min, 0.06);
  EXPECT_DOUBLE_EQ(p.hold, 1.0);
  EXPECT_DOUBLE_EQ(p.front, 0.04);
  EXPECT_DOUBLE_EQ(p.end_margin, 0.03);
}

TEST(ProgressWatch, WheelsSpinningAtFullSpeedWhileStandingIsNoProgress)
{
  ProgressWatch pw{StaticWatchParams{}};
  const auto s = run(pw, 6.0, [](double) {return Drive{0.12, 0.0};});
  ASSERT_GT(s.suspect, 0.0);
  EXPECT_LE(s.suspect, 3.3);
  EXPECT_NEAR(s.no_progress - s.suspect, 1.0, 0.06);
  EXPECT_TRUE(s.last.no_progress);
}

// 3 s 창에 odom이 travel_min(0.06 m) 넘게 가는 헛돎만 잡는다: 0.025 m/s면 0.075 m
TEST(ProgressWatch, SlipAboveTheTravelFloorIsCaught)
{
  for (double v : {0.04, 0.025}) {
    ProgressWatch pw{StaticWatchParams{}};
    const auto s = run(pw, 8.0, [v](double) {return Drive{v, 0.0};});
    EXPECT_GT(s.no_progress, 0.0) << v;
  }
}

// 한계(설계 3.3절): 0.02 m/s 밑 헛돎은 3 s 창에 0.06 m를 못 채워 잡지 못한다
TEST(ProgressWatch, SlipBelowTheTravelFloorIsNotCaught)
{
  ProgressWatch pw{StaticWatchParams{}};
  const auto s = run(pw, 8.0, [](double) {return Drive{0.015, 0.0};});
  EXPECT_LT(s.suspect, 0.0);
  EXPECT_LT(s.no_progress, 0.0);
}

TEST(ProgressWatch, SlowingDownWhileStuckIsCaught)
{
  ProgressWatch pw{StaticWatchParams{}};
  const auto s = run(pw, 8.0, [](double t) {return Drive{std::max(0.03, 0.12 - 0.04 * t), 0.0};});
  EXPECT_GT(s.no_progress, 0.0);
}

TEST(ProgressWatch, RealMotionIsNotSuspected)
{
  for (double v : {0.12, 0.04, 0.02}) {
    for (unsigned seed : {1u, 2u, 3u}) {
      ProgressWatch pw{StaticWatchParams{}};
      const auto s = run(pw, 8.0, [v](double) {return Drive{v, v};}, seed);
      EXPECT_LT(s.suspect, 0.0) << v << " seed " << seed;
    }
  }
}

TEST(ProgressWatch, StandingStillIsNotSuspected)
{
  ProgressWatch pw{StaticWatchParams{}};
  const auto s = run(pw, 8.0, [](double) {return Drive{0.0, 0.0};});
  EXPECT_LT(s.suspect, 0.0);
}

TEST(ProgressWatch, NotReadyBeforeTheWindowIsFull)
{
  ProgressWatch pw{StaticWatchParams{}};
  const auto s = run(pw, 2.5, [](double) {return Drive{0.12, 0.0};});
  EXPECT_LT(s.suspect, 0.0);
  EXPECT_FALSE(s.last.ready);
}

TEST(ProgressWatch, AStopAfterTheSuspicionStillConfirmsFromTheFrozenTravel)
{
  // 의심되면 controller가 바퀴를 세운다: odom이 0이 되어도 hold 뒤 진행 없음이다
  ProgressWatch pw{StaticWatchParams{}};
  double first = -1.0;
  const auto s = run(pw, 6.0, [&](double t) {
        if (first < 0.0 && pw.evaluate(t).suspect) {first = t;}
        return Drive{first < 0.0 ? 0.04 : 0.0, 0.0};
      });
  EXPECT_GT(s.no_progress, 0.0);
}

TEST(ProgressWatch, NoProgressStaysUntilTheLatchIsCleared)
{
  ProgressWatch pw{StaticWatchParams{}};
  auto s = run(pw, 6.0, [](double) {return Drive{0.12, 0.0};});
  ASSERT_TRUE(s.last.no_progress);
  EXPECT_TRUE(pw.evaluate(6.5).no_progress);
  pw.clearLatch();
  EXPECT_FALSE(pw.evaluate(6.5).no_progress);
}

TEST(ProgressWatch, TurningInPlaceWithoutTheScanTurningIsSuspected)
{
  ProgressWatch pw{StaticWatchParams{}};
  const auto s = run(pw, 6.0, [](double) {return Drive{0.0, 0.0, 0.5};});
  EXPECT_GT(s.suspect, 0.0);
}

// ---- 끼임 match 방식(12-05, 설계 docs/design_cleaner_stall_2026-12-05.md) ----
using pode_follow_wall::MatchVotes;
using pode_follow_wall::MatchWatch;
using pode_follow_wall::matchVotes;

namespace
{

struct Wall
{
  double x0, y0, x1, y1;
};

// v7 경기장 크기 방(2.28 x 1.28 m)
const std::vector<Wall> kArena{{0.0, 0.0, 2.28, 0.0}, {2.28, 0.0, 2.28, 1.28},
  {2.28, 1.28, 0.0, 1.28}, {0.0, 1.28, 0.0, 0.0}};
// Gazebo와 같은 라이다 장착: 몸 중심 뒤 1.7 cm, 뒤를 본다
const Pose2 kLaser{-0.017, 0.0, M_PI};

// 참 자세에서 본 scan(빔 640개, -pi부터). 12 m 밖은 inf, 잡음 sigma
std::vector<float> wallScan(
  const Pose2 & body, const std::vector<Wall> & walls, std::mt19937 & rng, double sigma)
{
  std::normal_distribution<double> noise(0.0, sigma);
  const double c = std::cos(body.yaw), s = std::sin(body.yaw);
  const double lx = body.x + c * kLaser.x - s * kLaser.y;
  const double ly = body.y + s * kLaser.x + c * kLaser.y;
  std::vector<float> r;
  for (int i = 0; i < 640; ++i) {
    const double th = body.yaw + kLaser.yaw - M_PI + i * 2.0 * M_PI / 640.0;
    const double dx = std::cos(th), dy = std::sin(th);
    double best = std::numeric_limits<double>::infinity();
    for (const auto & g : walls) {
      const double ex = g.x1 - g.x0, ey = g.y1 - g.y0;
      const double den = dx * ey - dy * ex;
      if (std::abs(den) < 1e-12) {continue;}
      const double t = ((g.x0 - lx) * ey - (g.y0 - ly) * ex) / den;
      const double u = ((g.x0 - lx) * dy - (g.y0 - ly) * dx) / den;
      if (t > 0.0 && u >= 0.0 && u <= 1.0) {best = std::min(best, t);}
    }
    r.push_back(static_cast<float>(best <= 12.0 ? best + noise(rng) : INFINITY));
  }
  return r;
}

// odom이 말하는 속도(v, w)와 실제 속도
struct Motion
{
  double v, w, true_v, true_w;
};

struct MatchSeen
{
  double suspect{-1.0};
  double no_progress{-1.0};
  ProgressState last;
  int max_stay{0};
};

// dt 0.05 s 주기, scan 0.1 s. stop_on_suspect면 의심부터 odom · 실제 모두 0(FollowWall이 세움)
MatchSeen runMatch(
  MatchWatch & mw, Pose2 body, double seconds, const std::function<Motion(double)> & motion,
  const std::vector<Wall> & walls = kArena, bool stop_on_suspect = false, unsigned seed = 1,
  double sigma = 0.01,
  const std::function<std::vector<Wall>(double)> & extra = nullptr)
{
  std::mt19937 rng(seed);
  MatchSeen seen;
  for (int k = 0; k * 0.05 <= seconds + 1e-9; ++k) {
    const double t = k * 0.05;
    Motion m = motion(t);
    if (stop_on_suspect && seen.suspect >= 0.0) {m = {0.0, 0.0, 0.0, 0.0};}
    mw.addOdom(t, m.v, m.w, 0.05);
    body.x += m.true_v * std::cos(body.yaw) * 0.05;
    body.y += m.true_v * std::sin(body.yaw) * 0.05;
    body.yaw += m.true_w * 0.05;
    if (k % 2 == 0) {
      auto all = walls;
      if (extra) {
        const auto more = extra(t);
        all.insert(all.end(), more.begin(), more.end());
      }
      mw.addScan(t, wallScan(body, all, rng, sigma), -M_PI, 2.0 * M_PI / 640.0, 0.05, 12.0,
        kLaser);
    }
    seen.last = mw.evaluate(t);
    seen.max_stay = std::max(seen.max_stay, seen.last.stay_votes);
    if (seen.last.suspect && seen.suspect < 0) {seen.suspect = t;}
    if (seen.last.no_progress && seen.no_progress < 0) {seen.no_progress = t;}
  }
  return seen;
}

StaticWatchParams matchParams()
{
  StaticWatchParams p;
  p.progress_mode = "match";
  return p;
}

}  // namespace

TEST(MatchWatch, DefaultsKeepTheOldMode)
{
  const StaticWatchParams p;
  EXPECT_EQ(p.progress_mode, "scan_change");
  EXPECT_DOUBLE_EQ(p.match_range, 3.0);
  EXPECT_DOUBLE_EQ(p.match_inlier, 0.03);
  EXPECT_DOUBLE_EQ(p.match_margin, 0.02);
  EXPECT_EQ(p.match_votes, 15);
  EXPECT_DOUBLE_EQ(p.match_stay, 0.8);
}

TEST(MatchVotes, TheSameScanVotesStayAndAMovedScanVotesMove)
{
  std::mt19937 rng(3);
  const Pose2 a{0.6, 0.4, 0.3}, b{0.8, 0.45, 0.5};
  const auto ra = wallScan(a, kArena, rng, 0.01);
  const auto ra2 = wallScan(a, kArena, rng, 0.01);
  const auto rb = wallScan(b, kArena, rng, 0.01);
  // 처음 몸 틀에서 본 끝 몸 자세
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  const Pose2 rel{c * (b.x - a.x) + s * (b.y - a.y), -s * (b.x - a.x) + c * (b.y - a.y),
    b.yaw - a.yaw};
  const double inc = 2.0 * M_PI / 640.0;
  const MatchVotes still = matchVotes(ra, ra2, -M_PI, inc, kLaser, rel, 0.03, 0.02);
  EXPECT_GT(still.stay, 200);
  EXPECT_LT(still.move, 20);
  const MatchVotes moved = matchVotes(ra, rb, -M_PI, inc, kLaser, rel, 0.03, 0.02);
  EXPECT_GT(moved.move, 200);
  EXPECT_LT(moved.stay, 20);
}

TEST(MatchVotes, BeamsOnWallsParallelToTheMotionDoNotVote)
{
  // 끝이 보이지 않는 복도(벽 둘만): 복도를 따라 움직여도 서 있어도 표가 거의 없다(모름)
  const std::vector<Wall> corridor{{-50.0, 0.0, 50.0, 0.0}, {-50.0, 0.3, 50.0, 0.3}};
  std::mt19937 rng(5);
  const Pose2 a{0.0, 0.1, 0.0}, b{0.2, 0.1, 0.0};
  const auto ra = wallScan(a, corridor, rng, 0.003);
  const auto ra2 = wallScan(a, corridor, rng, 0.003);
  const auto rb = wallScan(b, corridor, rng, 0.003);
  // 3 m 밖은 쓰지 않는다(MatchWatch가 addScan에서 거르는 것과 같게)
  auto cut = [](std::vector<float> r) {
      for (auto & x : r) {if (!(x <= 3.0f)) {x = NAN;}}
      return r;
    };
  const double inc = 2.0 * M_PI / 640.0;
  const Pose2 rel{0.2, 0.0, 0.0};
  const MatchVotes m = matchVotes(cut(ra), cut(rb), -M_PI, inc, kLaser, rel, 0.03, 0.02);
  const MatchVotes s = matchVotes(cut(ra), cut(ra2), -M_PI, inc, kLaser, rel, 0.03, 0.02);
  EXPECT_LT(m.stay + m.move, 15);
  EXPECT_LT(s.stay + s.move, 15);
}

TEST(MatchWatch, WheelsSpinningWhileStandingIsSuspectedThenNoProgress)
{
  MatchWatch mw{matchParams()};
  const auto s = runMatch(mw, {1.0, 0.5, 0.0}, 6.0, [](double) {return Motion{0.12, 0.0, 0.0, 0.0};});
  ASSERT_GT(s.suspect, 0.0);
  EXPECT_LE(s.suspect, 3.3);
  EXPECT_NEAR(s.no_progress - s.suspect, 1.0, 0.06);
  EXPECT_TRUE(s.last.no_progress);
}

TEST(MatchWatch, AStopRightAfterTheSuspicionStillConfirms)
{
  // FollowWall은 의심부터 바퀴를 세운다: odom이 멈춰도 묶어 둔 처음 scan으로 hold 뒤 진행 없음
  MatchWatch mw{matchParams()};
  const auto s = runMatch(mw, {1.0, 0.5, 0.0}, 6.0,
      [](double) {return Motion{0.12, 0.0, 0.0, 0.0};}, kArena, true);
  ASSERT_GT(s.suspect, 0.0);
  EXPECT_GT(s.no_progress, 0.0);
}

TEST(MatchWatch, DrivingAlongAWallOneToThreeCentimetresAwayIsNotSuspected)
{
  // 몸 반폭 0.066 m + 틈 1~3 cm로 남쪽 벽을 따라간다(G5 가장자리 다리 꼴)
  for (double gap : {0.01, 0.02, 0.03}) {
    for (double v : {0.12, 0.05}) {
      MatchWatch mw{matchParams()};
      const auto s = runMatch(mw, {0.2, 0.066 + gap, 0.0}, 8.0,
          [v](double) {return Motion{v, 0.0, v, 0.0};});
      EXPECT_LT(s.suspect, 0.0) << gap << " " << v;
      EXPECT_TRUE(s.last.ready);
    }
  }
}

TEST(MatchWatch, RealTurnsAndCornersAreNotSuspected)
{
  // 모서리에서 제자리 돌기, 그리고 호를 그리며 돌기
  MatchWatch a{matchParams()};
  EXPECT_LT(runMatch(a, {0.12, 0.12, 0.0}, 8.0,
    [](double) {return Motion{0.0, 0.8, 0.0, 0.8};}).suspect, 0.0);
  MatchWatch b{matchParams()};
  EXPECT_LT(runMatch(b, {0.5, 0.3, 0.0}, 8.0,
    [](double) {return Motion{0.08, 0.3, 0.08, 0.3};}).suspect, 0.0);
}

TEST(MatchWatch, TurningInPlaceWhileTheBodyStandsIsSuspected)
{
  MatchWatch mw{matchParams()};
  const auto s = runMatch(mw, {1.0, 0.5, 0.0}, 6.0, [](double) {return Motion{0.0, 0.5, 0.0, 0.0};});
  EXPECT_GT(s.suspect, 0.0);
}

// G5 원인(설계 2절): 목표에서 제자리로 좌우로 흔들며 방향을 맞추면 |w| 적분은 0.5 rad를 넘지만
// 순 회전은 작다. 12-03 방식은 이것을 끼임으로 보았고, match 방식은 순 이동으로 보므로 보지 않는다
TEST(MatchWatch, WigglingInPlaceAtTheGoalIsNotSuspected)
{
  auto wiggle = [](double t) {
      const double w = 0.4 * (std::fmod(t, 0.4) < 0.2 ? 1.0 : -1.0);
      return Motion{0.0, w, 0.0, w};
    };
  MatchWatch mw{matchParams()};
  EXPECT_LT(runMatch(mw, {0.72, 0.12, 0.0}, 8.0, wiggle).suspect, 0.0);
  ProgressWatch old{StaticWatchParams{}};
  const auto s = run(old, 8.0, [&](double t) {const auto m = wiggle(t); return Drive{0.0, 0.0, m.w};});
  EXPECT_GT(s.suspect, 0.0) << "the 12-03 mode suspects the same wiggle";
}

TEST(MatchWatch, RealMotionAtAnySpeedAndSlowingToAStopIsNotSuspected)
{
  for (double v : {0.12, 0.04, 0.02}) {
    for (unsigned seed : {1u, 2u, 3u}) {
      MatchWatch mw{matchParams()};
      const auto s = runMatch(mw, {0.3, 0.5, 0.0}, 8.0,
          [v](double) {return Motion{v, 0.0, v, 0.0};}, kArena, false, seed);
      EXPECT_LT(s.suspect, 0.0) << v << " seed " << seed;
    }
  }
  MatchWatch mw{matchParams()};
  auto slow = [](double t) {
      const double v = std::max(0.0, 0.12 - 0.03 * t);
      return Motion{v, 0.0, v, 0.0};
    };
  EXPECT_LT(runMatch(mw, {0.3, 0.5, 0.0}, 8.0, slow).suspect, 0.0);
}

TEST(MatchWatch, RealMotionIsReportedAsSeenMotionAndASlipIsNot)
{
  MatchWatch a{matchParams()};
  EXPECT_TRUE(runMatch(a, {0.3, 0.5, 0.0}, 5.0,
    [](double) {return Motion{0.1, 0.0, 0.1, 0.0};}).last.moving);
  MatchWatch b{matchParams()};
  EXPECT_FALSE(runMatch(b, {1.0, 0.5, 0.0}, 5.0,
    [](double) {return Motion{0.1, 0.0, 0.0, 0.0};}).last.moving);
}

TEST(MatchWatch, StandingStillIsNotSuspected)
{
  MatchWatch mw{matchParams()};
  const auto s = runMatch(mw, {1.0, 0.5, 0.0}, 8.0, [](double) {return Motion{0.0, 0.0, 0.0, 0.0};});
  EXPECT_LT(s.suspect, 0.0);
}

TEST(MatchWatch, NotReadyBeforeTheWindowIsFull)
{
  MatchWatch mw{matchParams()};
  const auto s = runMatch(mw, {1.0, 0.5, 0.0}, 2.5, [](double) {return Motion{0.12, 0.0, 0.0, 0.0};});
  EXPECT_LT(s.suspect, 0.0);
  EXPECT_FALSE(s.last.ready);
}

// 3 s 창에 odom 순 이동이 travel_min(0.06 m)을 넘는 헛돎만 잡는다
TEST(MatchWatch, SlipAboveTheTravelFloorIsCaughtAndBelowItIsUnknown)
{
  MatchWatch a{matchParams()};
  EXPECT_GT(runMatch(a, {1.0, 0.5, 0.0}, 8.0,
    [](double) {return Motion{0.025, 0.0, 0.0, 0.0};}).no_progress, 0.0);
  MatchWatch b{matchParams()};
  const auto s = runMatch(b, {1.0, 0.5, 0.0}, 8.0, [](double) {return Motion{0.015, 0.0, 0.0, 0.0};});
  EXPECT_LT(s.suspect, 0.0);
}

TEST(MatchWatch, WithoutBeamsThatTellTheTwoApartItIsUnknown)
{
  // 끝이 보이지 않는 복도에서 헛돌면 판별할 빔이 없어 의심하지 않는다(한계)
  const std::vector<Wall> corridor{{-50.0, 0.0, 50.0, 0.0}, {-50.0, 0.3, 50.0, 0.3}};
  MatchWatch mw{matchParams()};
  const auto s = runMatch(mw, {0.0, 0.1, 0.0}, 8.0,
      [](double) {return Motion{0.12, 0.0, 0.0, 0.0};}, corridor, false, 1, 0.003);
  EXPECT_TRUE(s.last.ready);
  EXPECT_LT(s.suspect, 0.0);
  EXPECT_LT(s.last.stay_votes + s.last.move_votes, 15);
}

TEST(MatchWatch, APersonWalkingPastWhileDrivingIsNotSuspected)
{
  // 지름 0.1 m 사람(사각형 근사)이 로봇 옆 0.3 m를 0.3 m/s로 거꾸로 지나간다
  auto person = [](double t) {
      const double cx = 2.0 - 0.3 * t, cy = 0.8;
      return std::vector<Wall>{{cx - 0.05, cy - 0.05, cx + 0.05, cy - 0.05},
        {cx + 0.05, cy - 0.05, cx + 0.05, cy + 0.05}, {cx + 0.05, cy + 0.05, cx - 0.05, cy + 0.05},
        {cx - 0.05, cy + 0.05, cx - 0.05, cy - 0.05}};
    };
  MatchWatch mw{matchParams()};
  const auto s = runMatch(mw, {0.3, 0.5, 0.0}, 6.0,
      [](double) {return Motion{0.1, 0.0, 0.1, 0.0};}, kArena, false, 1, 0.01, person);
  EXPECT_LT(s.suspect, 0.0);
}

// R2 63.9 s: goal 사이 1.4 s 동안 다른 controller로 후진했다. 그동안 FollowWall은 불리지 않아
// odom 적분에 그 이동이 없다. 주기가 끊기면 창을 새로 시작해야 거짓 의심이 없다
TEST(MatchWatch, AGapInTheControllerCyclesRestartsTheWindow)
{
  MatchWatch mw{matchParams()};
  std::mt19937 rng(1);
  Pose2 body{0.6, 0.5, 0.0};
  bool suspect = false;
  for (int k = 0; k * 0.05 <= 8.0 + 1e-9; ++k) {
    const double t = k * 0.05;
    const bool gap = t > 2.0 && t < 3.4;
    const double v = gap ? -0.05 : 0.05;
    body.x += v * 0.05;
    if (gap) {continue;}  // controller가 불리지 않는다
    mw.addOdom(t, v, 0.0, 0.05);
    if (k % 2 == 0) {
      mw.addScan(t, wallScan(body, kArena, rng, 0.01), -M_PI, 2.0 * M_PI / 640.0, 0.05, 12.0,
        kLaser);
    }
    suspect = suspect || mw.evaluate(t).suspect;
  }
  EXPECT_FALSE(suspect);
}

TEST(MatchWatch, NoProgressStaysUntilTheLatchIsCleared)
{
  MatchWatch mw{matchParams()};
  auto s = runMatch(mw, {1.0, 0.5, 0.0}, 6.0, [](double) {return Motion{0.12, 0.0, 0.0, 0.0};});
  ASSERT_TRUE(s.last.no_progress);
  EXPECT_TRUE(mw.evaluate(6.5).no_progress);
  mw.clearLatch();
  EXPECT_FALSE(mw.evaluate(6.5).no_progress);
}

// 의심 뒤 scan이 끊기면 묶어 둔 처음 scan과 같은 마지막 scan이 같은 표를 되풀이한다.
// 마지막 scan이 0.5 s보다 오래되면 모름이고 진행 없음으로 가지 않는다
TEST(MatchWatch, AStaleLastScanIsUnknownAndDoesNotConfirm)
{
  MatchWatch mw{matchParams()};
  std::mt19937 rng(1);
  const Pose2 body{1.0, 0.5, 0.0};
  double suspect = -1.0;
  bool no_progress = false, ready_after = false;
  for (int k = 0; k * 0.05 <= 8.0 + 1e-9; ++k) {
    const double t = k * 0.05;
    const bool stopped = suspect >= 0.0;
    mw.addOdom(t, stopped ? 0.0 : 0.12, 0.0, 0.05);
    if (!stopped && k % 2 == 0) {  // 의심부터 scan이 오지 않는다
      mw.addScan(t, wallScan(body, kArena, rng, 0.01), -M_PI, 2.0 * M_PI / 640.0, 0.05, 12.0,
        kLaser);
    }
    const auto s = mw.evaluate(t);
    if (s.suspect && suspect < 0.0) {suspect = t;}
    no_progress = no_progress || s.no_progress;
    if (suspect >= 0.0 && t > suspect + 0.6) {ready_after = ready_after || s.ready;}
  }
  ASSERT_GT(suspect, 0.0);
  EXPECT_FALSE(no_progress);
  EXPECT_FALSE(ready_after);
}

// 360°가 아닌 scan(-135°..+135°, 빔 480개): angle_min에서 180°보다 먼 방향도 쓴다
TEST(MatchVotes, A270DegreeScanUsesEveryDirection)
{
  std::mt19937 rng(3);
  const Pose2 a{0.6, 0.4, 0.3};
  const auto ra = wallScan(a, kArena, rng, 0.01);
  const auto ra2 = wallScan(a, kArena, rng, 0.01);
  const double inc = 2.0 * M_PI / 640.0;
  const Pose2 rel{0.05, 0.0, 0.0};
  const MatchVotes full = matchVotes(ra, ra2, -M_PI, inc, kLaser, rel, 0.03, 0.02);
  // 빔 80..559 = -135°..+135°
  const std::vector<float> pa(ra.begin() + 80, ra.begin() + 560);
  const std::vector<float> pa2(ra2.begin() + 80, ra2.begin() + 560);
  const MatchVotes part = matchVotes(pa, pa2, -0.75 * M_PI, inc, kLaser, rel, 0.03, 0.02);
  ASSERT_GT(full.stay, 200);
  // 480/640 = 0.75. 앞 180°만 쓰면 0.5 안팎
  EXPECT_GT(part.stay, 0.65 * full.stay);
  EXPECT_LT(part.move, 20);
}

// 의심 뒤 hold의 일부(0.6 s)만 scan이 오고 끊긴다: 끝 scan이 0.5 s 안이어도 새 scan이 hold만큼
// 덮지 않았으니 확정하지 않고, 그 뒤에는 모름이다
TEST(MatchWatch, ScansCoveringOnlyPartOfTheHoldDoNotConfirm)
{
  MatchWatch mw{matchParams()};
  std::mt19937 rng(1);
  const Pose2 body{1.0, 0.5, 0.0};
  double suspect = -1.0;
  bool no_progress = false, ready_late = false;
  for (int k = 0; k * 0.05 <= 8.0 + 1e-9; ++k) {
    const double t = k * 0.05;
    const bool stopped = suspect >= 0.0;
    mw.addOdom(t, stopped ? 0.0 : 0.12, 0.0, 0.05);
    if ((!stopped || t <= suspect + 0.6 + 1e-9) && k % 2 == 0) {
      mw.addScan(t, wallScan(body, kArena, rng, 0.01), -M_PI, 2.0 * M_PI / 640.0, 0.05, 12.0,
        kLaser);
    }
    const auto s = mw.evaluate(t);
    if (s.suspect && suspect < 0.0) {suspect = t;}
    no_progress = no_progress || s.no_progress;
    if (suspect >= 0.0 && t > suspect + 0.6 + 0.5 + 0.1) {ready_late = ready_late || s.ready;}
  }
  ASSERT_GT(suspect, 0.0);
  EXPECT_FALSE(no_progress);
  EXPECT_FALSE(ready_late);
}
