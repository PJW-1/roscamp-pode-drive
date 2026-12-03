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
