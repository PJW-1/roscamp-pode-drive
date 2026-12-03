// 계산부 단위 시험: 직선 맞추기, 기대 거리, 오차 부호, 보정 상한, 경로 옮기기
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "pode_follow_wall/wall_geometry.hpp"

using pode_follow_wall::FitParams;
using pode_follow_wall::LineFit;
using pode_follow_wall::Point2;
using pode_follow_wall::Pose2;
using pode_follow_wall::WallParams;

namespace
{

constexpr double kStep = 0.0125;  // C1 각도 간격 근처

// 빈 지도(칸 0.01 m, 원점 0)
nav_msgs::msg::OccupancyGrid emptyGrid(int w = 200, int h = 200, double res = 0.01)
{
  nav_msgs::msg::OccupancyGrid g;
  g.header.frame_id = "map";
  g.info.resolution = res;
  g.info.width = w;
  g.info.height = h;
  g.info.origin.orientation.w = 1.0;
  g.data.assign(static_cast<std::size_t>(w * h), 0);
  return g;
}

// 가로 벽: 칸 줄 [row, row + rows)를 점유로
void addRow(nav_msgs::msg::OccupancyGrid & g, int row, int rows = 3, int8_t value = 100)
{
  for (int r = row; r < row + rows; ++r) {
    for (unsigned c = 0; c < g.info.width; ++c) {
      g.data[r * g.info.width + c] = value;
    }
  }
}

// 지도의 가로 벽 y = wall_y를 참 자세에서 본 몸 기준 점
std::vector<Point2> scanHorizontalWall(const Pose2 & truth, double wall_y, double max_range = 2.0)
{
  std::vector<Point2> pts;
  for (double a = -M_PI; a < M_PI; a += kStep) {
    const double s = std::sin(truth.yaw + a);
    if (std::abs(s) < 1e-9) {
      continue;
    }
    const double t = (wall_y - truth.y) / s;
    if (t > 0.0 && t <= max_range) {
      pts.push_back({t * std::cos(a), t * std::sin(a)});
    }
  }
  return pts;
}

// 지도를 참 자세에서 본 몸 기준 점(모든 방향)
std::vector<Point2> scanOfGrid(const nav_msgs::msg::OccupancyGrid & g, const Pose2 & truth)
{
  std::vector<Point2> pts;
  for (double a = -M_PI; a < M_PI; a += kStep) {
    const double d = pode_follow_wall::raycast(g, truth.x, truth.y, truth.yaw + a, 2.0, 65);
    if (d > 0.0) {
      pts.push_back({d * std::cos(a), d * std::sin(a)});
    }
  }
  return pts;
}

// 몸 기준 직선 y = c 위의 점(x 구간)
std::vector<Point2> linePoints(double x0, double x1, double y, double dx = 0.005)
{
  std::vector<Point2> pts;
  for (double x = x0; x <= x1 + 1e-9; x += dx) {
    pts.push_back({x, y});
  }
  return pts;
}

}  // namespace

// ---- 직선 맞추기 ----

TEST(FitLine, CleanWall)
{
  const LineFit f = pode_follow_wall::fitLine(linePoints(-0.1, 0.1, 0.08), FitParams{});
  ASSERT_TRUE(f.ok);
  EXPECT_NEAR(f.dist, 0.08, 1e-9);
  EXPECT_NEAR(f.nx, 0.0, 1e-9);
  EXPECT_NEAR(f.ny, 1.0, 1e-9);
  EXPECT_NEAR(f.rms, 0.0, 1e-9);
  EXPECT_NEAR(f.start.x, -0.1, 1e-9);
  EXPECT_NEAR(f.end.x, 0.1, 1e-6);
}

TEST(FitLine, NoiseAndOutliers)
{
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 0.002);
  auto pts = linePoints(-0.12, 0.12, 0.08);
  for (auto & p : pts) {
    p.y += noise(rng);
  }
  // 벽 안쪽에 떨어진 점(물체, 반사)
  for (int i = 0; i < 6; ++i) {
    pts.push_back({-0.05 + 0.02 * i, 0.03});
  }
  const LineFit f = pode_follow_wall::fitLine(pts, FitParams{});
  ASSERT_TRUE(f.ok);
  EXPECT_NEAR(f.dist, 0.08, 0.002);
  EXPECT_LT(std::abs(f.dy), std::sin(0.03));
  EXPECT_LE(f.inliers, static_cast<int>(pts.size()) - 6);
}

TEST(FitLine, BrokenWall)
{
  auto pts = linePoints(-0.15, -0.05, 0.09);
  const auto more = linePoints(0.05, 0.15, 0.09);
  pts.insert(pts.end(), more.begin(), more.end());
  const LineFit f = pode_follow_wall::fitLine(pts, FitParams{});
  ASSERT_TRUE(f.ok);
  EXPECT_NEAR(f.dist, 0.09, 1e-9);
  EXPECT_EQ(f.inliers, static_cast<int>(pts.size()));
}

TEST(FitLine, RightWall)
{
  const LineFit f = pode_follow_wall::fitLine(linePoints(-0.1, 0.1, -0.07), FitParams{});
  ASSERT_TRUE(f.ok);
  EXPECT_NEAR(f.dist, 0.07, 1e-9);
  EXPECT_NEAR(f.ny, -1.0, 1e-9);
}

TEST(FitLine, CornerPicksDominantWall)
{
  // 옆 벽 y = 0.08과 앞 벽 x = 0.06이 만나는 모서리
  auto pts = linePoints(-0.15, 0.06, 0.08);
  for (double y = 0.09; y <= 0.13; y += 0.01) {
    pts.push_back({0.06, y});
  }
  const LineFit f = pode_follow_wall::fitLine(pts, FitParams{});
  ASSERT_TRUE(f.ok);
  // 모서리 근처 앞 벽 점 하나가 인라이어로 들어와도 데드밴드(5 mm)보다 훨씬 작다
  EXPECT_NEAR(f.dist, 0.08, 0.001);
  EXPECT_NEAR(std::abs(f.ny), 1.0, 1e-3);
}

TEST(FitLine, TooFewOrScattered)
{
  EXPECT_FALSE(pode_follow_wall::fitLine(linePoints(0.0, 0.02, 0.08), FitParams{}).ok);
  // 흩어진 점: 잔차가 커서 믿지 않는다
  std::vector<Point2> pts;
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> u(-0.1, 0.1);
  for (int i = 0; i < 40; ++i) {
    pts.push_back({u(rng), 0.1 + u(rng)});
  }
  FitParams p;
  p.ransac_threshold = 0.05;
  EXPECT_FALSE(pode_follow_wall::fitLine(pts, p).ok);
}

// ---- 창 ----

TEST(Window, SidesAndRange)
{
  const std::vector<Point2> pts = {
    {0.0, 0.1},  // 왼쪽 90도
    {0.0, -0.1},  // 오른쪽
    {0.1, 0.0},  // 앞
    {0.0, 0.5},  // 멀다
    {0.1, 0.1},  // 45도, 창 밖
  };
  pode_follow_wall::WindowParams w;
  const auto left = pode_follow_wall::selectWindow(pts, 1, w);
  ASSERT_EQ(left.size(), 1u);
  EXPECT_DOUBLE_EQ(left[0].y, 0.1);
  const auto right = pode_follow_wall::selectWindow(pts, -1, w);
  ASSERT_EQ(right.size(), 1u);
  EXPECT_DOUBLE_EQ(right[0].y, -0.1);
}

// ---- 기대 거리 ----

TEST(Raycast, ExactDistanceToCellBoundary)
{
  auto g = emptyGrid();
  addRow(g, 100);  // 벽 면 y = 1.00
  // 지도 해상도가 float32라 1e-6까지만 본다
  EXPECT_NEAR(pode_follow_wall::raycast(g, 0.5, 0.92, M_PI / 2, 0.5, 65), 0.08, 1e-6);
  EXPECT_NEAR(pode_follow_wall::raycast(g, 0.5, 0.92, M_PI / 4, 0.5, 65), 0.08 * std::sqrt(2.0), 1e-6);
  // 짧은 거리 안에 없으면 음수
  EXPECT_LT(pode_follow_wall::raycast(g, 0.5, 0.92, M_PI / 2, 0.05, 65), 0.0);
  // 반대쪽에는 벽이 없다
  EXPECT_LT(pode_follow_wall::raycast(g, 0.5, 0.92, -M_PI / 2, 0.5, 65), 0.0);
}

TEST(Raycast, UnknownIsNotWall)
{
  auto g = emptyGrid();
  addRow(g, 100, 3, -1);
  EXPECT_LT(pode_follow_wall::raycast(g, 0.5, 0.92, M_PI / 2, 0.5, 65), 0.0);
}

TEST(Raycast, UnknownStopsRay)
{
  // 미지 칸 띠(y 0.95~0.97) 뒤의 벽은 기대 거리로 쓰지 않는다
  auto g = emptyGrid();
  addRow(g, 100);
  addRow(g, 95, 3, -1);
  EXPECT_LT(pode_follow_wall::raycast(g, 0.5, 0.92, M_PI / 2, 0.5, 65), 0.0);
  const Pose2 estimate{0.5, 0.92, 0.0};
  const Pose2 truth{0.5, 0.90, 0.0};
  const auto m = pode_follow_wall::measureWall(scanHorizontalWall(truth, 1.0), g, estimate, WallParams{});
  EXPECT_FALSE(m.valid);
}

TEST(ExpectedPoints, FollowsEstimatedYaw)
{
  auto g = emptyGrid();
  addRow(g, 100);
  // 몸이 0.1 rad 틀어져도 수직 거리는 같다
  const Pose2 pose{0.5, 0.92, 0.1};
  const auto pts = scanHorizontalWall(pose, 1.0, 0.3);
  const auto exp = pode_follow_wall::expectedPoints(g, pose, pts, 0.4, 65);
  ASSERT_EQ(exp.size(), pts.size());
  const LineFit f = pode_follow_wall::fitLine(exp, FitParams{});
  ASSERT_TRUE(f.ok);
  EXPECT_NEAR(f.dist, 0.08, 1e-6);
}

// ---- 오차 e ----

TEST(MeasureWall, FollowErrorGivesZero)
{
  // 추정 자세가 맞으면 로봇이 경로에서 어디에 있든 e = 0
  auto g = emptyGrid();
  addRow(g, 100);
  WallParams wp;
  for (double y : {0.90, 0.92, 0.935}) {
    const Pose2 pose{0.5, y, 0.05};
    const auto m = pode_follow_wall::measureWall(scanHorizontalWall(pose, 1.0), g, pose, wp);
    ASSERT_TRUE(m.valid) << y;
    EXPECT_EQ(m.side, 1);
    EXPECT_NEAR(m.error, 0.0, 1e-6) << y;
    EXPECT_NEAR(m.measured.dist, 1.0 - y, 1e-6);
  }
}

TEST(MeasureWall, LocalizationErrorSign)
{
  auto g = emptyGrid();
  addRow(g, 100);
  WallParams wp;
  const Pose2 estimate{0.5, 0.92, 0.0};
  // 실제로는 벽에서 2 cm 더 멀다: e = +0.02
  const Pose2 far{0.5, 0.90, 0.0};
  auto m = pode_follow_wall::measureWall(scanHorizontalWall(far, 1.0), g, estimate, wp);
  ASSERT_TRUE(m.valid);
  EXPECT_NEAR(m.error, 0.02, 1e-6);
  EXPECT_GT(m.measured.ny, 0.0);  // 벽 쪽 법선은 왼쪽
  // 실제로는 1.5 cm 더 가깝다: e = -0.015
  const Pose2 near{0.5, 0.935, 0.0};
  m = pode_follow_wall::measureWall(scanHorizontalWall(near, 1.0), g, estimate, wp);
  ASSERT_TRUE(m.valid);
  EXPECT_NEAR(m.error, -0.015, 1e-6);
}

TEST(MeasureWall, RightWallSign)
{
  // 몸 오른쪽 벽: 칸 줄 97~99, 위 면 y = 1.00, 동쪽을 본다
  auto g = emptyGrid();
  addRow(g, 97);
  WallParams wp;
  const Pose2 estimate{0.5, 1.05, 0.0};
  const Pose2 far{0.5, 1.07, 0.0};  // 실제로는 2 cm 멀다
  const auto m = pode_follow_wall::measureWall(scanHorizontalWall(far, 1.0), g, estimate, wp);
  ASSERT_TRUE(m.valid);
  EXPECT_EQ(m.side, -1);
  EXPECT_NEAR(m.error, 0.02, 1e-6);
  EXPECT_LT(m.measured.ny, 0.0);  // 벽 쪽 법선은 오른쪽
}

TEST(MeasureWall, ObstacleNotInMapIsIgnored)
{
  // 라이다에는 벽이 있지만 지도에는 없다(사람, 상자)
  const auto g = emptyGrid();
  const Pose2 pose{0.5, 0.92, 0.0};
  const auto m = pode_follow_wall::measureWall(scanHorizontalWall(pose, 1.0), g, pose, WallParams{});
  EXPECT_FALSE(m.valid);
}

TEST(MeasureWall, LargeErrorIsRejected)
{
  auto g = emptyGrid();
  addRow(g, 100);
  // 지도 벽보다 8 cm 앞에 물체가 있다(max_error 0.06 넘음)
  const Pose2 pose{0.5, 0.82, 0.0};
  const auto m = pode_follow_wall::measureWall(scanHorizontalWall(pose, 0.92), g, pose, WallParams{});
  EXPECT_FALSE(m.valid);
}

TEST(MeasureWall, AngleMismatchIsRejected)
{
  auto g = emptyGrid();
  addRow(g, 100);
  // 라이다 벽은 0.3 rad 기울었다
  const Pose2 pose{0.5, 0.92, 0.0};
  std::vector<Point2> pts;
  for (double a = 0.9; a < 2.3; a += kStep) {
    // 몸 기준 직선 x sin(0.3) - y cos(0.3) + 0.08 = 0 과 만나는 점
    const double denom = std::cos(a) * std::sin(0.3) - std::sin(a) * std::cos(0.3);
    const double t = -0.08 / denom;
    if (t > 0.0 && t < 0.3) {
      pts.push_back({t * std::cos(a), t * std::sin(a)});
    }
  }
  const auto m = pode_follow_wall::measureWall(pts, g, pose, WallParams{});
  EXPECT_FALSE(m.valid);
}

TEST(MeasureWall, NoWallInWindow)
{
  auto g = emptyGrid();
  addRow(g, 100);
  const Pose2 pose{0.5, 0.50, 0.0};  // 벽이 0.5 m 떨어져 창(0.3 m) 밖
  const auto m = pode_follow_wall::measureWall(scanHorizontalWall(pose, 1.0), g, pose, WallParams{});
  EXPECT_FALSE(m.valid);
  EXPECT_EQ(m.side, 0);
}

TEST(MeasureWall, PicksNearerWall)
{
  // 위 벽 면 y = 1.00, 아래 벽 면 y = 0.80(칸 77~79)
  auto g = emptyGrid();
  addRow(g, 100);
  addRow(g, 77);
  const Pose2 pose{0.5, 0.88, 0.0};  // 아래 벽까지 0.08, 위 벽까지 0.12
  auto pts = scanHorizontalWall(pose, 1.0);
  const auto low = scanHorizontalWall(pose, 0.80);
  pts.insert(pts.end(), low.begin(), low.end());
  const auto m = pode_follow_wall::measureWall(pts, g, pose, WallParams{});
  ASSERT_TRUE(m.valid);
  EXPECT_EQ(m.side, -1);
  EXPECT_NEAR(m.measured.dist, 0.08, 1e-6);
}

// ---- 바깥 벽만, 먼 벽 거르기(12-01: 진열대 면과 먼 줄에서 보정하지 않게) ----

TEST(OuterWall, NothingBehindIsOuter)
{
  auto g = emptyGrid();
  addRow(g, 100);
  EXPECT_TRUE(pode_follow_wall::isOuterWall(g, 0.5, 0.9, M_PI / 2, 65));
  // 벽을 못 만나면 바깥 벽이 아니다
  EXPECT_FALSE(pode_follow_wall::isOuterWall(g, 0.5, 0.9, -M_PI / 2, 65));
  // 벽 뒤 미지 칸은 비점유로 본다
  addRow(g, 103, 20, -1);
  EXPECT_TRUE(pode_follow_wall::isOuterWall(g, 0.5, 0.9, M_PI / 2, 65));
}

TEST(OuterWall, WallWithAnotherWallBehindIsInner)
{
  // 진열대(칸 100~102) 뒤 통로를 지나 바깥 벽(칸 150~152)
  auto g = emptyGrid();
  addRow(g, 100);
  addRow(g, 150);
  EXPECT_FALSE(pode_follow_wall::isOuterWall(g, 0.5, 0.9, M_PI / 2, 65));
  EXPECT_TRUE(pode_follow_wall::isOuterWall(g, 0.5, 1.2, M_PI / 2, 65));
}

TEST(MeasureWall, OuterOnlyIgnoresAShelfFace)
{
  auto g = emptyGrid();
  addRow(g, 100);
  addRow(g, 150);
  WallParams wp;
  const Pose2 estimate{0.5, 0.92, 0.0};
  const Pose2 truth{0.5, 0.90, 0.0};
  ASSERT_TRUE(pode_follow_wall::measureWall(scanHorizontalWall(truth, 1.0), g, estimate, wp).valid);
  wp.outer_only = true;
  EXPECT_FALSE(pode_follow_wall::measureWall(scanHorizontalWall(truth, 1.0), g, estimate, wp).valid);
  // 바깥 벽 앞이면 믿는다
  const Pose2 near_outer{0.5, 1.42, 0.0};
  const Pose2 near_truth{0.5, 1.40, 0.0};
  const auto m = pode_follow_wall::measureWall(scanHorizontalWall(near_truth, 1.5), g, near_outer, wp);
  ASSERT_TRUE(m.valid);
  EXPECT_NEAR(m.error, 0.02, 1e-6);
}

// 지도에서 참 자세로 쏜 라이다 점(몸 기준)
std::vector<Point2> scanOfGrid(const nav_msgs::msg::OccupancyGrid & g, const Pose2 & truth)
{
  std::vector<Point2> pts;
  for (double a = -M_PI; a < M_PI; a += kStep) {
    const double d = pode_follow_wall::raycast(g, truth.x, truth.y, truth.yaw + a, 2.0, 65);
    if (d > 0.0) {
      pts.push_back({d * std::cos(a), d * std::sin(a)});
    }
  }
  return pts;
}

// 진열대 둘(칸 줄 100~102, 면 y = 1.00, x < 1.00과 x >= 1.30) 사이 틈, 뒤에 바깥 벽(칸 줄 150~152)
nav_msgs::msg::OccupancyGrid twoShelvesWithAGap()
{
  auto g = emptyGrid();
  addRow(g, 100);
  for (int r = 100; r < 103; ++r) {
    for (int c = 100; c < 130; ++c) {
      g.data[r * g.info.width + c] = 0;
    }
  }
  addRow(g, 150);
  return g;
}

TEST(MeasureWall, OuterOnlyIgnoresAShelfEndSeenFromAGap)
{
  // 12-01 기준 3: 몸 중심이 두 진열대 사이 틈 위에 있고 옆 창은 서쪽 진열대 끝을 본다.
  // 몸 중심에서 법선 쪽 광선 하나는 틈으로 빠져 바깥 벽에 닿지만, 기대 직선은 진열대 면이다
  const auto g = twoShelvesWithAGap();
  WallParams wp;
  wp.outer_only = true;
  const Pose2 pose{1.02, 0.90, 0.0};
  ASSERT_TRUE(pode_follow_wall::isOuterWall(g, pose.x, pose.y, M_PI / 2, 65));
  const auto m = pode_follow_wall::measureSide(scanOfGrid(g, pose), g, pose, 1, wp);
  ASSERT_TRUE(m.expected.ok);
  EXPECT_NEAR(m.expected.dist, 0.10, 0.01);  // 진열대 끝면 점 몇 개가 섞인다
  EXPECT_LT(std::max(m.expected.start.x, m.expected.end.x), 1.00 - pose.x + 1e-3);  // 진열대 면 위
  EXPECT_LT(m.angle_diff, wp.max_angle_diff);
  EXPECT_FALSE(m.valid);
}

TEST(MeasureWall, OuterOnlyKeepsTheOuterWallBesideTheShelves)
{
  // 같은 지도에서 바깥 벽을 따라가면(틈 위든 진열대 위든) 세 광선 모두 바깥 벽에 닿는다
  const auto g = twoShelvesWithAGap();
  WallParams wp;
  wp.outer_only = true;
  for (double x : {0.50, 1.02, 1.15, 1.60}) {
    const Pose2 estimate{x, 1.42, 0.0};
    const Pose2 truth{x, 1.40, 0.0};
    const auto m = pode_follow_wall::measureSide(scanOfGrid(g, truth), g, estimate, 1, wp);
    ASSERT_TRUE(m.valid) << x;
    EXPECT_NEAR(m.error, 0.02, 1e-6) << x;
  }
}

TEST(MeasureWall, MaxExpectedDistDropsAFarWall)
{
  auto g = emptyGrid();
  addRow(g, 100);
  WallParams wp;
  wp.max_expected_dist = 0.15;
  const Pose2 close{0.5, 0.90, 0.0};  // 기대 0.10
  EXPECT_TRUE(pode_follow_wall::measureWall(scanHorizontalWall(close, 1.0), g, close, wp).valid);
  const Pose2 far{0.5, 0.80, 0.0};  // 기대 0.20
  EXPECT_FALSE(pode_follow_wall::measureWall(scanHorizontalWall(far, 1.0), g, far, wp).valid);
  wp.max_expected_dist = 0.0;  // 끔
  EXPECT_TRUE(pode_follow_wall::measureWall(scanHorizontalWall(far, 1.0), g, far, wp).valid);
}

// ---- 앞 벽: 모퉁이에 들기 전 진행 방향 오차 ----

// 북동 모퉁이: 가로 벽 면 y = 1.00(x < 1.53), 세로 벽 면 x = 1.50(y < 1.03)
nav_msgs::msg::OccupancyGrid cornerGrid()
{
  auto g = emptyGrid();
  for (int r = 100; r < 103; ++r) {
    for (int c = 0; c < 153; ++c) {
      g.data[r * g.info.width + c] = 100;
    }
  }
  for (int r = 0; r < 103; ++r) {
    for (int c = 150; c < 153; ++c) {
      g.data[r * g.info.width + c] = 100;
    }
  }
  return g;
}

constexpr double kFrontHalf = 0.2618;  // 15도
constexpr double kFrontRange = 0.40;

TEST(FrontWindow, AngleAndRange)
{
  const std::vector<Point2> pts = {
    {0.30, 0.0}, {0.30, 0.05}, {0.30, -0.05},  // 앞 ±9.5도
    {0.30, 0.10},   // 18도: 창 밖
    {0.45, 0.0},    // 멀다
    {-0.30, 0.0},   // 뒤
    {0.0, 0.0}};
  const auto front = pode_follow_wall::selectFront(pts, kFrontHalf, kFrontRange);
  ASSERT_EQ(front.size(), 3u);
  for (const auto & p : front) {
    EXPECT_DOUBLE_EQ(p.x, 0.30);
  }
}

TEST(MeasureFront, AlongTrackErrorSign)
{
  // 동쪽으로 가는 로봇의 추정 자세가 참보다 17 mm 뒤처졌다: 앞 벽이 기대보다 17 mm 가깝다
  const auto g = cornerGrid();
  WallParams wp;
  wp.outer_only = true;
  wp.max_expected_dist = 0.15;  // 옆 벽에만 쓰는 값
  const Pose2 truth{1.20, 0.92, 0.0};
  const Pose2 estimate{1.183, 0.92, 0.0};
  const auto m = pode_follow_wall::measureFront(
    scanOfGrid(g, truth), g, estimate, wp, kFrontHalf, kFrontRange);
  ASSERT_TRUE(m.valid);
  EXPECT_EQ(m.side, 0);
  EXPECT_NEAR(m.measured.dist, 0.30, 1e-3);
  EXPECT_NEAR(m.error, -0.017, 1e-3);
  EXPECT_GT(m.measured.nx, 0.99);
  // 앞서 있으면 +
  const Pose2 ahead{1.21, 0.92, 0.0};
  const auto n = pode_follow_wall::measureFront(
    scanOfGrid(g, truth), g, ahead, wp, kFrontHalf, kFrontRange);
  ASSERT_TRUE(n.valid);
  EXPECT_NEAR(n.error, 0.01, 1e-3);
}

TEST(MeasureFront, FarWallIsNotSeen)
{
  const auto g = cornerGrid();
  WallParams wp;
  const Pose2 pose{1.05, 0.92, 0.0};  // 앞 벽까지 0.45 m
  EXPECT_FALSE(
    pode_follow_wall::measureFront(scanOfGrid(g, pose), g, pose, wp, kFrontHalf, kFrontRange).valid);
}

TEST(MeasureFront, AWallSeenAslantIsNotAFrontWall)
{
  // 벽을 60도로 비스듬히 본다: 앞 창에 벽은 잡히지만 그 법선이 몸 앞에서 45도 넘게 벗어난다
  const auto g = cornerGrid();
  WallParams wp;
  const Pose2 pose{1.38, 0.60, M_PI / 3};
  const auto m = pode_follow_wall::measureFront(
    scanOfGrid(g, pose), g, pose, wp, kFrontHalf, kFrontRange);
  EXPECT_TRUE(m.measured.ok);
  EXPECT_FALSE(m.valid);
}

TEST(MeasureFront, OuterOnlyIgnoresAShelfFaceAhead)
{
  // 앞에 세로 면(x = 1.50) 뒤로 또 다른 벽(x = 1.80)이 있으면 바깥 벽이 아니다
  auto g = emptyGrid();
  for (int r = 0; r < 200; ++r) {
    for (int c : {150, 151, 152, 180, 181, 182}) {
      g.data[r * g.info.width + c] = 100;
    }
  }
  WallParams wp;
  const Pose2 pose{1.20, 0.92, 0.0};
  EXPECT_TRUE(
    pode_follow_wall::measureFront(scanOfGrid(g, pose), g, pose, wp, kFrontHalf, kFrontRange).valid);
  wp.outer_only = true;
  EXPECT_FALSE(
    pode_follow_wall::measureFront(scanOfGrid(g, pose), g, pose, wp, kFrontHalf, kFrontRange).valid);
}

TEST(MeasureFront, LeavesTheSideMeasurementAsItWas)
{
  // 같은 입력에서 옆 벽 판정은 그대로다(왼쪽 가로 벽, e = +0.02)
  const auto g = cornerGrid();
  WallParams wp;
  wp.outer_only = true;
  wp.max_expected_dist = 0.15;
  const Pose2 truth{1.20, 0.90, 0.0};
  const Pose2 estimate{1.20, 0.92, 0.0};
  const auto side = pode_follow_wall::measureWall(scanOfGrid(g, truth), g, estimate, wp);
  ASSERT_TRUE(side.valid);
  EXPECT_EQ(side.side, 1);
  EXPECT_NEAR(side.error, 0.02, 1e-3);
}

// ---- 보정 상한, 데드밴드, 부호 ----

TEST(Correction, DeadbandCapAndSign)
{
  EXPECT_DOUBLE_EQ(pode_follow_wall::shapeCorrection(0.004, 0.005, 0.02), 0.0);
  EXPECT_DOUBLE_EQ(pode_follow_wall::shapeCorrection(-0.004, 0.005, 0.02), 0.0);
  EXPECT_DOUBLE_EQ(pode_follow_wall::shapeCorrection(0.012, 0.005, 0.02), 0.012);
  EXPECT_DOUBLE_EQ(pode_follow_wall::shapeCorrection(-0.012, 0.005, 0.02), -0.012);
  EXPECT_DOUBLE_EQ(pode_follow_wall::shapeCorrection(0.05, 0.005, 0.02), 0.02);
  EXPECT_DOUBLE_EQ(pode_follow_wall::shapeCorrection(-0.05, 0.005, 0.02), -0.02);
}

// ---- 경로 ----

namespace
{

nav_msgs::msg::Path makePath(const std::vector<Point2> & corners, double spacing = 0.05)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (std::size_t k = 0; k + 1 < corners.size(); ++k) {
    const double len = std::hypot(corners[k + 1].x - corners[k].x, corners[k + 1].y - corners[k].y);
    const int n = static_cast<int>(std::round(len / spacing));
    for (int i = 0; i < n; ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = "map";
      p.pose.position.x = corners[k].x + (corners[k + 1].x - corners[k].x) * i / n;
      p.pose.position.y = corners[k].y + (corners[k + 1].y - corners[k].y) * i / n;
      p.pose.orientation.w = 1.0;
      path.poses.push_back(p);
    }
  }
  geometry_msgs::msg::PoseStamped last;
  last.header.frame_id = "map";
  last.pose.position.x = corners.back().x;
  last.pose.position.y = corners.back().y;
  last.pose.orientation.w = 1.0;
  path.poses.push_back(last);
  return path;
}

double heading(const nav_msgs::msg::Path & p, std::size_t i)
{
  return std::atan2(
    p.poses[i + 1].pose.position.y - p.poses[i].pose.position.y,
    p.poses[i + 1].pose.position.x - p.poses[i].pose.position.x);
}

double angleDiff(double a, double b)
{
  return std::abs(std::remainder(a - b, 2.0 * M_PI));
}

}  // namespace

TEST(ShiftPath, StraightLineFullThenTaper)
{
  const auto path = makePath({{0.0, 0.0}, {2.0, 0.0}});  // 41점
  const auto out = pode_follow_wall::shiftPath(path, 8, 10, 0.0, 0.02, 0.30, 0.20);
  ASSERT_EQ(out.poses.size(), path.poses.size() - 8);
  for (std::size_t k = 0; k < out.poses.size(); ++k) {
    const std::size_t i = k + 8;
    const double dy = out.poses[k].pose.position.y - path.poses[i].pose.position.y;
    EXPECT_DOUBLE_EQ(out.poses[k].pose.position.x, path.poses[i].pose.position.x);
    const double s = std::max(0.0, (static_cast<double>(i) - 10.0) * 0.05);
    if (s <= 0.30 + 1e-9) {
      EXPECT_NEAR(dy, 0.02, 1e-9) << i;
    } else if (s >= 0.50 - 1e-9) {
      EXPECT_NEAR(dy, 0.0, 1e-9) << i;
    } else {
      EXPECT_GT(dy, 0.0);
      EXPECT_LT(dy, 0.02);
    }
  }
  // 줄어드는 동안 기울기는 상한/taper보다 크지 않다
  for (std::size_t k = 0; k + 1 < out.poses.size(); ++k) {
    EXPECT_LE(angleDiff(heading(out, k), 0.0), std::atan(0.02 / 0.20) + 1e-9);
  }
}

TEST(ShiftPath, EndOfLineTapersToTheUnmovedEnd)
{
  // 줄 끝 가까이: 끝점은 옮기지 않고(goal checker와 RPP가 같은 끝을 본다), 끝 앞 taper 동안 줄인다
  const auto path = makePath({{0.0, 0.0}, {1.0, 0.0}});  // 21점, 0.05 m 간격
  const std::size_t nearest = path.poses.size() - 4;
  const auto out = pode_follow_wall::shiftPath(path, nearest - 2, nearest, 0.0, -0.02, 0.30, 0.20);
  ASSERT_EQ(out.poses.size(), 6u);
  for (std::size_t k = 0; k < out.poses.size(); ++k) {
    const auto & a = out.poses[k].pose.position;
    const auto & b = path.poses[nearest - 2 + k].pose.position;
    const double left = 0.05 * static_cast<double>(out.poses.size() - 1 - k);
    EXPECT_NEAR(a.x, b.x, 1e-12);
    EXPECT_NEAR(a.y - b.y, -0.02 * std::min(1.0, left / 0.20), 1e-12) << k;
  }
  EXPECT_DOUBLE_EQ(out.poses.back().pose.position.y, path.poses.back().pose.position.y);
  // 끝 방향(자세)은 바꾸지 않는다
  EXPECT_DOUBLE_EQ(out.poses.back().pose.orientation.w, path.poses.back().pose.orientation.w);
  // 기울기는 상한/taper보다 크지 않다
  for (std::size_t k = 0; k + 1 < out.poses.size(); ++k) {
    EXPECT_LE(angleDiff(heading(out, k), 0.0), std::atan(0.02 / 0.20) + 1e-9);
  }
}

TEST(ShiftPath, CornerStaysSmooth)
{
  // 동쪽 0.4 m 뒤 북쪽으로 꺾인다, 왼쪽(북쪽) 벽 쪽으로 2 cm
  const auto path = makePath({{0.0, 0.0}, {0.4, 0.0}, {0.4, 0.6}});
  const auto out = pode_follow_wall::shiftPath(path, 0, 2, 0.0, 0.02, 0.30, 0.20);
  ASSERT_EQ(out.poses.size(), path.poses.size());
  for (std::size_t k = 0; k < out.poses.size(); ++k) {
    const auto & a = out.poses[k].pose.position;
    const auto & b = path.poses[k].pose.position;
    EXPECT_LE(std::hypot(a.x - b.x, a.y - b.y), 0.02 + 1e-12);
  }
  for (std::size_t k = 0; k + 1 < out.poses.size(); ++k) {
    EXPECT_LE(angleDiff(heading(out, k), heading(path, k)), std::atan(0.02 / 0.05) + 1e-9) << k;
    // 점이 거꾸로 가지 않는다
    const double dx = out.poses[k + 1].pose.position.x - out.poses[k].pose.position.x;
    const double dy = out.poses[k + 1].pose.position.y - out.poses[k].pose.position.y;
    const double ox = path.poses[k + 1].pose.position.x - path.poses[k].pose.position.x;
    const double oy = path.poses[k + 1].pose.position.y - path.poses[k].pose.position.y;
    EXPECT_GT(dx * ox + dy * oy, 0.0) << k;
  }
}

TEST(RppClosestIndex, SameRuleAsRpp)
{
  // 갔다가 돌아오는 경로: 이미 잘라 낸 앞쪽 점으로 되돌아가지 않는다
  const auto path = makePath({{0.0, 0.0}, {1.0, 0.0}, {1.0, 0.1}, {0.0, 0.1}});
  const std::size_t back = path.poses.size() - 3;  // 돌아오는 줄의 x = 0.1
  EXPECT_EQ(pode_follow_wall::rppClosestIndex(path, back - 2, 0.1, 0.1, 1.4875), back);
  // 처음부터 찾으면 가는 줄의 점을 고른다
  EXPECT_EQ(pode_follow_wall::rppClosestIndex(path, 0, 0.1, 0.02, 1.4875), 2u);
  // 같은 거리면 뒤의 점(min_by의 <=)
  EXPECT_EQ(pode_follow_wall::rppClosestIndex(path, 0, 0.125, 0.0, 1.4875), 3u);
  // 찾는 끝 바로 앞 점이 고르면 한 칸 앞으로(점 두 개를 남김): 0.3 m면 끝은 7번, 6번 대신 5번
  EXPECT_EQ(pode_follow_wall::rppClosestIndex(path, 0, 0.9, 0.0, 0.3), 5u);
  // 찾는 길이 안에 돌아오는 줄이 들어오면 그쪽이 더 가까울 때 넘어간다
  EXPECT_GT(pode_follow_wall::rppClosestIndex(path, 10, 0.6, 0.07, 1.4875), 21u);
}
