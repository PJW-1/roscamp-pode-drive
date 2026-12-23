// 비키기 계획 시험: 좁은 통로 · 넓은 곳 · 뒤가 막힘 · 벽과 로봇 쪽 · 자기 몸 점 · 지금 명령 안전 검사
#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "pode_closing_guard/dodge.hpp"

using pode_closing_guard::Candidate;
using pode_closing_guard::DodgeKind;
using pode_closing_guard::DodgeParams;
using pode_closing_guard::Pose2;
using pode_closing_guard::Pt;
using pode_closing_guard::Segment;

namespace
{
constexpr double kPi = 3.14159265358979323846;

// 실물 몸: 앞 0.040, 뒤 0.076, 옆 0.056 m
const std::vector<Pt> kBody{{0.040, 0.056}, {0.040, -0.056}, {-0.076, -0.056}, {-0.076, 0.056}};

std::vector<Pt> wall(double x0, double y0, double x1, double y1)
{
  std::vector<Pt> out;
  const double len = std::hypot(x1 - x0, y1 - y0);
  const int n = std::max(1, static_cast<int>(len / 0.005));
  for (int i = 0; i <= n; ++i) {
    out.push_back({x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n});
  }
  return out;
}

// 원의 로봇 쪽 반 둘레(라이다가 보는 쪽)
std::vector<Pt> person(double x, double y, double r = 0.04)
{
  std::vector<Pt> out;
  const double toward = std::atan2(-y, -x);
  for (int i = -8; i <= 8; ++i) {
    const double a = toward + i * (kPi / 18.0);
    out.push_back({x + r * std::cos(a), y + r * std::sin(a)});
  }
  return out;
}

std::vector<Pt> join(std::initializer_list<std::vector<Pt>> parts)
{
  std::vector<Pt> out;
  for (const auto & p : parts) {
    out.insert(out.end(), p.begin(), p.end());
  }
  return out;
}

std::string why(const std::vector<Candidate> & report, DodgeKind kind)
{
  for (const auto & c : report) {
    if (c.kind == kind) {
      return c.ok ? "ok" : c.why;
    }
  }
  return "missing";
}

// 폭 0.35 m 통로(양옆 벽 y = +-0.175), 앞에서 사람이 온다
std::vector<Pt> corridor(double back_wall_x = -9.0)
{
  auto pts = join({wall(-1.0, 0.175, 1.0, 0.175), wall(-1.0, -0.175, 1.0, -0.175)});
  if (back_wall_x > -5.0) {
    const auto b = wall(back_wall_x, -0.175, back_wall_x, 0.175);
    pts.insert(pts.end(), b.begin(), b.end());
  }
  return pts;
}
}  // namespace

TEST(DodgeShape, PolygonDistanceAndTrace)
{
  EXPECT_DOUBLE_EQ(pode_closing_guard::polygon_distance(kBody, {0.0, 0.0}), 0.0);
  EXPECT_NEAR(pode_closing_guard::polygon_distance(kBody, {0.10, 0.0}), 0.06, 1e-9);
  EXPECT_NEAR(pode_closing_guard::polygon_distance(kBody, {0.0, -0.10}), 0.044, 1e-9);
  // 뒤로 곧게 0.15 m
  const auto back = pode_closing_guard::trace({{-0.08, 0.0, 0.15}}, 0.01, 0.05);
  EXPECT_NEAR(back.back().x, -0.15, 1e-9);
  EXPECT_NEAR(back.back().y, 0.0, 1e-9);
  // 제자리 90도 뒤 앞으로 0.12 m: 왼쪽으로 0.12 m
  const auto side = pode_closing_guard::trace({{0.0, 1.0, 0.5 * kPi}, {0.08, 0.0, 0.12}}, 0.01, 0.05);
  EXPECT_NEAR(side.back().x, 0.0, 1e-9);
  EXPECT_NEAR(side.back().y, 0.12, 1e-9);
  EXPECT_NEAR(side.back().yaw, 0.5 * kPi, 1e-9);
  // 뒤로 가며 왼쪽으로 돌면(w > 0) 오른쪽으로 비킨다
  const auto arc = pode_closing_guard::trace({{-0.08, 0.6, 0.15}}, 0.01, 0.05);
  EXPECT_LT(arc.back().x, -0.10);
  EXPECT_LT(arc.back().y, -0.05);
}

TEST(Dodge, NarrowCorridorBacksStraight)
{
  const auto threat = person(0.25, 0.0);
  const auto pts = join({corridor(), threat});
  std::vector<Candidate> report;
  const auto plan = pode_closing_guard::plan_dodge(kBody, pts, threat, DodgeParams{}, {}, &report);
  ASSERT_TRUE(plan.has_value());
  EXPECT_EQ(plan->kind, DodgeKind::kBack);
  EXPECT_EQ(why(report, DodgeKind::kSideLeft), "blocked");
  EXPECT_EQ(why(report, DodgeKind::kSideRight), "blocked");
}

TEST(Dodge, OpenFloorStepsAside)
{
  const auto threat = person(0.25, 0.0);
  const auto plan = pode_closing_guard::plan_dodge(kBody, threat, threat, DodgeParams{});
  ASSERT_TRUE(plan.has_value());
  EXPECT_TRUE(plan->kind == DodgeKind::kSideLeft || plan->kind == DodgeKind::kSideRight)
    << pode_closing_guard::kind_name(plan->kind);
}

TEST(Dodge, NoRoomBehindInACorridorMeansStand)
{
  const auto threat = person(0.25, 0.0);
  // 뒤 벽이 몸 뒤 4 cm(-0.076 - 0.04)
  const auto pts = join({corridor(-0.116), threat});
  std::vector<Candidate> report;
  const auto plan = pode_closing_guard::plan_dodge(kBody, pts, threat, DodgeParams{}, {}, &report);
  EXPECT_FALSE(plan.has_value());
  EXPECT_EQ(why(report, DodgeKind::kBack), "blocked");
}

TEST(Dodge, DoesNotStepTowardAWallOrAnotherRobot)
{
  const auto threat = person(0.25, 0.0);
  // 왼쪽 벽이 옆 0.20 m: 옆으로 0.12 m 비키면 끝 자리 앞에 4 cm만 남는다
  auto pts = join({wall(-1.0, 0.20, 1.0, 0.20), threat});
  std::vector<Candidate> report;
  auto plan = pode_closing_guard::plan_dodge(kBody, pts, threat, DodgeParams{}, {}, &report);
  ASSERT_TRUE(plan.has_value());
  EXPECT_EQ(plan->kind, DodgeKind::kSideRight);
  EXPECT_EQ(why(report, DodgeKind::kSideLeft), "no_room_beyond");
  // 오른쪽에는 다른 로봇(몸 크기 네모)이 0.25 m에 서 있다: 그쪽으로도 비키지 않는다
  const auto robot = join({wall(-0.06, -0.25, 0.06, -0.25), wall(-0.06, -0.36, 0.06, -0.36),
      wall(-0.06, -0.25, -0.06, -0.36), wall(0.06, -0.25, 0.06, -0.36)});
  pts.insert(pts.end(), robot.begin(), robot.end());
  report.clear();
  plan = pode_closing_guard::plan_dodge(kBody, pts, threat, DodgeParams{}, {}, &report);
  ASSERT_TRUE(plan.has_value());
  EXPECT_NE(plan->kind, DodgeKind::kSideLeft);
  EXPECT_NE(plan->kind, DodgeKind::kSideRight);
  EXPECT_NE(why(report, DodgeKind::kSideRight), "ok");
}

TEST(Dodge, CostmapCanRefuseACandidate)
{
  const auto threat = person(0.25, 0.0);
  const auto pts = join({corridor(), threat});
  // local costmap이 뒤를 막는다(라이다에 안 보이는 것)
  const auto pose_ok = [](const Pose2 & q) {return q.x > -0.05;};
  std::vector<Candidate> report;
  const auto plan = pode_closing_guard::plan_dodge(kBody, pts, threat, DodgeParams{}, pose_ok, &report);
  EXPECT_FALSE(plan.has_value());
  EXPECT_EQ(why(report, DodgeKind::kBack), "costmap");
}

TEST(Dodge, SelfReturnsAreDropped)
{
  // pode1 트레이 기둥처럼 몸 바로 뒤(1 cm)의 점
  const auto posts = join({wall(-0.086, 0.03, -0.086, 0.05), wall(-0.086, -0.05, -0.086, -0.03)});
  const auto kept = pode_closing_guard::drop_self(kBody, posts, 0.02);
  EXPECT_TRUE(kept.empty());
  const auto threat = person(0.25, 0.0);
  const auto pts = pode_closing_guard::drop_self(kBody, join({corridor(), posts, threat}), 0.02);
  const auto plan = pode_closing_guard::plan_dodge(kBody, pts, threat, DodgeParams{});
  ASSERT_TRUE(plan.has_value());
  EXPECT_EQ(plan->kind, DodgeKind::kBack);
}

TEST(Dodge, StepSafeLooksOnlyAtWhatTheMotionApproaches)
{
  const auto behind = wall(-0.09, -0.1, -0.09, 0.1);  // 몸 뒤 1.4 cm
  EXPECT_FALSE(pode_closing_guard::step_safe(kBody, behind, -0.08, 0.0, 0.4, 0.015));
  EXPECT_TRUE(pode_closing_guard::step_safe(kBody, behind, 0.08, 0.0, 0.4, 0.015));
  // 앞에서 다가오는 사람은 뒤로 가는 동안 막지 않는다(멀어지는 점)
  EXPECT_TRUE(pode_closing_guard::step_safe(kBody, person(0.06, 0.0), -0.08, 0.0, 0.4, 0.015));
}

TEST(Dodge, BadParamsStop)
{
  DodgeParams p;
  p.speed = 0.0;
  EXPECT_THROW(pode_closing_guard::check_dodge_params(p), std::runtime_error);
  p = DodgeParams{};
  p.margin_m = std::nan("");
  EXPECT_THROW(pode_closing_guard::check_dodge_params(p), std::runtime_error);
  EXPECT_NO_THROW(pode_closing_guard::check_dodge_params(DodgeParams{}));
}

// 다가오는 것 바로 옆의 다른 물체(카트 다리 등)도 지나는 자리 검사에서 빼지 않는다
TEST(Dodge, AnObjectNextToTheThreatStillBlocksATurn)
{
  const std::vector<Pt> threat{{0.10, 0.0}};
  const std::vector<Pt> pts{{0.10, 0.0}, {0.07, 0.02}};
  std::vector<Candidate> report;
  const auto plan = pode_closing_guard::plan_dodge(kBody, pts, threat, DodgeParams{}, {}, &report);
  ASSERT_TRUE(plan.has_value());
  EXPECT_NE(plan->kind, DodgeKind::kSideLeft);
  EXPECT_NE(plan->kind, DodgeKind::kSideRight);
  EXPECT_EQ(why(report, DodgeKind::kSideLeft), "blocked");
  EXPECT_EQ(why(report, DodgeKind::kSideRight), "blocked");
}

// 몸 안으로 들어온 점: 더 깊이 들어가는 움직임은 막고, 빠져나오는 움직임은 둔다
TEST(Dodge, StepSafeTreatsAPointInsideTheBody)
{
  const std::vector<Pt> inside{{-0.07, 0.0}};
  EXPECT_LT(pode_closing_guard::signed_polygon_distance(kBody, inside[0]), 0.0);
  EXPECT_FALSE(pode_closing_guard::step_safe(kBody, inside, -0.08, 0.0, 0.4, 0.015));
  EXPECT_TRUE(pode_closing_guard::step_safe(kBody, inside, 0.08, 0.0, 0.4, 0.015));
}
