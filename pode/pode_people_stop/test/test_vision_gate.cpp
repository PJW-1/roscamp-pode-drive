// 비전 종류 게이트(vision_kind_gate)의 시험. ROS 없이 돈다
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "pode_people_stop/vision_gate.hpp"

namespace pp = pode_people_stop;

namespace
{

// 로봇 (0, 0) yaw 0, 경로는 x축. 띠는 PeopleStop::band와 같은 길이(front + slow_m)
struct Scene
{
  pp::PeopleParams p;
  pp::VisionGateParams g;
  std::vector<pp::Point2> line;
  pp::Point2 robot{0.0, 0.0};
  double yaw{0.0};
  double now{100.0};
  double received{99.9};

  Scene()
  {
    g.enabled = true;
    line = pp::bandLine({{0.0, 0.0}, {2.0, 0.0}}, 0.0, 0.0, p.front + p.slow_m, 0.0);
  }

  pp::VisionGateResult run(const std::vector<pp::VisionDetection> & d) const
  {
    return pp::visionGate(g, now, received, d, {line}, robot, yaw, p.front, p.half_width);
  }
};

// 정지 거리 안(몸 앞면에서 0.10 m) 경로 위
pp::VisionDetection at(const std::string & kind, double score = 0.9, double x = 0.14, double y = 0.0)
{
  return {kind, score, x, y};
}

}  // namespace

TEST(VisionGate, OffAlwaysKeepsTheCurrentWait)
{
  Scene s;
  s.g.enabled = false;
  const auto r = s.run({at("object")});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "off");
}

TEST(VisionGate, DefaultIsOff)
{
  EXPECT_FALSE(pp::VisionGateParams().enabled);
  EXPECT_DOUBLE_EQ(pp::VisionGateParams().stale_s, 0.5);
  EXPECT_DOUBLE_EQ(pp::VisionGateParams().score_min, 0.5);
}

TEST(VisionGate, ObjectInBandBlocksAtOnce)
{
  const auto r = Scene().run({at("object")});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::GATE_BLOCK);
  EXPECT_STREQ(r.reason, "object_in_band");
}

TEST(VisionGate, RobotInBandBlocksAtOnce)
{
  const auto r = Scene().run({at("robot")});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::GATE_BLOCK);
  EXPECT_STREQ(r.reason, "robot_in_band");
}

TEST(VisionGate, PersonInBandWaits)
{
  const auto r = Scene().run({at("person")});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "person_in_band");
}

TEST(VisionGate, UnknownInBandWaits)
{
  const auto r = Scene().run({at("unknown", 0.0)});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "unknown_in_band");
}

TEST(VisionGate, LowScoreObjectWaits)
{
  const auto r = Scene().run({at("object", 0.49)});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "low_score_in_band");
}

TEST(VisionGate, ScoreAtTheThresholdCounts)
{
  const auto r = Scene().run({at("object", 0.5)});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::GATE_BLOCK);
}

TEST(VisionGate, StaleMessageWaits)
{
  Scene s;
  s.received = s.now - 0.51;
  const auto r = s.run({at("object")});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "stale");
}

TEST(VisionGate, MessageExactlyStaleSOldStillCounts)
{
  Scene s;
  s.received = s.now - 0.5;
  EXPECT_EQ(s.run({at("object")}).verdict, pp::VisionVerdict::GATE_BLOCK);
}

TEST(VisionGate, NeverReceivedWaits)
{
  Scene s;
  s.received = -1.0;
  const auto r = s.run({at("object")});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "stale");
}

TEST(VisionGate, ReceivedInTheFutureWaits)
{
  // 단조 시계에서는 없어야 하는 일: 믿지 않는다
  Scene s;
  s.received = s.now + 0.1;
  EXPECT_STREQ(s.run({at("object")}).reason, "stale");
}

TEST(VisionGate, CameraLostWaits)
{
  const auto r = Scene().run({{"camera_lost", 0.0, 0.0, 0.0}});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "camera_lost");
}

TEST(VisionGate, ScanLostWaitsEvenWithAnObject)
{
  const auto r = Scene().run({at("object"), {"scan_lost", 0.0, 0.0, 0.0}});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "scan_lost");
}

TEST(VisionGate, ObjectOutsideTheBandHasNoEffect)
{
  Scene s;
  // 옆(띠 반폭 0.076 밖)과 띠 끝 너머(front + slow_m = 0.34 너머)
  const auto side = s.run({at("object", 0.9, 0.14, 0.12)});
  EXPECT_EQ(side.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(side.reason, "no_kind_in_band");
  const auto far = s.run({at("object", 0.9, 0.60, 0.0)});
  EXPECT_EQ(far.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(far.reason, "no_kind_in_band");
  // 몸 뒤
  EXPECT_EQ(s.run({at("object", 0.9, -0.10, 0.0)}).verdict, pp::VisionVerdict::KEEP_WAIT);
}

TEST(VisionGate, EmptyFreshMessageWaits)
{
  // 라이다는 무언가를 보았는데 비전은 띠 안에 아무것도 없다: 모름
  const auto r = Scene().run({});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "no_kind_in_band");
}

TEST(VisionGate, PersonAndObjectTogetherWaitPersonFirst)
{
  const auto r = Scene().run({at("object", 0.9, 0.14, 0.0), at("person", 0.9, 0.25, 0.02)});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "person_in_band");
}

TEST(VisionGate, LowScorePersonStillWaits)
{
  const auto r = Scene().run({at("person", 0.1)});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "person_in_band");
}

TEST(VisionGate, PersonOutsideTheBandDoesNotHoldBackAnObjectInside)
{
  const auto r = Scene().run({at("object"), at("person", 0.9, 0.14, 0.30)});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::GATE_BLOCK);
}

TEST(VisionGate, DetectionIsTakenFromBaseFootprintToTheMapFrame)
{
  // 로봇이 (1, 1)에서 +y(왼쪽 90도)를 본다. 경로도 +y. 앞 0.14 m 물체는 map (1, 1.14)
  Scene s;
  s.robot = {1.0, 1.0};
  s.yaw = M_PI / 2.0;
  s.line = pp::bandLine({{1.0, 1.0}, {1.0, 3.0}}, 1.0, 1.0, s.p.front + s.p.slow_m, 0.0);
  EXPECT_EQ(s.run({at("object")}).verdict, pp::VisionVerdict::GATE_BLOCK);
  // base_footprint 왼쪽 +0.14는 map에서 -x 쪽: 띠 밖
  EXPECT_EQ(s.run({at("object", 0.9, 0.0, 0.14)}).verdict, pp::VisionVerdict::KEEP_WAIT);
}

TEST(VisionGate, AnyOfSeveralBandsCountsAndAPersonInTheOtherBandStillWins)
{
  // 기다림 고정 띠(x축)와 지금 경로의 띠(+y축)를 같이 볼 때
  Scene s;
  const auto turn = pp::bandLine({{0.0, 0.0}, {0.0, 2.0}}, 0.0, 0.0, s.p.front + s.p.slow_m, 0.0);
  const std::vector<std::vector<pp::Point2>> both{s.line, turn};
  auto run = [&](const std::vector<pp::VisionDetection> & d) {
      return pp::visionGate(s.g, s.now, s.received, d, both, s.robot, s.yaw, s.p.front,
               s.p.half_width);
    };
  // 지금 띠에만 있는 물체도 센다
  EXPECT_EQ(run({at("object", 0.9, 0.0, 0.14)}).verdict, pp::VisionVerdict::GATE_BLOCK);
  // 고정 띠의 물체와 지금 띠의 사람: 사람 우선
  const auto r = run({at("object"), at("person", 0.9, 0.0, 0.14)});
  EXPECT_EQ(r.verdict, pp::VisionVerdict::KEEP_WAIT);
  EXPECT_STREQ(r.reason, "person_in_band");
}

TEST(VisionGate, TheGoalEndsOnlyOnceTheRobotStands)
{
  // 게이트가 막아도 controller_server가 넘긴 속도가 정지 문턱 아래일 때만 끝낸다
  const pp::VisionGateParams p;
  EXPECT_TRUE(pp::visionStanding(p, 0.0, 0.0));
  EXPECT_TRUE(pp::visionStanding(p, 0.009, -0.04));
  EXPECT_FALSE(pp::visionStanding(p, 0.011, 0.0));
  EXPECT_FALSE(pp::visionStanding(p, -0.011, 0.0));
  EXPECT_FALSE(pp::visionStanding(p, 0.0, 0.06));
  EXPECT_FALSE(pp::visionStanding(p, 0.0, -0.06));
}
