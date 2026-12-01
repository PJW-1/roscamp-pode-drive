#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "pode_rl_controller/observation.hpp"
#include "pode_rl_controller/vision_adapter.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

using pode_rl_controller::HeldTarget;
using pode_rl_controller::VisionKind;
using pode_rl_controller::VisionMsgResult;
using pode_rl_controller::VisionStampMode;
using pode_rl_controller::VisionTracker;
using vision_msgs::msg::Detection3DArray;

namespace
{
YAML::Node cases()
{
  return YAML::LoadFile(std::string(VISION_FIXTURE));
}

HeldTarget held_of(const YAML::Node & c)
{
  HeldTarget t;
  t.has = c["has_target"].as<bool>();
  if (t.has) {
    EXPECT_TRUE(pode_rl_controller::vision_kind(c["kind"].as<std::string>(), t.kind));
  }
  t.distance_m = c["distance_m"].as<double>();
  t.bearing_rad = c["bearing_rad"].as<double>();
  t.age_s = c["age_s"].as<double>();
  return t;
}

builtin_interfaces::msg::Time stamp(double s)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(std::floor(s));
  t.nanosec = static_cast<uint32_t>(std::llround((s - std::floor(s)) * 1e9));
  return t;
}

Detection3DArray msg(
  const std::string & class_id, double x, double y, double stamp_s = 0.0,
  const std::string & frame = "base_link")
{
  Detection3DArray m;
  m.header.frame_id = frame;
  m.header.stamp = stamp(stamp_s);
  vision_msgs::msg::Detection3D d;
  vision_msgs::msg::ObjectHypothesisWithPose h;
  h.hypothesis.class_id = class_id;
  h.hypothesis.score = 0.9;
  d.results.push_back(h);
  d.bbox.center.position.x = x;
  d.bbox.center.position.y = y;
  m.detections.push_back(d);
  return m;
}

Detection3DArray empty_msg(const std::string & frame = "base_link")
{
  Detection3DArray m;
  m.header.frame_id = frame;
  return m;
}

const std::vector<float> kZero(8, 0.0f);
}  // namespace

// ---- V 8칸: Python과 같은 사례 파일(expected만, 거울은 학습 전용) ----
TEST(VisionBlock, MatchesTheSharedCases)
{
  const YAML::Node f = cases();
  ASSERT_EQ(f["dim"].as<int>(), pode_rl_controller::kVisionDim);
  ASSERT_EQ(f["names"].as<std::vector<std::string>>(), pode_rl_controller::vision_names());
  EXPECT_DOUBLE_EQ(f["dist_scale_m"].as<double>(), pode_rl_controller::kVisionDistScale);
  EXPECT_DOUBLE_EQ(f["max_age_s"].as<double>(), pode_rl_controller::kVisionMaxAge);
  const double tol = f["tolerance"].as<double>();
  ASSERT_GE(f["cases"].size(), 6u);
  for (const auto & c : f["cases"]) {
    const std::string name = c["name"].as<std::string>();
    const auto got = pode_rl_controller::vision_block(held_of(c));
    const auto want = c["expected"].as<std::vector<double>>();
    ASSERT_EQ(got.size(), want.size()) << name;
    for (size_t i = 0; i < want.size(); ++i) {
      EXPECT_NEAR(got[i], want[i], tol) << name << " entry " << i;
    }
  }
}

TEST(VisionBlock, KindNamesAreTheMessageClassIds)
{
  VisionKind k = VisionKind::person;
  EXPECT_TRUE(pode_rl_controller::vision_kind("cart", k));
  EXPECT_EQ(k, VisionKind::cart);
  EXPECT_TRUE(pode_rl_controller::vision_kind("amr_pode", k));
  EXPECT_EQ(k, VisionKind::robot);
  EXPECT_TRUE(pode_rl_controller::vision_kind("person", k));
  EXPECT_EQ(k, VisionKind::person);
  for (const char * other : {"unknown", "camera_lost", "robot", "Person", ""}) {
    EXPECT_FALSE(pode_rl_controller::vision_kind(other, k)) << other;
  }
}

TEST(VisionBlock, NonFiniteAgeGivesZeros)
{
  HeldTarget t{true, VisionKind::person, 0.5, 0.1, std::numeric_limits<double>::quiet_NaN()};
  EXPECT_EQ(pode_rl_controller::vision_block(t), kZero);
}

// ---- 어댑터: Detection3DArray -> 붙잡은 목표 ----
TEST(VisionAdapter, ParametersAreChecked)
{
  EXPECT_EQ(pode_rl_controller::parse_vision_stamp_mode("receipt"), VisionStampMode::receipt);
  EXPECT_EQ(pode_rl_controller::parse_vision_stamp_mode("header"), VisionStampMode::header);
  EXPECT_THROW(pode_rl_controller::parse_vision_stamp_mode("Header"), std::runtime_error);
  EXPECT_THROW(pode_rl_controller::parse_vision_stamp_mode(""), std::runtime_error);
  EXPECT_DOUBLE_EQ(pode_rl_controller::check_vision_fixed_delay(0.2), 0.2);
  EXPECT_DOUBLE_EQ(pode_rl_controller::check_vision_fixed_delay(0.0), 0.0);
  EXPECT_THROW(pode_rl_controller::check_vision_fixed_delay(-0.01), std::runtime_error);
  EXPECT_THROW(
    pode_rl_controller::check_vision_fixed_delay(std::numeric_limits<double>::infinity()),
    std::runtime_error);
  EXPECT_THROW(VisionTracker("", VisionStampMode::receipt, 0.2), std::runtime_error);
}

TEST(VisionAdapter, NothingReceivedHasNoTarget)
{
  VisionTracker v("base_link", VisionStampMode::receipt, 0.2);
  EXPECT_FALSE(v.held(10.0).has);
  EXPECT_EQ(pode_rl_controller::vision_block(v.held(10.0)), kZero);
}

TEST(VisionAdapter, TargetSetsKindDistanceBearingAndReceiptAge)
{
  VisionTracker v("base_link", VisionStampMode::receipt, 0.2);
  // header stamp는 receipt 방식에서 쓰지 않는다
  EXPECT_EQ(v.receive(msg("person", 0.6, 0.8, 3.0), 10.0), VisionMsgResult::target);
  const HeldTarget t = v.held(10.1);
  EXPECT_TRUE(t.has);
  EXPECT_EQ(t.kind, VisionKind::person);
  EXPECT_DOUBLE_EQ(t.distance_m, 1.0);
  EXPECT_DOUBLE_EQ(t.bearing_rad, std::atan2(0.8, 0.6));
  EXPECT_NEAR(t.age_s, 0.3, 1e-9);
}

TEST(VisionAdapter, BearingIsLeftPositive)
{
  VisionTracker v("base_link", VisionStampMode::receipt, 0.2);
  v.receive(msg("cart", 0.0, -0.5), 1.0);
  EXPECT_DOUBLE_EQ(v.held(1.0).bearing_rad, -M_PI / 2);
  EXPECT_EQ(v.held(1.0).kind, VisionKind::cart);
  v.receive(msg("amr_pode", -1.0, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(v.held(1.0).bearing_rad, M_PI);
  EXPECT_EQ(v.held(1.0).kind, VisionKind::robot);
}

TEST(VisionAdapter, HeaderModeAgesFromTheStamp)
{
  VisionTracker v("base_link", VisionStampMode::header, 0.2);
  v.receive(msg("person", 1.0, 0.0, 9.75), 10.0);
  EXPECT_NEAR(v.held(10.0).age_s, 0.25, 1e-9);
  EXPECT_NEAR(v.held(10.25).age_s, 0.5, 1e-9);
}

TEST(VisionAdapter, AStampAheadOfNowReadsAgeZero)
{
  VisionTracker v("base_link", VisionStampMode::header, 0.2);
  v.receive(msg("person", 1.0, 0.0, 10.3), 10.0);
  EXPECT_DOUBLE_EQ(v.held(10.0).age_s, 0.0);
}

TEST(VisionAdapter, NoneDropsTheTarget)
{
  VisionTracker v("base_link", VisionStampMode::receipt, 0.2);
  v.receive(msg("person", 1.0, 0.0), 10.0);
  EXPECT_EQ(v.receive(empty_msg(), 10.05), VisionMsgResult::none);
  EXPECT_FALSE(v.held(10.05).has);
  EXPECT_EQ(pode_rl_controller::vision_block(v.held(10.05)), kZero);
}

TEST(VisionAdapter, UnknownAndCameraLostKeepTheTargetAndItAges)
{
  for (const char * id : {"unknown", "camera_lost"}) {
    // 고정 지연 0.25 s: 경계의 나이가 이진수로 정확히 0.5가 되게 고른 값
    VisionTracker v("base_link", VisionStampMode::receipt, 0.25);
    v.receive(msg("cart", 0.5, 0.0), 10.0);
    EXPECT_EQ(v.receive(msg(id, 0.0, 0.0), 10.125), VisionMsgResult::kept) << id;
    const HeldTarget t = v.held(10.125);
    EXPECT_TRUE(t.has) << id;
    EXPECT_EQ(t.kind, VisionKind::cart) << id;
    EXPECT_DOUBLE_EQ(t.distance_m, 0.5) << id;
    EXPECT_DOUBLE_EQ(t.age_s, 0.375) << id;
    // 받은 뒤 0.25 s = 나이 0.5 s는 아직 유효, 그 뒤는 8칸 모두 0
    EXPECT_FLOAT_EQ(pode_rl_controller::vision_block(v.held(10.25))[0], 1.0f) << id;
    EXPECT_FLOAT_EQ(pode_rl_controller::vision_block(v.held(10.25))[7], 1.0f) << id;
    EXPECT_EQ(pode_rl_controller::vision_block(v.held(10.26)), kZero) << id;
  }
}

TEST(VisionAdapter, AnotherFrameIsIgnored)
{
  VisionTracker v("base_link", VisionStampMode::receipt, 0.2);
  v.receive(msg("cart", 0.5, 0.0), 10.0);
  EXPECT_EQ(v.receive(msg("person", 1.0, 1.0, 0.0, "camera_link"), 10.1),
    VisionMsgResult::wrong_frame);
  EXPECT_EQ(v.receive(empty_msg("pode1/base_link"), 10.1), VisionMsgResult::wrong_frame);
  EXPECT_EQ(v.receive(empty_msg(""), 10.1), VisionMsgResult::wrong_frame);
  const HeldTarget t = v.held(10.1);
  EXPECT_TRUE(t.has);
  EXPECT_EQ(t.kind, VisionKind::cart);
  EXPECT_NEAR(t.age_s, 0.3, 1e-9);
  VisionTracker none_yet("base_link", VisionStampMode::receipt, 0.2);
  none_yet.receive(msg("person", 1.0, 0.0, 0.0, "map"), 1.0);
  EXPECT_FALSE(none_yet.held(1.0).has);
}

TEST(VisionAdapter, MalformedMessagesAreIgnored)
{
  VisionTracker v("base_link", VisionStampMode::receipt, 0.2);
  v.receive(msg("cart", 0.5, 0.0), 10.0);
  Detection3DArray no_result = msg("person", 1.0, 0.0);
  no_result.detections[0].results.clear();
  EXPECT_EQ(v.receive(no_result, 10.1), VisionMsgResult::malformed);
  EXPECT_EQ(v.receive(msg("dog", 1.0, 0.0), 10.1), VisionMsgResult::malformed);
  EXPECT_EQ(v.receive(msg("person", std::nan(""), 0.0), 10.1), VisionMsgResult::malformed);
  EXPECT_EQ(
    v.receive(msg("person", 1.0, std::numeric_limits<double>::infinity()), 10.1),
    VisionMsgResult::malformed);
  const HeldTarget t = v.held(10.1);
  EXPECT_TRUE(t.has);
  EXPECT_EQ(t.kind, VisionKind::cart);
}

TEST(VisionAdapter, ClearForgetsTheTarget)
{
  VisionTracker v("base_link", VisionStampMode::receipt, 0.2);
  v.receive(msg("cart", 0.5, 0.0), 10.0);
  v.clear();
  EXPECT_FALSE(v.held(10.0).has);
}

// ---- 붙잡은 목표 -> 관측의 V 칸: 있음, 없음(NONE), 만료 ----
TEST(VisionAdapter, TrackerToBlockEndToEnd)
{
  VisionTracker v("base_link", VisionStampMode::receipt, 0.2);
  v.receive(msg("person", 0.4, 0.0), 10.0);
  const std::vector<float> have = pode_rl_controller::vision_block(v.held(10.1));
  const std::vector<float> want{1.0f, 1.0f, 0.0f, 0.0f, 0.2f, 0.0f, 1.0f, 0.6f};
  ASSERT_EQ(have.size(), want.size());
  for (size_t i = 0; i < want.size(); ++i) {
    EXPECT_NEAR(have[i], want[i], 1e-6) << i;
  }
  EXPECT_EQ(pode_rl_controller::vision_block(v.held(10.35)), kZero);
  v.receive(empty_msg(), 10.36);
  EXPECT_EQ(pode_rl_controller::vision_block(v.held(10.36)), kZero);
}
