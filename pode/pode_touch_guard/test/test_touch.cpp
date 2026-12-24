// 이미 겹쳐 보이는 물체에서 떨어지거나 나란히 가는 움직임만 받는지(ROS 없음)
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "pode_touch_guard/touch.hpp"
#include "scene.hpp"

using pode_touch_guard::Touch;
using scene::Box;
using scene::Map;

namespace
{
// 몸 왼쪽 옆 3 mm에 앞면이 있는 진열대
constexpr double kGap = 0.003;
const Box kShelf{-0.45, 0.056 + kGap, 0.45, 0.056 + kGap + 0.04};

struct View {double yaw, shift;};

// 칸의 방향과 자리를 바꿔 가며 같은 장면을 본다
std::vector<View> views()
{
  std::vector<View> out;
  for (double yaw : {0.0, 0.2, 0.5, 0.785, 1.2, 1.5708, 2.6, -0.9}) {
    for (double shift : {0.0, 0.003, 0.006, 0.009}) {
      out.push_back({yaw, shift});
    }
  }
  return out;
}

std::string first(const Map & m, const std::vector<pode_touch_guard::Pose> & ahead)
{
  Touch t(scene::body());
  return t.check(m.grid(), m.at(0, 0), ahead);
}

bool has(const std::string & why, const char * word) {return why.find(word) != std::string::npos;}
}  // namespace

TEST(Touch, nothing_near_lets_every_move_through)
{
  Map m;
  EXPECT_EQ(first(m, m.to(-0.15, 0.0)), "");
  EXPECT_EQ(first(m, m.to(0.20, 0.05, 0.4)), "");
}

TEST(Touch, moving_along_or_away_from_a_shelf_it_seems_to_touch_is_let_through)
{
  int seemed = 0;
  for (const auto & v : views()) {
    Map m(v.yaw, v.shift);
    m.add(kShelf);
    Touch t(scene::body());
    EXPECT_EQ(t.check(m.grid(), m.at(0, 0), m.to(-0.15, 0.0)), "") << v.yaw << ' ' << v.shift;
    seemed += t.faces() > 0;
    EXPECT_EQ(first(m, m.to(0.20, 0.0)), "") << v.yaw << ' ' << v.shift;
    EXPECT_EQ(first(m, m.to(0.0, -0.05)), "") << v.yaw << ' ' << v.shift;
  }
  EXPECT_GT(seemed, 16);  // 거의 모든 장면에서 칸이 몸과 겹쳐 보인다(보통 검사라면 모두 거절)
}

TEST(Touch, getting_closer_to_that_shelf_is_refused)
{
  for (const auto & v : views()) {
    Map m(v.yaw, v.shift);
    m.add(kShelf);
    // 옆으로 1 cm 다가가기, 진열대 쪽으로 도는 회전, 비스듬한 후진. 모두 실제로 닿는다
    EXPECT_NE(first(m, m.to(0.0, 0.010)), "") << v.yaw << ' ' << v.shift;
    EXPECT_NE(first(m, m.to(0.0, 0.0, 0.35)), "") << v.yaw << ' ' << v.shift;
    EXPECT_NE(first(m, m.to(-0.10, 0.015)), "") << v.yaw << ' ' << v.shift;
  }
}

TEST(Touch, something_new_behind_is_refused_with_or_without_a_shelf_beside)
{
  for (const auto & v : views()) {
    for (bool shelf : {false, true}) {
      Map m(v.yaw, v.shift);
      if (shelf) {
        m.add(kShelf);
      }
      m.add({-0.176, -0.04, -0.136, 0.04});  // 꼬리 6 cm 뒤의 상자
      EXPECT_NE(first(m, m.to(-0.10, 0.0)), "") << v.yaw << ' ' << v.shift;
      EXPECT_EQ(first(m, m.to(-0.035, 0.0)), "") << v.yaw << ' ' << v.shift;
    }
  }
}

TEST(Touch, something_that_sticks_out_of_the_shelf_is_not_taken_for_the_shelf)
{
  for (const auto & v : views()) {
    Map m(v.yaw, v.shift);
    m.add(kShelf);
    m.add({-0.20, 0.056 + kGap - 0.025, -0.14, 0.056 + kGap});  // 앞면에 붙어 2.5 cm 튀어나온 상자
    const std::string why = first(m, m.to(-0.12, 0.0));
    EXPECT_TRUE(has(why, "new")) << v.yaw << ' ' << v.shift << ' ' << why;
  }
}

TEST(Touch, another_thing_past_the_end_of_the_shelf_on_the_same_line_is_new)
{
  for (const auto & v : views()) {
    Map m(v.yaw, v.shift);
    m.add({-0.10, 0.056 + kGap, 0.45, 0.056 + kGap + 0.04});
    m.add({-0.30, 0.054, -0.20, 0.094});  // 10 cm 떨어져 있고 진열대 앞면보다 5 mm만 앞이다: 20 cm 물러나면 닿는다
    EXPECT_NE(first(m, m.to(-0.20, 0.0)), "") << v.yaw << ' ' << v.shift;
    EXPECT_EQ(first(m, m.to(-0.10, 0.0)), "") << v.yaw << ' ' << v.shift;
  }
}

TEST(Touch, a_shelf_that_goes_on_out_of_the_first_view_stays_the_same_shelf)
{
  for (const auto & v : views()) {
    Map m(v.yaw, v.shift);
    m.add({-0.85, 0.056 + kGap, 0.45, 0.056 + kGap + 0.04});
    Touch t(scene::body());
    for (double x = 0.0; x > -0.35; x -= 0.01) {  // 에이전트의 한 단계는 뒤로 0.15 m까지다
      ASSERT_EQ(t.check(m.grid(), m.at(x, 0), {m.at(x - 0.05, 0), m.at(x - 0.10, 0)}), "")
        << v.yaw << ' ' << v.shift << ' ' << x;
    }
  }
}

TEST(Touch, something_that_appears_on_the_way_is_refused)
{
  Map m(0.3, 0.004);
  m.add(kShelf);
  Touch t(scene::body());
  EXPECT_EQ(t.check(m.grid(), m.at(0, 0), m.to(-0.12, 0.0)), "");
  m.add({-0.19, -0.05, -0.17, 0.03});
  EXPECT_NE(t.check(m.grid(), m.at(-0.02, 0), m.to(-0.12, 0.0)), "");
}

TEST(Touch, small_steps_towards_the_shelf_add_up)
{
  for (const auto & v : views()) {
    Map m(v.yaw, v.shift);
    m.add(kShelf);
    Touch t(scene::body());
    double y = 0.0;
    while (y < 0.02 && t.check(m.grid(), m.at(0, y), {m.at(0, y + 0.0005)}).empty()) {
      y += 0.0005;
    }
    EXPECT_LE(y, kGap + 0.0125) << v.yaw << ' ' << v.shift;
    if (t.faces() > 0) {
      EXPECT_LE(y, Touch::kSlack + 1e-6) << v.yaw << ' ' << v.shift;
    }
  }
}

TEST(Touch, a_post_it_seems_to_touch_can_be_left_but_not_pushed)
{
  int seemed = 0;
  for (const auto & v : views()) {
    Map m(v.yaw, v.shift);
    m.add({0.043, -0.004, 0.051, 0.004});  // 코앞 3 mm의 가는 기둥
    Touch t(scene::body());
    EXPECT_EQ(t.check(m.grid(), m.at(0, 0), m.to(-0.10, 0.0)), "") << v.yaw << ' ' << v.shift;
    seemed += t.loose() > 0;
    EXPECT_NE(first(m, m.to(0.02, 0.0)), "") << v.yaw << ' ' << v.shift;
  }
  EXPECT_GT(seemed, 8);
}

TEST(Touch, a_new_goal_starts_from_where_the_robot_is)
{
  Map m;
  m.add(kShelf);
  Touch t(scene::body());
  t.check(m.grid(), m.at(0, 0), {});
  t.reset();
  EXPECT_EQ(t.faces() + t.loose(), 0);
  Map clear;
  EXPECT_EQ(t.check(clear.grid(), clear.at(0, 0), {}), "");
  // 처음에 겹친 것이 없었으면 겹치는 자리는 모두 거절한다
  EXPECT_NE(t.check(m.grid(), m.at(0, 0.02), {}), "");
}

TEST(Touch, a_body_that_starts_deep_in_a_shelf_may_only_leave_it)
{
  Map m;
  m.add({-0.45, 0.026, 0.45, 0.066});  // 몸 안으로 3 cm
  EXPECT_EQ(first(m, m.to(0.0, -0.08)), "");
  EXPECT_NE(first(m, m.to(-0.10, 0.0)), "");
  EXPECT_NE(first(m, m.to(0.0, 0.01)), "");
}

TEST(Touch, outside_the_costmap_is_refused)
{
  Map m;
  Touch t(scene::body());
  EXPECT_TRUE(has(t.check(m.grid(), m.at(0.98, 0.0), {}), "leaves"));
}

TEST(Touch, a_footprint_without_an_area_stops_the_start)
{
  EXPECT_THROW(Touch({{0, 0}, {1, 0}}), std::runtime_error);
  EXPECT_THROW(Touch({}), std::runtime_error);
}
