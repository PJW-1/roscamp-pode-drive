// 플러그인 둘: 진짜 RPP를 안에 넣은 TouchShim과, 받은 costmap으로 물러나는 TouchBackUp
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "pode_touch_guard/ros.hpp"
#include "pode_touch_guard/touch_back_up.hpp"
#include "pode_touch_guard/touch_shim.hpp"
#include "scene.hpp"
#include "tf2_ros/buffer.h"

using nav2_behaviors::Status;
using scene::Box;
using scene::Map;

namespace
{
constexpr char kRpp[] = "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController";
constexpr char kBody[] =
  "[[0.040, 0.021], [0.036, 0.031], [0.029, 0.056], [-0.029, 0.056], [-0.049, 0.049], "
  "[-0.071, 0.042], [-0.076, 0.037], [-0.076, -0.037], [-0.071, -0.042], [-0.049, -0.049], "
  "[-0.029, -0.056], [0.029, -0.056], [0.036, -0.031], [0.040, -0.021]]";
const Box kShelf{-0.45, 0.059, 0.45, 0.099};
const Box kBehind{-0.176, -0.04, -0.136, 0.04};

class Checker : public nav2_core::GoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(
    const geometry_msgs::msg::Pose &, const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &) override {return false;}
  bool getTolerances(geometry_msgs::msg::Pose & p, geometry_msgs::msg::Twist &) override
  {
    p.position.x = p.position.y = 0.02;
    return true;
  }
};

void tfSet(tf2_ros::Buffer & tf, const std::string & a, const std::string & b, double x, double y)
{
  geometry_msgs::msg::TransformStamped m;
  m.header.frame_id = a;
  m.child_frame_id = b;
  m.transform.translation.x = x;
  m.transform.translation.y = y;
  m.transform.rotation.w = 1.0;
  tf.setTransform(m, "test", true);
}

class Plugins : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  static std::string tag()
  {
    static int serial = 0;
    return std::to_string(serial++);
  }
};

// ---- TouchShim ----
struct Shim
{
  explicit Shim(const std::string & tag, double speed = 0.05, bool back = true)
  {
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("touch_shim" + tag);
    tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf->setUsingDedicatedThread(true);
    tfSet(*tf, "map", "odom", 0.0, 0.0);
    costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("touch_costmap" + tag);
    costmap->set_parameter(rclcpp::Parameter("global_frame", std::string("odom")));
    costmap->set_parameter(rclcpp::Parameter("robot_base_frame", std::string("base")));
    costmap->set_parameter(rclcpp::Parameter("width", 2));
    costmap->set_parameter(rclcpp::Parameter("height", 2));
    costmap->set_parameter(rclcpp::Parameter("resolution", scene::kRes));
    costmap->set_parameter(rclcpp::Parameter("origin_x", -1.0));
    costmap->set_parameter(rclcpp::Parameter("origin_y", -1.0));
    costmap->set_parameter(rclcpp::Parameter("footprint", std::string(kBody)));
    costmap->set_parameter(rclcpp::Parameter("footprint_padding", 0.0));
    costmap->on_configure(rclcpp_lifecycle::State());
    const std::string n = "G.";
    node->declare_parameter(n + "touch_inner_controller", std::string(kRpp));
    node->declare_parameter(n + "touch_look_s", back ? 2.0 : 1.0);
    node->declare_parameter(n + "desired_linear_vel", speed);
    node->declare_parameter(n + "lookahead_dist", 0.10);
    node->declare_parameter(n + "min_lookahead_dist", 0.10);
    node->declare_parameter(n + "max_lookahead_dist", 0.25);
    node->declare_parameter(n + "use_collision_detection", false);
    node->declare_parameter(n + "use_cost_regulated_linear_velocity_scaling", false);
    node->declare_parameter(n + "use_rotate_to_heading", !back);
    node->declare_parameter(n + "allow_reversing", back);
    node->declare_parameter(n + "transform_tolerance", 0.2);
    node->declare_parameter("controller_frequency", 20.0);
    shim = std::make_shared<pode_touch_guard::TouchShim>();
    shim->configure(node, "G", tf, costmap);
    shim->activate();
  }

  void show(const Map & m)
  {
    auto * c = costmap->getCostmap();
    ASSERT_EQ(c->getSizeInCellsX(), static_cast<unsigned int>(scene::kSide));
    std::copy(m.cost.begin(), m.cost.end(), c->getCharMap());
  }

  void go(double x, double y)
  {
    nav_msgs::msg::Path p;
    p.header.frame_id = "map";
    for (int i = 0; i <= 20; ++i) {
      geometry_msgs::msg::PoseStamped q;
      q.header = p.header;
      q.pose.position.x = x * i / 20;
      q.pose.position.y = y * i / 20;
      q.pose.orientation.w = 1.0;
      p.poses.push_back(q);
    }
    shim->setPlan(p);
  }

  std::string step(double x = 0.0, double y = 0.0)
  {
    tfSet(*tf, "odom", "base", x, y);
    geometry_msgs::msg::PoseStamped at;
    at.header.frame_id = "odom";
    at.pose.position.x = x;
    at.pose.position.y = y;
    at.pose.orientation.w = 1.0;
    try {
      v = shim->computeVelocityCommands(at, geometry_msgs::msg::Twist(), &checker).twist.linear.x;
      return "";
    } catch (const nav2_core::NoValidControl & e) {
      return e.what();
    }
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap;
  std::shared_ptr<pode_touch_guard::TouchShim> shim;
  Checker checker;
  double v{0.0};
};

TEST_F(Plugins, the_shim_backs_along_a_shelf_and_stops_for_what_is_behind)
{
  Shim s(tag());
  Map m;
  m.add(kShelf);
  s.show(m);
  s.go(-0.15, 0.0);
  EXPECT_EQ(s.step(), "");
  EXPECT_LT(s.v, 0.0);
  m.add(kBehind);
  s.show(m);
  EXPECT_NE(s.step(-0.01).find("new"), std::string::npos);
}

TEST_F(Plugins, the_shim_does_not_steer_into_the_shelf)
{
  Shim s(tag());
  Map m;
  m.add(kShelf);
  s.show(m);
  s.go(-0.12, 0.05);
  EXPECT_NE(s.step(), "");
}

TEST_F(Plugins, the_shim_looks_no_farther_than_the_end_of_the_path)
{
  Shim s(tag());
  Map m;
  m.add(kBehind);  // 꼬리 6 cm 뒤
  s.show(m);
  s.go(-0.03, 0.0);
  EXPECT_EQ(s.step(), "");
  s.go(-0.09, 0.0);
  EXPECT_NE(s.step(), "");
}

TEST_F(Plugins, a_new_path_for_the_same_goal_keeps_the_first_place_and_the_end_of_the_goal_clears_it)
{
  Shim s(tag());
  Map m;
  m.add(kShelf);
  s.show(m);
  s.go(-0.15, 0.0);
  EXPECT_EQ(s.step(), "");
  s.go(-0.15, 0.0);
  EXPECT_NE(s.step(0.0, 0.004), "");  // 4 mm 다가선 자리: 경로를 다시 받아도 거절한다
  s.shim->reset();
  s.go(-0.15, 0.0);
  EXPECT_EQ(s.step(0.0, 0.002), "");
}

TEST_F(Plugins, the_shim_needs_an_inner_controller)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("touch_empty" + tag());
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  pode_touch_guard::TouchShim shim;
  EXPECT_THROW(shim.configure(node, "G", tf, nullptr), std::runtime_error);
}

TEST_F(Plugins, both_plugins_load_by_name)
{
  pluginlib::ClassLoader<nav2_core::Controller> c("nav2_core", "nav2_core::Controller");
  EXPECT_NE(c.createSharedInstance("pode_touch_guard::TouchShim"), nullptr);
  pluginlib::ClassLoader<nav2_core::Behavior> b("nav2_core", "nav2_core::Behavior");
  EXPECT_NE(b.createSharedInstance("pode_touch_guard::TouchBackUp"), nullptr);
}

// ---- TouchBackUp: 지도를 토픽으로 받고 속도를 cmd_vel로 낸다 ----
struct Back
{
  explicit Back(const std::string & tag, const std::string & body = kBody, double stale_s = 2.0)
  {
    node = std::make_shared<nav2_util::LifecycleNode>("touch_back" + tag);
    node->declare_parameter("cycle_frequency", 10.0);
    node->declare_parameter("local_frame", std::string("odom"));
    node->declare_parameter("global_frame", std::string("map"));
    node->declare_parameter("robot_base_frame", std::string("base"));
    node->declare_parameter("transform_tolerance", 0.1);
    node->declare_parameter("simulate_ahead_time", 2.0);
    node->declare_parameter("local_costmap_topic", "costmap_raw" + tag);
    node->declare_parameter("B.footprint", body);
    node->declare_parameter("B.patience_s", 0.3);
    node->declare_parameter("B.stale_s", stale_s);
    tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf->setUsingDedicatedThread(true);
    at(0.0, 0.0);
    other = std::make_shared<rclcpp::Node>("touch_back_other" + tag);
    pub = other->create_publisher<nav2_msgs::msg::Costmap>(
      "costmap_raw" + tag, rclcpp::QoS(1).transient_local().reliable());
    back.configure(node, "B", tf, nullptr, nullptr);
    node->configure();
    node->activate();
    back.activate();
  }

  void at(double x, double y) {tfSet(*tf, "odom", "base", x, y);}

  void show(const Map & m, const std::string & frame = "odom")
  {
    nav2_msgs::msg::Costmap msg;
    msg.header.frame_id = frame;
    msg.metadata.resolution = scene::kRes;
    msg.metadata.size_x = msg.metadata.size_y = scene::kSide;
    msg.metadata.origin.position.x = msg.metadata.origin.position.y = m.origin;
    msg.data = m.cost;
    pub->publish(msg);
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    while (std::chrono::steady_clock::now() < until) {
      rclcpp::spin_some(node->get_node_base_interface());
      rclcpp::spin_some(other);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  Status start(double m)
  {
    auto goal = std::make_shared<nav2_msgs::action::BackUp::Goal>();
    goal->target.x = m;
    goal->speed = 0.05;
    goal->time_allowance = rclcpp::Duration::from_seconds(30.0);
    return back.onRun(goal).status;
  }

  // 지금 지도로 끝날 때까지(또는 가도 된다고 할 때까지) 돈다
  Status settle()
  {
    Status s = Status::RUNNING;
    for (int i = 0; i < 5 && s == Status::RUNNING; ++i) {
      s = back.onCycleUpdate().status;
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return s;
  }

  nav2_util::LifecycleNode::SharedPtr node;
  rclcpp::Node::SharedPtr other;
  std::shared_ptr<tf2_ros::Buffer> tf;
  rclcpp::Publisher<nav2_msgs::msg::Costmap>::SharedPtr pub;
  pode_touch_guard::TouchBackUp back;
};

TEST_F(Plugins, the_back_up_leaves_a_shelf_beside_and_ends_after_the_distance)
{
  Back b(tag());
  Map m;
  m.add(kShelf);
  b.show(m);
  ASSERT_EQ(b.start(0.10), Status::SUCCEEDED);
  EXPECT_EQ(b.settle(), Status::RUNNING);
  b.at(-0.05, 0.0);
  EXPECT_EQ(b.settle(), Status::RUNNING);
  b.at(-0.101, 0.0);
  EXPECT_EQ(b.settle(), Status::SUCCEEDED);
}

TEST_F(Plugins, the_back_up_stops_for_what_is_behind_and_when_it_drifts_into_the_shelf)
{
  Back b(tag());
  Map m;
  m.add(kShelf);
  b.show(m);
  ASSERT_EQ(b.start(0.10), Status::SUCCEEDED);
  EXPECT_EQ(b.settle(), Status::RUNNING);
  b.at(-0.03, 0.005);
  EXPECT_EQ(b.settle(), Status::FAILED);
  b.at(0.0, 0.0);
  m.add(kBehind);
  b.show(m);
  ASSERT_EQ(b.start(0.10), Status::SUCCEEDED);
  EXPECT_EQ(b.settle(), Status::FAILED);
}

TEST_F(Plugins, the_back_up_waits_standing_and_goes_on_when_the_map_clears)
{
  Back b(tag());
  Map clear, m;
  m.add(kBehind);
  b.show(m);
  ASSERT_EQ(b.start(0.10), Status::SUCCEEDED);
  EXPECT_EQ(b.back.onCycleUpdate().status, Status::RUNNING);  // 아직 기다린다
  b.show(clear);
  EXPECT_EQ(b.settle(), Status::RUNNING);
}

TEST_F(Plugins, the_back_up_stops_when_the_map_goes_silent_or_comes_in_another_frame)
{
  Back b(tag(), kBody, 0.6);
  b.show(Map());
  ASSERT_EQ(b.start(0.10), Status::SUCCEEDED);
  EXPECT_EQ(b.back.onCycleUpdate().status, Status::RUNNING);
  EXPECT_FALSE(b.back.waits());
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  EXPECT_EQ(b.settle(), Status::FAILED);  // 0.6 s 넘게 새 지도가 없다
  b.show(Map(), "map");
  ASSERT_EQ(b.start(0.10), Status::SUCCEEDED);
  EXPECT_EQ(b.settle(), Status::FAILED);
}

TEST_F(Plugins, the_back_up_does_not_move_without_a_map_or_a_footprint)
{
  Back b(tag());
  ASSERT_EQ(b.start(0.10), Status::SUCCEEDED);
  EXPECT_EQ(b.settle(), Status::FAILED);
  EXPECT_THROW(Back(tag(), ""), std::runtime_error);
}
}  // namespace
