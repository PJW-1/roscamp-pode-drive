// 플러그인 시험: 같은 값의 RPP를 따로 띄워 같은 입력에서 cmd_vel을 견준다
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "pode_follow_wall/follow_wall.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"

namespace
{

// 품은 controller를 감싸 부른 횟수를 센다
class CountingController : public nav2_core::Controller
{
public:
  explicit CountingController(nav2_core::Controller::Ptr inner)
  : inner_(inner) {}
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & p, std::string n,
    std::shared_ptr<tf2_ros::Buffer> t, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> c) override
  {
    inner_->configure(p, n, t, c);
  }
  void cleanup() override {inner_->cleanup();}
  void activate() override {inner_->activate();}
  void deactivate() override {inner_->deactivate();}
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    ++set_plans;
    inner_->setPlan(path);
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & vel,
    nav2_core::GoalChecker * gc) override
  {
    ++computes;
    return inner_->computeVelocityCommands(pose, vel, gc);
  }
  void setSpeedLimit(const double & l, const bool & p) override {inner_->setSpeedLimit(l, p);}
  int computes{0};
  int set_plans{0};

private:
  nav2_core::Controller::Ptr inner_;
};

// 보호 멤버를 시험에서 본다
class FollowWallProbe : public pode_follow_wall::FollowWall
{
public:
  std::shared_ptr<CountingController> wrapPrimary()
  {
    auto c = std::make_shared<CountingController>(primary_);
    primary_ = c;
    return c;
  }
  void feedScan(const sensor_msgs::msg::LaserScan & s)
  {
    scanCallback(std::make_shared<sensor_msgs::msg::LaserScan>(s));
  }
  void feedMap(const nav_msgs::msg::OccupancyGrid & g)
  {
    mapCallback(std::make_shared<nav_msgs::msg::OccupancyGrid>(g));
  }
  double filtered() const {return filtered_error_;}
  bool shifted() const {return shifted_;}
  const pode_follow_wall::msg::StaticWatch & watchState() const {return watch_state_;}
  bool watchEnabled() const {return watch_.enabled;}
};

// RPP가 허용치를 묻는 goal checker(두 controller에 같은 것)
class StubGoalChecker : public nav2_core::GoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(
    const geometry_msgs::msg::Pose &, const geometry_msgs::msg::Pose &,
    const geometry_msgs::msg::Twist &) override {return false;}
  bool getTolerances(geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist & vel) override
  {
    pose.position.x = 0.05;
    pose.position.y = 0.05;
    vel = geometry_msgs::msg::Twist();
    return true;
  }
};

constexpr double kLaserX = -0.02;  // 몸 중심 뒤 라이다
constexpr double kPathY = 2.0;

// 두 RPP(따로 띄운 것, FollowWall 안의 것)에 같은 값을 준다
std::vector<rclcpp::Parameter> rppParams(const std::string & ns, double tolerance)
{
  return {
    {ns + ".desired_linear_vel", 0.12},
    {ns + ".lookahead_dist", 0.10},
    {ns + ".min_lookahead_dist", 0.10},
    {ns + ".max_lookahead_dist", 0.25},
    {ns + ".lookahead_time", 0.8},
    {ns + ".use_velocity_scaled_lookahead_dist", true},
    {ns + ".use_rotate_to_heading", true},
    {ns + ".rotate_to_heading_min_angle", 0.70},
    {ns + ".allow_reversing", false},
    {ns + ".use_collision_detection", true},
    {ns + ".max_robot_pose_search_dist", 1.4875},
    {ns + ".approach_velocity_scaling_dist", 0.10},
    {ns + ".min_approach_linear_velocity", 0.08},
    {ns + ".transform_tolerance", tolerance},
  };
}

geometry_msgs::msg::Quaternion yawQ(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  geometry_msgs::msg::Quaternion m;
  m.x = q.x();
  m.y = q.y();
  m.z = q.z();
  m.w = q.w();
  return m;
}

struct Pose
{
  double x, y, yaw;
};

}  // namespace

class FollowWallTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::vector<rclcpp::Parameter> params = rppParams("RPP", rpp_tolerance_);
    const auto fw = rppParams("FollowWall.rpp", rpp_tolerance_);
    params.insert(params.end(), fw.begin(), fw.end());
    params.insert(params.end(), extra_params_.begin(), extra_params_.end());
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(params);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("fw_test", opts);
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_->setUsingDedicatedThread(true);
    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("fake_costmap");
    costmap_->set_parameter(rclcpp::Parameter("global_frame", costmap_frame_));
    costmap_->on_configure(rclcpp_lifecycle::State());

    // 라이다는 180도 돌아 있다(rplidar_link와 같게)
    geometry_msgs::msg::TransformStamped laser;
    laser.header.frame_id = "base_link";
    laser.child_frame_id = "laser";
    laser.transform.translation.x = kLaserX;
    laser.transform.rotation = yawQ(M_PI);
    tf_->setTransform(laser, "test", true);

    rpp_ = std::make_shared<nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController>();
    rpp_->configure(node_, "RPP", tf_, costmap_);
    rpp_->activate();
    fw_ = std::make_shared<FollowWallProbe>();
    fw_->configure(node_, "FollowWall", tf_, costmap_);
    fw_->activate();

    // 동쪽으로 가는 줄
    path_.header.frame_id = "map";
    for (int i = 0; i <= 40; ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = "map";
      p.pose.position.x = 1.0 + 0.05 * i;
      p.pose.position.y = kPathY;
      p.pose.orientation.w = 1.0;
      path_.poses.push_back(p);
    }
    rpp_->setPlan(path_);
    fw_->setPlan(path_);
  }

  void TearDown() override
  {
    fw_->deactivate();
    fw_->cleanup();
    rpp_->deactivate();
    rpp_->cleanup();
  }

  // 지도: 칸 0.01 m, 벽 칸 줄 [wall_y, wall_y + 0.03)(없으면 빈 지도), 그 아래 unknown_band만큼 미지 칸
  nav_msgs::msg::OccupancyGrid makeMap(double wall_y, double unknown_band = 0.0) const
  {
    nav_msgs::msg::OccupancyGrid g;
    g.header.frame_id = "map";
    g.info.resolution = 0.01;
    g.info.width = 500;
    g.info.height = 400;
    g.info.origin.orientation.w = 1.0;
    g.data.assign(500 * 400, 0);
    if (std::isfinite(wall_y)) {
      const int row = static_cast<int>(std::lround(wall_y / 0.01));
      for (int r = row; r < row + 3; ++r) {
        for (int c = 0; c < 500; ++c) {
          g.data[r * 500 + c] = 100;
        }
      }
      const int band = static_cast<int>(std::lround(unknown_band / 0.01));
      for (int r = row - band; r < row; ++r) {
        for (int c = 0; c < 500; ++c) {
          g.data[r * 500 + c] = -1;
        }
      }
    }
    return g;
  }

  // 참 자세에서 본 scan(laser 틀): 가로 벽 y = wall_y
  sensor_msgs::msg::LaserScan makeScan(const Pose & truth, double wall_y) const
  {
    sensor_msgs::msg::LaserScan s;
    s.header.frame_id = "laser";
    s.header.stamp = node_->now();
    s.angle_min = -M_PI;
    s.angle_increment = 2.0 * M_PI / 500.0;
    s.angle_max = s.angle_min + 499 * s.angle_increment;
    s.range_min = 0.05;
    s.range_max = 12.0;
    const double ly = truth.y + std::sin(truth.yaw) * kLaserX;
    for (int i = 0; i < 500; ++i) {
      const double th = truth.yaw + M_PI + s.angle_min + i * s.angle_increment;
      double r = std::numeric_limits<double>::infinity();
      const double sn = std::sin(th);
      if (std::isfinite(wall_y) && std::abs(sn) > 1e-9) {
        const double t = (wall_y - ly) / sn;
        if (t > 0.0) {
          r = t;
        }
      }
      s.ranges.push_back(static_cast<float>(r));
    }
    return s;
  }

  // 추정 자세를 TF와 pose로 넣는다
  geometry_msgs::msg::PoseStamped setPose(const Pose & est)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.translation.x = est.x;
    t.transform.translation.y = est.y;
    t.transform.rotation = yawQ(est.yaw);
    tf_->setTransform(t, "test", true);
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = est.x;
    p.pose.position.y = est.y;
    p.pose.orientation = yawQ(est.yaw);
    return p;
  }

  struct Cmds
  {
    geometry_msgs::msg::Twist fw;
    geometry_msgs::msg::Twist rpp;
  };

  // 한 주기: scan(있으면)을 넣고 두 controller를 부른다
  Cmds step(const Pose & est, const Pose & truth, double scan_wall_y, bool with_scan = true)
  {
    const auto pose = setPose(est);
    if (with_scan) {
      fw_->feedScan(makeScan(truth, scan_wall_y));
    }
    geometry_msgs::msg::Twist vel;
    vel.linear.x = 0.12;
    Cmds c;
    c.fw = fw_->computeVelocityCommands(pose, vel, &checker_).twist;
    c.rpp = rpp_->computeVelocityCommands(pose, vel, &checker_).twist;
    return c;
  }

  // 줄을 따라 가며 매 주기 두 출력이 같은지 본다
  void expectSameAsRpp(double map_wall_y, double scan_wall_y, double lateral, bool with_scan)
  {
    fw_->feedMap(makeMap(map_wall_y));
    int cycles = 0, moving = 0, turning = 0;
    for (double x = 1.05; x < 2.6; x += 0.006) {
      const double yaw = 0.08 * std::sin(3.0 * x);
      const Pose p{x, kPathY + lateral, yaw};
      const auto c = step(p, p, scan_wall_y, with_scan);
      ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << "x=" << x;
      ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << "x=" << x;
      EXPECT_FALSE(fw_->shifted());
      ++cycles;
      // 견줄 값이 0만이 아닌지(실제로 움직이고 돈다)
      moving += c.rpp.linear.x > 0.05 ? 1 : 0;
      turning += std::abs(c.rpp.angular.z) > 0.01 ? 1 : 0;
    }
    EXPECT_GT(cycles, 200);
    EXPECT_GT(moving, cycles / 2);
    EXPECT_GT(turning, cycles / 4);
  }

  // U자 경로(이웃 줄 간격 0.10 m): 동쪽 줄 y = 2.0, 북쪽으로 0.10 m, 서쪽 줄 y = 2.1
  nav_msgs::msg::Path makeUPath() const
  {
    nav_msgs::msg::Path u;
    u.header.frame_id = "map";
    auto add = [&](double x, double y) {
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = "map";
        p.pose.position.x = x;
        p.pose.position.y = y;
        p.pose.orientation.w = 1.0;
        u.poses.push_back(p);
      };
    for (int i = 0; i <= 20; ++i) {add(1.0 + 0.05 * i, kPathY);}
    add(2.0, kPathY + 0.05);
    for (int i = 0; i <= 20; ++i) {add(2.0 - 0.05 * i, kPathY + 0.10);}
    return u;
  }

  // 자세를 odom 틀로 넣는다: with_tf가 거짓이면 map->odom이 없는 먼 미래 시각의 자세
  geometry_msgs::msg::PoseStamped poseOdom(const Pose & est, bool with_tf)
  {
    rclcpp::Time stamp = node_->now();
    geometry_msgs::msg::TransformStamped ob;
    ob.header.frame_id = "odom";
    ob.child_frame_id = "base_link";
    ob.transform.translation.x = est.x;
    ob.transform.translation.y = est.y;
    ob.transform.rotation = yawQ(est.yaw);
    tf_->setTransform(ob, "test", true);
    if (with_tf) {
      geometry_msgs::msg::TransformStamped mo;
      mo.header.frame_id = "map";
      mo.header.stamp = stamp;
      mo.child_frame_id = "odom";
      mo.transform.rotation.w = 1.0;
      tf_->setTransform(mo, "test", false);
    } else {
      stamp = stamp + rclcpp::Duration::from_seconds(100.0);
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = stamp;
    pose.pose.position.x = est.x;
    pose.pose.position.y = est.y;
    pose.pose.orientation = yawQ(est.yaw);
    return pose;
  }

  // odom 틀 자세로 한 주기
  Cmds stepOdom(const Pose & est, const Pose & truth, double scan_wall_y)
  {
    const auto pose = poseOdom(est, true);
    fw_->feedScan(makeScan(truth, scan_wall_y));
    geometry_msgs::msg::Twist vel;
    vel.linear.x = 0.12;
    Cmds c;
    c.fw = fw_->computeVelocityCommands(pose, vel, &checker_).twist;
    c.rpp = rpp_->computeVelocityCommands(pose, vel, &checker_).twist;
    return c;
  }

  double rpp_tolerance_{0.2};
  std::string costmap_frame_{"map"};
  std::vector<rclcpp::Parameter> extra_params_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::shared_ptr<nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController> rpp_;
  std::shared_ptr<FollowWallProbe> fw_;
  nav_msgs::msg::Path path_;
  StubGoalChecker checker_;
};

constexpr double kNone = std::numeric_limits<double>::quiet_NaN();

// ---- 벽이 없거나 보이지 않는 줄: RPP와 같은 출력 ----

TEST_F(FollowWallTest, NoScanNoMapSameAsRpp)
{
  // scan과 지도가 아직 없다
  int cycles = 0;
  for (double x = 1.05; x < 2.6; x += 0.006) {
    const Pose p{x, kPathY + 0.01, 0.05};
    const auto c = step(p, p, kNone, false);
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x);
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z);
    ++cycles;
  }
  EXPECT_GT(cycles, 200);
}

TEST_F(FollowWallTest, NoWallSameAsRpp)
{
  expectSameAsRpp(kNone, kNone, 0.012, true);
}

TEST_F(FollowWallTest, WallNotInMapSameAsRpp)
{
  // 라이다에만 벽(사람, 상자): 지도와 맞지 않아 보정하지 않는다
  expectSameAsRpp(kNone, kPathY + 0.08, 0.0, true);
}

TEST_F(FollowWallTest, WallOutsideWindowSameAsRpp)
{
  // 벽이 0.5 m 떨어져 창(0.3 m) 밖
  expectSameAsRpp(kPathY + 0.5, kPathY + 0.5, 0.0, true);
}

TEST_F(FollowWallTest, StaleScanSameAsRpp)
{
  // 위치 추정 오차가 있어도 scan이 오래되면 보정하지 않는다
  fw_->feedMap(makeMap(kPathY + 0.08));
  auto old = makeScan({1.05, kPathY - 0.02, 0.0}, kPathY + 0.08);
  old.header.stamp = node_->now() - rclcpp::Duration::from_seconds(1.0);
  fw_->feedScan(old);
  for (double x = 1.05; x < 2.0; x += 0.006) {
    const Pose p{x, kPathY, 0.0};
    const auto c = step(p, p, kNone, false);
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z);
  }
}

TEST_F(FollowWallTest, FollowErrorOnlySameAsRpp)
{
  // 추정 자세가 맞고 로봇만 경로에서 1.5 cm 벗어났다: e = 0이라 RPP 그대로
  expectSameAsRpp(kPathY + 0.08, kPathY + 0.08, 0.015, true);
}

// ---- 위치 추정 오차: 벽 쪽으로 옮긴다 ----

TEST_F(FollowWallTest, LocalizationErrorShiftsTowardWall)
{
  // 지도 벽 면은 경로 왼쪽 0.08 m, 실제로는 추정보다 3 cm 멀다(e = +0.03, 상한 0.02)
  fw_->feedMap(makeMap(kPathY + 0.08));
  std::vector<double> shifts;
  auto sub = node_->create_subscription<pode_follow_wall::msg::FollowWallState>(
    "FollowWall/state", 100,
    [&](pode_follow_wall::msg::FollowWallState::ConstSharedPtr m) {
      if (m->wall_seen) {
        EXPECT_NEAR(m->error, 0.03, 1e-3);
        EXPECT_EQ(m->side, 1);
      }
      shifts.push_back(m->applied_shift);
    });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_->get_node_base_interface());
  for (int i = 0; i < 40 && node_->count_publishers("FollowWall/state") == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  Cmds last;
  for (int k = 0; k < 60; ++k) {
    const double x = 1.05 + 0.006 * k;
    const Pose est{x, kPathY, 0.0};
    const Pose truth{x, kPathY - 0.03, 0.0};
    last = step(est, truth, kPathY + 0.08);
    exec.spin_some();
  }
  // 거른 값은 e를 따라가고, 보정은 상한에서 멈춘다
  EXPECT_NEAR(fw_->filtered(), 0.03, 0.002);
  EXPECT_TRUE(fw_->shifted());
  // 벽(왼쪽)으로 옮긴 경로라 RPP보다 왼쪽으로 돈다
  EXPECT_GT(last.fw.angular.z, last.rpp.angular.z + 1e-3);
  EXPECT_GT(last.fw.angular.z, 0.0);

  for (int i = 0; i < 20; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_FALSE(shifts.empty());
  for (double s : shifts) {
    EXPECT_GE(s, 0.0);
    EXPECT_LE(s, 0.02 + 1e-12);
  }
  EXPECT_DOUBLE_EQ(shifts.back(), 0.02);
}

TEST_F(FollowWallTest, NegativeErrorShiftsAwayFromWall)
{
  // 실제로는 1.5 cm 더 가깝다: 벽에서 먼 쪽(오른쪽)으로
  fw_->feedMap(makeMap(kPathY + 0.08));
  Cmds last;
  for (int k = 0; k < 60; ++k) {
    const double x = 1.05 + 0.006 * k;
    last = step({x, kPathY, 0.0}, {x, kPathY + 0.015, 0.0}, kPathY + 0.08);
  }
  EXPECT_NEAR(fw_->filtered(), -0.015, 0.002);
  EXPECT_LT(last.fw.angular.z, last.rpp.angular.z - 1e-3);
}

TEST_F(FollowWallTest, WallLostReturnsToRpp)
{
  // 보정하다가 벽이 사라지면 원래 경로로 돌아가 RPP와 같아진다
  fw_->feedMap(makeMap(kPathY + 0.08));
  double x = 1.05;
  for (int k = 0; k < 40; ++k, x += 0.006) {
    step({x, kPathY, 0.0}, {x, kPathY - 0.02, 0.0}, kPathY + 0.08);
  }
  ASSERT_TRUE(fw_->shifted());
  for (int k = 0; k < 100; ++k, x += 0.006) {
    const Pose p{x, kPathY + 0.005, 0.02};
    const auto c = step(p, p, kNone);
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << k;
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << k;
    EXPECT_FALSE(fw_->shifted());
    EXPECT_DOUBLE_EQ(fw_->filtered(), 0.0);
  }
}

TEST_F(FollowWallTest, UnknownBeforeWallSameAsRpp)
{
  // 지도 벽 앞에 미지 칸 띠: 기대 거리가 없어 위치 추정 오차가 있어도 보정하지 않는다
  fw_->feedMap(makeMap(kPathY + 0.08, 0.02));
  for (double x = 1.05; x < 2.0; x += 0.006) {
    const auto c = step({x, kPathY, 0.0}, {x, kPathY - 0.02, 0.0}, kPathY + 0.08);
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << x;
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << x;
    EXPECT_FALSE(fw_->shifted());
    EXPECT_DOUBLE_EQ(fw_->filtered(), 0.0);
  }
}

TEST_F(FollowWallTest, WallLostNearUTurnSameAsRpp)
{
  const auto u = makeUPath();
  rpp_->setPlan(u);
  fw_->setPlan(u);

  // 오른쪽(남쪽) 벽: 지도 면 y = 1.92, 실제는 2 cm 멀다(e = +0.02)
  fw_->feedMap(makeMap(kPathY - 0.11));
  const double scan_wall = kPathY - 0.10;
  auto same = [&](const Cmds & c, const std::string & tag) {
      ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << tag;
      ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << tag;
    };
  for (double x = 1.05; x < 1.40; x += 0.006) {
    step({x, kPathY, 0.0}, {x, kPathY, 0.0}, scan_wall);
  }
  // 서쪽 줄 쪽으로 흔들린 한 주기: RPP는 가까운 점을 서쪽 줄에서 찾고 동쪽 줄을 잘라 낸다
  step({1.45, kPathY + 0.065, 0.0}, {1.45, kPathY + 0.065, 0.0}, scan_wall);
  ASSERT_TRUE(fw_->shifted());

  // U턴 앞에서 벽을 잃는다: 그 뒤 주기마다 RPP와 같아야 한다
  for (int k = 0; k < 40; ++k) {
    const Pose p{1.46 + 0.006 * k, kPathY + 0.01, 0.0};
    const auto c = step(p, p, kNone);
    same(c, "k=" + std::to_string(k));
    EXPECT_FALSE(fw_->shifted());
  }
}

// 자세를 odom 틀로 받는 판(품은 RPP의 변환 허용 시간 0.05 s)
class FollowWallOdomTest : public FollowWallTest
{
protected:
  FollowWallOdomTest()
  {
    rpp_tolerance_ = 0.05;
    costmap_frame_ = "odom";
  }
};

TEST_F(FollowWallOdomTest, TfFailureThrowsWithoutCallingRppThenSameAsRpp)
{
  const auto u = makeUPath();
  rpp_->setPlan(u);
  fw_->setPlan(u);
  auto counter = fw_->wrapPrimary();
  fw_->feedMap(makeMap(kPathY - 0.11));
  const double scan_wall = kPathY - 0.10;
  for (double x = 1.05; x < 1.40; x += 0.006) {
    stepOdom({x, kPathY, 0.0}, {x, kPathY, 0.0}, scan_wall);
  }
  ASSERT_TRUE(fw_->shifted());

  // map->odom이 없는 시각: 둘 다 변환 예외, FollowWall은 품은 RPP를 부르지 않는다
  const int computes = counter->computes;
  const int set_plans = counter->set_plans;
  const auto bad = poseOdom({1.45, kPathY + 0.065, 0.0}, false);
  fw_->feedScan(makeScan({1.45, kPathY + 0.065, 0.0}, scan_wall));
  geometry_msgs::msg::Twist vel;
  vel.linear.x = 0.12;
  EXPECT_THROW(fw_->computeVelocityCommands(bad, vel, &checker_), nav2_core::ControllerTFError);
  EXPECT_THROW(rpp_->computeVelocityCommands(bad, vel, &checker_), nav2_core::ControllerTFError);
  EXPECT_EQ(counter->computes, computes);
  EXPECT_EQ(counter->set_plans, set_plans);

  // TF를 되살려 서쪽 줄 쪽으로 흔들린 주기(RPP가 동쪽 줄을 잘라 냄), 다시 보정한 뒤 벽을 잃는다
  stepOdom({1.45, kPathY + 0.065, 0.0}, {1.45, kPathY + 0.065, 0.0}, scan_wall);
  for (int k = 0; k < 10; ++k) {
    const Pose p{1.451 + 0.001 * k, kPathY + 0.01, 0.0};
    stepOdom(p, p, scan_wall);
  }
  ASSERT_TRUE(fw_->shifted());
  for (int k = 0; k < 40; ++k) {
    const Pose p{1.46 + 0.006 * k, kPathY + 0.01, 0.0};
    const auto c = stepOdom(p, p, kNone);
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << "k=" << k;
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << "k=" << k;
  }
}

TEST_F(FollowWallTest, PassThroughSpeedLimit)
{
  fw_->feedMap(makeMap(kNone));
  fw_->setSpeedLimit(0.06, false);
  rpp_->setSpeedLimit(0.06, false);
  for (double x = 1.05; x < 1.5; x += 0.006) {
    const Pose p{x, kPathY, 0.0};
    const auto c = step(p, p, kNone);
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x);
    EXPECT_LE(c.fw.linear.x, 0.06 + 1e-12);
  }
}

// ---- static_watch(TT-75): 기본 끔, 켜면 앞 띠의 지도에 없는 점 앞에서 줄여 서고 끼임을 알린다 ----

TEST_F(FollowWallTest, StaticWatchIsOffByDefault)
{
  EXPECT_FALSE(fw_->watchEnabled());
  EXPECT_EQ(node_->count_publishers("FollowWall/static_watch"), 0u);
}

namespace
{

struct Seg
{
  double x0, y0, x1, y1;
};

// 0.08 m 상자(중심 cx, cy)의 네 변
std::vector<Seg> box(double cx, double cy, double half = 0.04)
{
  const double a = cx - half, b = cx + half, c = cy - half, d = cy + half;
  return {{a, c, b, c}, {b, c, b, d}, {b, d, a, d}, {a, d, a, c}};
}

// 참 자세에서 본 scan(laser 틀, 빔 640개): 선분들, 거리 잡음 sigma
sensor_msgs::msg::LaserScan segmentScan(
  const rclcpp::Time & stamp, const Pose & truth, const std::vector<Seg> & segs, double sigma,
  std::mt19937 & rng)
{
  std::normal_distribution<double> noise(0.0, sigma);
  sensor_msgs::msg::LaserScan s;
  s.header.frame_id = "laser";
  s.header.stamp = stamp;
  s.angle_min = -M_PI;
  s.angle_increment = 2.0 * M_PI / 640.0;
  s.angle_max = s.angle_min + 639 * s.angle_increment;
  s.range_min = 0.05;
  s.range_max = 12.0;
  const double lx = truth.x + std::cos(truth.yaw) * kLaserX;
  const double ly = truth.y + std::sin(truth.yaw) * kLaserX;
  for (int i = 0; i < 640; ++i) {
    const double th = truth.yaw + M_PI + s.angle_min + i * s.angle_increment;
    const double dx = std::cos(th), dy = std::sin(th);
    double best = std::numeric_limits<double>::infinity();
    for (const auto & g : segs) {
      const double ex = g.x1 - g.x0, ey = g.y1 - g.y0;
      const double den = dx * ey - dy * ex;
      if (std::abs(den) < 1e-12) {continue;}
      const double t = ((g.x0 - lx) * ey - (g.y0 - ly) * ex) / den;
      const double u = ((g.x0 - lx) * dy - (g.y0 - ly) * dx) / den;
      if (t > 0.0 && u >= 0.0 && u <= 1.0) {best = std::min(best, t);}
    }
    s.ranges.push_back(static_cast<float>(std::isfinite(best) ? best + noise(rng) : best));
  }
  return s;
}

}  // namespace

class FollowWallWatchTest : public FollowWallTest
{
protected:
  FollowWallWatchTest()
  {
    extra_params_ = {{"FollowWall.static_watch.enabled", true}};
  }

  // 지도: 가로 벽 면 y = wall_y들(칸 3줄, 벽 면에서 바깥쪽), 세로 벽 면 x = wall_x(동쪽으로 3줄)
  nav_msgs::msg::OccupancyGrid worldMap(
    const std::vector<double> & below, const std::vector<double> & above, double wall_x = kNone)
  {
    auto g = makeMap(kNone);
    for (double wy : above) {  // 경로 위쪽 벽: 면 wy, 칸은 위로
      const int row = static_cast<int>(std::lround(wy / 0.01));
      for (int r = row; r < row + 3; ++r) {for (int c = 0; c < 500; ++c) {g.data[r * 500 + c] = 100;}}
    }
    for (double wy : below) {  // 경로 아래쪽 벽: 면 wy, 칸은 아래로
      const int row = static_cast<int>(std::lround(wy / 0.01));
      for (int r = row - 3; r < row; ++r) {for (int c = 0; c < 500; ++c) {g.data[r * 500 + c] = 100;}}
    }
    if (std::isfinite(wall_x)) {
      const int col = static_cast<int>(std::lround(wall_x / 0.01));
      for (int r = 0; r < 400; ++r) {for (int c = col; c < col + 3; ++c) {g.data[r * 500 + c] = 100;}}
    }
    return g;
  }

  // 한 주기: 참 자세의 scan을 넣고 추정 자세로 두 controller를 부른다
  Cmds watchStep(const Pose & est, const Pose & truth, const std::vector<Seg> & segs, double sigma,
    double odom_v = 0.12)
  {
    const auto pose = setPose(est);
    fw_->feedScan(segmentScan(node_->now(), truth, segs, sigma, rng_));
    geometry_msgs::msg::Twist vel;
    vel.linear.x = odom_v;
    Cmds c;
    c.fw = fw_->computeVelocityCommands(pose, vel, &checker_).twist;
    c.rpp = rpp_->computeVelocityCommands(pose, vel, &checker_).twist;
    return c;
  }

  std::mt19937 rng_{7};
};

TEST_F(FollowWallWatchTest, SlowsAndStopsBeforeABoxOnThePath)
{
  ASSERT_TRUE(fw_->watchEnabled());
  fw_->feedMap(worldMap({}, {}));
  const double bx = 1.60;
  const auto segs = box(bx, kPathY);
  double x = 1.05;
  bool scaled = false, seen = false;
  int still = 0;
  for (int k = 0; k < 600 && still < 10; ++k) {
    const Pose p{x, kPathY + 0.01, 0.0};
    const auto c = watchStep(p, p, segs, 0.005);
    seen = seen || fw_->watchState().obstacle;
    if (c.fw.linear.x < c.rpp.linear.x - 1e-6 && c.fw.linear.x > 1e-6 &&
      std::abs(c.rpp.angular.z) > 1e-3)
    {
      // 같은 비율로 줄여 곡률은 그대로
      EXPECT_NEAR(c.fw.angular.z / c.fw.linear.x, c.rpp.angular.z / c.rpp.linear.x, 1e-6);
      scaled = true;
    }
    still = c.fw.linear.x < 1e-9 ? still + 1 : 0;
    x += c.fw.linear.x * 0.05;
  }
  EXPECT_TRUE(seen);
  EXPECT_TRUE(scaled);
  ASSERT_EQ(still, 10);
  const double gap = (bx - 0.04) - (x + 0.04);
  EXPECT_GT(gap, 0.03);
  EXPECT_LT(gap, 0.07);
  EXPECT_TRUE(fw_->watchState().obstacle);
  EXPECT_NEAR(fw_->watchState().point.x, bx - 0.04, 0.02);
}

TEST_F(FollowWallWatchTest, ABoxJustPastThePathEndIsSeen)
{
  // 경로 끝 x 3.0, 상자 면 x 3.06: 끝에 선 몸 앞면(3.04)에서 2 cm
  fw_->feedMap(worldMap({}, {}));
  const auto segs = box(3.10, kPathY);
  bool seen = false;
  for (int k = 0; k < 45; ++k) {
    const Pose p{std::min(3.0, 2.80 + 0.006 * k), kPathY, 0.0};
    watchStep(p, p, segs, 0.005);
    seen = seen || fw_->watchState().obstacle;
  }
  EXPECT_TRUE(seen);
}

TEST_F(FollowWallWatchTest, TheWallAheadOfTheLineEndIsNotAnObstacle)
{
  // 줄 끝(3.0)에서 solid_reach 0.113 m 앞 벽, 추정 자세가 3.5 cm 앞
  const double wall_x = 3.113;
  fw_->feedMap(worldMap({}, {}, wall_x));
  const std::vector<Seg> segs{{wall_x, 0.0, wall_x, 4.0}};
  for (double x = 2.6; x <= 3.0 + 1e-9; x += 0.006) {
    watchStep({x + 0.035, kPathY, 0.0}, {x, kPathY, 0.0}, segs, 0.005);
    ASSERT_FALSE(fw_->watchState().obstacle) << x;
  }
}

TEST_F(FollowWallWatchTest, AWallOneCentimetreFromTheBodyWithAPoseErrorIsNotAnObstacle)
{
  // 벽 면은 경로 왼쪽 0.066 m(몸 옆 틈 1 cm). 추정 자세는 벽에서 5.5 cm 먼 쪽으로 어긋났다:
  // 고치지 않으면 띠 안 벽 점이 모두 지도 벽에서 5 cm 넘게 떨어진다
  const double wall = kPathY + 0.066;
  fw_->feedMap(worldMap({}, {wall}));
  const std::vector<Seg> segs{{0.0, wall, 5.0, wall}};
  for (double x = 1.05; x < 2.4; x += 0.006) {
    watchStep({x, kPathY - 0.055, 0.0}, {x, kPathY, 0.0}, segs, 0.005);
    ASSERT_FALSE(fw_->watchState().obstacle) << x;
  }
  EXPECT_TRUE(fw_->watchState().wall_fixed);
}

class FollowWallWatchNoFixTest : public FollowWallWatchTest
{
protected:
  FollowWallWatchNoFixTest()
  {
    extra_params_.push_back({"FollowWall.static_watch.wall_fix", false});
  }
};

TEST_F(FollowWallWatchNoFixTest, WithoutTheWallFixTheSameWallIsAFalseObstacle)
{
  const double wall = kPathY + 0.066;
  fw_->feedMap(worldMap({}, {wall}));
  const std::vector<Seg> segs{{0.0, wall, 5.0, wall}};
  bool seen = false;
  for (double x = 1.05; x < 1.5; x += 0.006) {
    watchStep({x, kPathY - 0.055, 0.0}, {x, kPathY, 0.0}, segs, 0.005);
    seen = seen || fw_->watchState().obstacle;
  }
  EXPECT_TRUE(seen);
}

TEST_F(FollowWallWatchTest, ANarrowAisleIsNotAnObstacle)
{
  // 양쪽 벽 면이 경로에서 0.075 m(몸 옆 틈 약 2 cm)
  const double up = kPathY + 0.075, down = kPathY - 0.075;
  fw_->feedMap(worldMap({down}, {up}));
  const std::vector<Seg> segs{{0.0, up, 5.0, up}, {0.0, down, 5.0, down}};
  for (double x = 1.05; x < 2.4; x += 0.006) {
    const Pose p{x, kPathY + 0.005, 0.0};
    watchStep(p, p, segs, 0.005);
    ASSERT_FALSE(fw_->watchState().obstacle) << x;
  }
}

class FollowWallStuckTest : public FollowWallWatchTest
{
protected:
  FollowWallStuckTest()
  {
    // 시험 시간을 줄이려고 창과 유지를 줄인다(비율은 그대로)
    extra_params_.push_back({"FollowWall.static_watch.window", 0.6});
    extra_params_.push_back({"FollowWall.static_watch.hold", 0.2});
    extra_params_.push_back({"FollowWall.static_watch.travel_min", 0.012});
  }
};

TEST_F(FollowWallStuckTest, WheelsTurningWhileTheScanStandsStillStopsAtOnceThenReportsNoProgress)
{
  fw_->feedMap(worldMap({}, {}));
  // 방 벽(지도에는 없다: 감지 띠 밖이라 상관없다), 참 자세는 서 있다
  const std::vector<Seg> room{{0.5, 1.0, 4.5, 1.0}, {4.5, 1.0, 4.5, 3.0}, {4.5, 3.0, 0.5, 3.0},
    {0.5, 3.0, 0.5, 1.0}};
  std::vector<pode_follow_wall::msg::StaticWatch> got;
  auto sub = node_->create_subscription<pode_follow_wall::msg::StaticWatch>(
    "FollowWall/static_watch", 100,
    [&](pode_follow_wall::msg::StaticWatch::ConstSharedPtr m) {got.push_back(*m);});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_->get_node_base_interface());
  for (int i = 0; i < 40 && node_->count_publishers("FollowWall/static_watch") == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  const Pose truth{1.2, kPathY, 0.0};
  double est_x = 1.2;
  int suspect_at = -1, no_progress_at = -1;
  for (int k = 0; k < 120; ++k) {
    // 추정 자세는 odom을 따라 앞으로 간다(AMCL이 odom을 따라감)
    const auto c = watchStep({est_x, kPathY, 0.0}, truth, room, 0.01);
    const auto & s = fw_->watchState();
    if (s.suspect && suspect_at < 0) {
      suspect_at = k;
      EXPECT_DOUBLE_EQ(c.fw.linear.x, 0.0);
      EXPECT_DOUBLE_EQ(c.fw.angular.z, 0.0);
      EXPECT_GT(c.rpp.linear.x, 0.05);
    }
    if (s.no_progress && no_progress_at < 0) {no_progress_at = k;}
    if (suspect_at >= 0) {
      EXPECT_DOUBLE_EQ(c.fw.linear.x, 0.0) << k;
    }
    est_x += 0.12 * 0.025;
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  ASSERT_GE(suspect_at, 0);
  ASSERT_GT(no_progress_at, suspect_at);
  for (int i = 0; i < 10; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_FALSE(got.empty());
  EXPECT_TRUE(got.back().no_progress);
  EXPECT_GT(got.back().odom_travel, 0.012);
  // 경로를 새로 받아도(같은 끝) 걸어 둔다. reset이면 푼다
  fw_->setPlan(path_);
  watchStep({est_x, kPathY, 0.0}, truth, room, 0.01);
  EXPECT_TRUE(fw_->watchState().no_progress);
  fw_->reset();
  EXPECT_FALSE(fw_->watchState().no_progress);
}

// ---- 끼임 match 방식(12-05): progress_mode "match" ----
class FollowWallMatchTest : public FollowWallWatchTest
{
protected:
  FollowWallMatchTest()
  {
    extra_params_.push_back({"FollowWall.static_watch.progress_mode", std::string("match")});
    extra_params_.push_back({"FollowWall.static_watch.window", 0.6});
    extra_params_.push_back({"FollowWall.static_watch.hold", 0.2});
    extra_params_.push_back({"FollowWall.static_watch.travel_min", 0.03});
  }
};

TEST_F(FollowWallMatchTest, WheelsTurningWhileStandingStopsAtOnceThenReportsNoProgress)
{
  fw_->feedMap(worldMap({}, {}));
  const std::vector<Seg> room{{0.5, 1.0, 4.5, 1.0}, {4.5, 1.0, 4.5, 3.0}, {4.5, 3.0, 0.5, 3.0},
    {0.5, 3.0, 0.5, 1.0}};
  const Pose truth{1.2, kPathY, 0.0};
  double est_x = 1.2;
  int suspect_at = -1, no_progress_at = -1;
  for (int k = 0; k < 120; ++k) {
    const auto c = watchStep({est_x, kPathY, 0.0}, truth, room, 0.005);
    const auto & s = fw_->watchState();
    if (s.suspect && suspect_at < 0) {
      suspect_at = k;
      EXPECT_DOUBLE_EQ(c.fw.linear.x, 0.0);
      EXPECT_GT(c.rpp.linear.x, 0.05);
      EXPECT_GT(s.stay_votes, s.move_votes);
    }
    if (s.no_progress && no_progress_at < 0) {no_progress_at = k;}
    est_x += 0.12 * 0.025;
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  ASSERT_GE(suspect_at, 0);
  ASSERT_GT(no_progress_at, suspect_at);
  fw_->reset();
  EXPECT_FALSE(fw_->watchState().no_progress);
}

TEST_F(FollowWallMatchTest, DrivingAlongAWallIsNotSuspected)
{
  // 벽 면은 경로 왼쪽 0.086 m(몸 옆 틈 2 cm), 방 끝 벽도 보인다
  const double wall = kPathY + 0.086;
  fw_->feedMap(worldMap({}, {wall}));
  const std::vector<Seg> segs{{0.5, wall, 4.5, wall}, {4.5, 1.0, 4.5, wall}, {0.5, 1.0, 4.5, 1.0},
    {0.5, 1.0, 0.5, wall}};
  double x = 1.05;
  for (int k = 0; k < 120; ++k) {
    const Pose p{x, kPathY, 0.0};
    const auto c = watchStep(p, p, segs, 0.005);
    ASSERT_FALSE(fw_->watchState().suspect) << k;
    x += c.fw.linear.x * 0.025;
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  EXPECT_GT(x, 1.2);
}

// 의심이 풀린 주기와 움직임이 보인 주기가 다르면 moving만 바뀐다. 그것도 내보내야 pode_fsm이 안다
TEST_F(FollowWallMatchTest, AChangeOfMovingAloneIsPublished)
{
  const double wall = kPathY + 0.086;
  fw_->feedMap(worldMap({}, {wall}));
  const std::vector<Seg> segs{{0.5, wall, 4.5, wall}, {4.5, 1.0, 4.5, wall}, {0.5, 1.0, 4.5, 1.0},
    {0.5, 1.0, 0.5, wall}};
  std::vector<pode_follow_wall::msg::StaticWatch> got;
  auto sub = node_->create_subscription<pode_follow_wall::msg::StaticWatch>(
    "FollowWall/static_watch", 100,
    [&](pode_follow_wall::msg::StaticWatch::ConstSharedPtr m) {got.push_back(*m);});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_->get_node_base_interface());
  for (int i = 0; i < 40 && node_->count_publishers("FollowWall/static_watch") == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  double x = 1.05;
  bool moving = false;
  for (int k = 0; k < 80; ++k) {
    const Pose p{x, kPathY, 0.0};
    const auto c = watchStep(p, p, segs, 0.005);
    ASSERT_FALSE(fw_->watchState().suspect) << k;
    moving = moving || fw_->watchState().moving;
    x += c.fw.linear.x * 0.025;
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  for (int i = 0; i < 10; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(moving);
  ASSERT_FALSE(got.empty());
  EXPECT_FALSE(got.front().moving);
  EXPECT_TRUE(std::any_of(got.begin(), got.end(), [](const auto & m) {return m.moving;}));
}

// 헛돌다가(의심) 실제로 움직이기 시작한다: 묶은 처음 scan은 어느 가설에도 맞지 않아 의심이 먼저
// 풀리고(moving 거짓), 창이 헛돈 구간을 지난 뒤 다른 주기에 moving이 참이 된다. 둘 다 내보낸다
class FollowWallMatchLongHoldTest : public FollowWallMatchTest
{
protected:
  FollowWallMatchLongHoldTest()
  {
    extra_params_.push_back({"FollowWall.static_watch.hold", 1.0});
  }
};

TEST_F(FollowWallMatchLongHoldTest, TheClearAndALaterMovingAreBothPublished)
{
  fw_->feedMap(worldMap({}, {}));
  const std::vector<Seg> room{{0.5, 1.0, 4.5, 1.0}, {4.5, 1.0, 4.5, 3.0}, {4.5, 3.0, 0.5, 3.0},
    {0.5, 3.0, 0.5, 1.0}};
  std::vector<pode_follow_wall::msg::StaticWatch> got;
  auto sub = node_->create_subscription<pode_follow_wall::msg::StaticWatch>(
    "FollowWall/static_watch", 100,
    [&](pode_follow_wall::msg::StaticWatch::ConstSharedPtr m) {got.push_back(*m);});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_->get_node_base_interface());
  for (int i = 0; i < 40 && node_->count_publishers("FollowWall/static_watch") == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  Pose truth{1.2, kPathY, 0.0};
  double est_x = 1.2;
  double last = node_->now().seconds();
  int suspect_at = -1, clear_at = -1, moving_at = -1;
  for (int k = 0; k < 160; ++k) {
    const double now = node_->now().seconds();
    if (suspect_at >= 0) {truth.x += 0.12 * (now - last);}  // 의심부터 바퀴가 바닥을 문다
    last = now;
    watchStep({est_x, kPathY, 0.0}, truth, room, 0.005);
    const auto & s = fw_->watchState();
    ASSERT_FALSE(s.no_progress) << k;
    if (s.suspect && suspect_at < 0) {suspect_at = k;}
    if (suspect_at >= 0 && !s.suspect && clear_at < 0) {
      clear_at = k;
      EXPECT_FALSE(s.moving);
    }
    if (clear_at >= 0 && s.moving && moving_at < 0) {moving_at = k;}
    est_x += 0.12 * 0.025;
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  for (int i = 0; i < 10; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_GE(suspect_at, 0);
  ASSERT_GT(clear_at, suspect_at);
  ASSERT_GT(moving_at, clear_at);
  // 메시지: 의심 → 풀림(moving 거짓) → 그 뒤 moving 참
  auto it = std::find_if(got.begin(), got.end(), [](const auto & m) {return m.suspect;});
  ASSERT_NE(it, got.end());
  it = std::find_if(it, got.end(), [](const auto & m) {return !m.suspect;});
  ASSERT_NE(it, got.end());
  EXPECT_FALSE(it->moving);
  it = std::find_if(it, got.end(), [](const auto & m) {return m.moving;});
  ASSERT_NE(it, got.end());
  EXPECT_FALSE(it->suspect);
}

TEST_F(FollowWallTest, AnUnknownProgressModeIsRefused)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("fw_bad_mode");
  node->declare_parameter("FollowWall.static_watch.enabled", true);
  node->declare_parameter("FollowWall.static_watch.progress_mode", std::string("magic"));
  auto fw = std::make_shared<FollowWallProbe>();
  EXPECT_THROW(fw->configure(node, "FollowWall", tf_, costmap_), std::invalid_argument);
}

TEST_F(FollowWallWatchTest, DrivingNormallyIsNeitherAnObstacleNorSuspected)
{
  fw_->feedMap(worldMap({}, {}));
  const std::vector<Seg> room{{0.5, 1.0, 4.5, 1.0}, {4.5, 1.0, 4.5, 3.0}, {4.5, 3.0, 0.5, 3.0},
    {0.5, 3.0, 0.5, 1.0}};
  for (double x = 1.05; x < 2.6; x += 0.006) {
    const Pose p{x, kPathY, 0.0};
    const auto c = watchStep(p, p, room, 0.01);
    ASSERT_FALSE(fw_->watchState().obstacle) << x;
    ASSERT_FALSE(fw_->watchState().suspect) << x;
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << x;
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << x;
  }
}

// scan_change 방식은 moving이 늘 거짓이다: 바르게 달리면 처음 한 번만 내보낸다
TEST_F(FollowWallWatchTest, DrivingNormallyPublishesOnlyOnce)
{
  fw_->feedMap(worldMap({}, {}));
  const std::vector<Seg> room{{0.5, 1.0, 4.5, 1.0}, {4.5, 1.0, 4.5, 3.0}, {4.5, 3.0, 0.5, 3.0},
    {0.5, 3.0, 0.5, 1.0}};
  int got = 0;
  auto sub = node_->create_subscription<pode_follow_wall::msg::StaticWatch>(
    "FollowWall/static_watch", 100,
    [&](pode_follow_wall::msg::StaticWatch::ConstSharedPtr) {++got;});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_->get_node_base_interface());
  for (int i = 0; i < 40 && node_->count_publishers("FollowWall/static_watch") == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  for (double x = 1.05; x < 1.6; x += 0.003) {
    const Pose p{x, kPathY, 0.0};
    watchStep(p, p, room, 0.01);
    ASSERT_FALSE(fw_->watchState().moving) << x;
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  for (int i = 0; i < 10; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_EQ(got, 1);
}

// controller_server처럼 이름으로 플러그인을 띄울 수 있다
TEST(Plugin, LoadsByName)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  EXPECT_NO_THROW({
    auto c = loader.createSharedInstance("pode_follow_wall::FollowWall");
    EXPECT_NE(c, nullptr);
  });
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
