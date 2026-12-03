// 플러그인 시험: 같은 값의 RPP를 따로 띄워 같은 입력에서 cmd_vel을 견준다
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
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
    last_plan = path;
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
  nav_msgs::msg::Path last_plan;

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
  double frontFiltered() const {return front_filtered_;}
  bool frontActive() const {return front_active_;}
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
constexpr double kCornerX = 2.52;  // L자 경로가 꺾이는 곳
constexpr double kEastWallX = 2.60;  // 그 앞 세로 벽 면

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
    if (front_wall_) {
      params.push_back({"FollowWall.front_wall", true});
    }
    if (front_hold_ >= 0.0) {
      params.push_back({"FollowWall.front_hold", front_hold_});
    }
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

  // 북동 모퉁이 지도: 가로 벽 면 y = wall_y(없으면 NaN), 세로 벽 면 x = kEastWallX
  nav_msgs::msg::OccupancyGrid makeCornerMap(double wall_y, double south_y = kNoWall) const
  {
    auto g = makeMap(wall_y);
    int bottom = 0;
    if (std::isfinite(south_y)) {
      // 남쪽 가로 벽: 면 y = south_y, 그 아래 3칸. 세로 벽은 여기서 끝난다
      const int row = static_cast<int>(std::lround(south_y / 0.01));
      bottom = row - 3;
      for (int r = bottom; r < row; ++r) {
        for (int c = 0; c < 263; ++c) {
          g.data[r * 500 + c] = 100;
        }
      }
    }
    const int col = static_cast<int>(std::lround(kEastWallX / 0.01));
    const int top = std::isfinite(wall_y) ? static_cast<int>(std::lround(wall_y / 0.01)) + 3 : 400;
    for (int r = bottom; r < top; ++r) {
      for (int c = col; c < col + 3; ++c) {
        g.data[r * 500 + c] = 100;
      }
    }
    if (std::isfinite(wall_y)) {
      // 가로 벽은 세로 벽에서 끝난다
      for (int r = top - 3; r < top; ++r) {
        for (int c = col + 3; c < 500; ++c) {
          g.data[r * 500 + c] = 0;
        }
      }
    }
    return g;
  }

  // 참 자세에서 본 scan(laser 틀): 가로 벽 y = wall_y(없으면 NaN)와 세로 벽 x = kEastWallX
  sensor_msgs::msg::LaserScan makeCornerScan(
    const Pose & truth, double wall_y, double south_y = kNoWall) const
  {
    auto s = makeScan(truth, kNoWall);
    const double lx = truth.x + std::cos(truth.yaw) * kLaserX;
    const double ly = truth.y + std::sin(truth.yaw) * kLaserX;
    const double top = std::isfinite(wall_y) ? wall_y : 1e9;
    for (int i = 0; i < 500; ++i) {
      const double th = truth.yaw + M_PI + s.angle_min + i * s.angle_increment;
      double r = std::numeric_limits<double>::infinity();
      const double cs = std::cos(th), sn = std::sin(th);
      if (sn > 1e-9) {
        const double t = (top - ly) / sn;
        if (lx + t * cs <= kEastWallX) {
          r = t;
        }
      }
      if (cs > 1e-9) {
        const double t = (kEastWallX - lx) / cs;
        if (ly + t * sn <= top) {
          r = std::min(r, t);
        }
      }
      if (std::isfinite(south_y) && sn < -1e-9) {
        const double t = (south_y - ly) / sn;
        if (lx + t * cs <= kEastWallX) {
          r = std::min(r, t);
        }
      }
      s.ranges[i] = static_cast<float>(r);
    }
    return s;
  }

  // L자 경로: 동쪽 줄 y = 2.0을 kCornerX까지, 거기서 남쪽으로
  nav_msgs::msg::Path makeLPath() const
  {
    nav_msgs::msg::Path l;
    l.header.frame_id = "map";
    auto add = [&](double x, double y) {
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = "map";
        p.pose.position.x = x;
        p.pose.position.y = y;
        p.pose.orientation.w = 1.0;
        l.poses.push_back(p);
      };
    for (int i = 0; i <= 30; ++i) {add(1.0 + 0.05 * i, kPathY);}
    add(kCornerX, kPathY);
    for (int i = 1; i <= 16; ++i) {add(kCornerX, kPathY - 0.05 * i);}
    return l;
  }

  // 한 주기: 준 scan으로 두 controller를 부른다
  Cmds stepScan(const Pose & est, const sensor_msgs::msg::LaserScan & scan)
  {
    const auto pose = setPose(est);
    fw_->feedScan(scan);
    geometry_msgs::msg::Twist vel;
    vel.linear.x = 0.12;
    Cmds c;
    c.fw = fw_->computeVelocityCommands(pose, vel, &checker_).twist;
    c.rpp = rpp_->computeVelocityCommands(pose, vel, &checker_).twist;
    return c;
  }

  // 앞 벽 쪽으로 가는 줄: 추정 자세가 진행 방향으로 lag만큼 뒤처진 채 n 주기
  Cmds approach(double wall_y, double lag, int n = 60)
  {
    Cmds last;
    for (int k = 0; k < n; ++k) {
      const double x = 2.32 + 0.002 * k;
      last = stepScan({x, kPathY, 0.0}, makeCornerScan({x + lag, kPathY, 0.0}, wall_y));
    }
    return last;
  }

  static constexpr double kNoWall = std::numeric_limits<double>::quiet_NaN();
  bool front_wall_{false};
  double front_hold_{-1.0};
  double rpp_tolerance_{0.2};
  std::string costmap_frame_{"map"};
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

TEST_F(FollowWallTest, ShelfFaceSameAsRpp)
{
  // 지도 벽 면 0.08 m 뒤로 통로를 지나 또 벽(바깥 벽): 앞 벽은 진열대 면이라 보정하지 않는다
  auto g = makeMap(kPathY + 0.08);
  const int row = static_cast<int>(std::lround((kPathY + 0.50) / 0.01));
  for (int r = row; r < row + 3; ++r) {
    for (int c = 0; c < 500; ++c) {
      g.data[r * 500 + c] = 100;
    }
  }
  fw_->feedMap(g);
  for (double x = 1.05; x < 2.0; x += 0.006) {
    const auto c = step({x, kPathY, 0.0}, {x, kPathY - 0.02, 0.0}, kPathY + 0.08);
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << x;
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << x;
    EXPECT_FALSE(fw_->shifted());
  }
}

TEST_F(FollowWallTest, FarWallSameAsRpp)
{
  // 지도 벽 면이 0.2 m(창 0.3 m 안, max_expected_dist 0.15 밖): 줄 다리라 보정하지 않는다
  fw_->feedMap(makeMap(kPathY + 0.20));
  for (double x = 1.05; x < 2.0; x += 0.006) {
    const auto c = step({x, kPathY, 0.0}, {x, kPathY - 0.02, 0.0}, kPathY + 0.20);
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << x;
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << x;
    EXPECT_FALSE(fw_->shifted());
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

// controller_server처럼 이름으로 플러그인을 띄울 수 있다
TEST(Plugin, LoadsByName)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  EXPECT_NO_THROW({
    auto c = loader.createSharedInstance("pode_follow_wall::FollowWall");
    EXPECT_NE(c, nullptr);
  });
}

// ---- 앞 벽 보정(front_wall, 기본 끔) ----

constexpr double kLag = 0.017;  // 추정 자세가 진행 방향으로 뒤처진 양

// L자 경로에서 꺾이는 점(y = kPathY인 점 가운데 x가 가장 큰 것)의 x
double cornerX(const nav_msgs::msg::Path & path)
{
  double x = -1.0;
  for (const auto & p : path.poses) {
    if (std::abs(p.pose.position.y - kPathY) < 1e-9) {
      x = std::max(x, p.pose.position.x);
    }
  }
  return x;
}

TEST_F(FollowWallTest, FrontWallOffByDefault)
{
  // 앞 벽이 추정보다 가까워도(진행 방향 오차) 기본값에서는 RPP와 같다
  const auto l = makeLPath();
  rpp_->setPlan(l);
  fw_->setPlan(l);
  fw_->feedMap(makeCornerMap(kPathY + 0.08));
  for (int k = 0; k < 60; ++k) {
    const double x = 2.32 + 0.002 * k;
    const auto c = stepScan({x, kPathY, 0.0}, makeCornerScan({x + kLag, kPathY, 0.0}, kPathY + 0.08));
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << k;
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << k;
    EXPECT_FALSE(fw_->shifted());
  }
  EXPECT_FALSE(fw_->frontActive());
  EXPECT_EQ(node_->count_publishers("FollowWall/front_state"), 0u);
}

class FollowWallFrontTest : public FollowWallTest
{
protected:
  FollowWallFrontTest() {front_wall_ = true;}
  void SetUp() override
  {
    FollowWallTest::SetUp();
    const auto l = makeLPath();
    rpp_->setPlan(l);
    fw_->setPlan(l);
    primary_ = fw_->wrapPrimary();
  }
  std::shared_ptr<CountingController> primary_;
};

TEST_F(FollowWallFrontTest, AlongTrackErrorShiftsThePathBack)
{
  // 추정 자세가 17 mm 뒤처졌다: 앞 벽이 기대보다 17 mm 가깝고, 꺾이는 점을 그만큼 앞당긴다
  fw_->feedMap(makeCornerMap(kPathY + 0.08));
  std::vector<pode_follow_wall::msg::FollowWallState> states;
  auto sub = node_->create_subscription<pode_follow_wall::msg::FollowWallState>(
    "FollowWall/front_state", 100,
    [&](pode_follow_wall::msg::FollowWallState::ConstSharedPtr m) {states.push_back(*m);});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_->get_node_base_interface());
  for (int i = 0; i < 40 && node_->count_publishers("FollowWall/front_state") == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  for (int k = 0; k < 60; ++k) {
    const double x = 2.32 + 0.002 * k;
    stepScan({x, kPathY, 0.0}, makeCornerScan({x + kLag, kPathY, 0.0}, kPathY + 0.08));
    exec.spin_some();
  }
  EXPECT_TRUE(fw_->frontActive());
  EXPECT_NEAR(fw_->frontFiltered(), -kLag, 0.002);
  // 옆 벽 오차는 0이라 옆으로는 옮기지 않는다
  EXPECT_NEAR(fw_->filtered(), 0.0, 0.002);
  EXPECT_TRUE(fw_->shifted());
  EXPECT_NEAR(cornerX(primary_->last_plan), kCornerX - kLag, 0.002);
  for (int i = 0; i < 20; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_FALSE(states.empty());
  EXPECT_TRUE(states.back().wall_seen);
  EXPECT_EQ(states.back().side, 0);
  EXPECT_NEAR(states.back().error, -kLag, 1e-3);
  EXPECT_NEAR(states.back().applied_shift, -kLag, 0.002);
  for (const auto & s : states) {
    EXPECT_LE(std::abs(s.applied_shift), 0.02 + 1e-12);
  }
}

TEST_F(FollowWallFrontTest, AheadOfTruthShiftsThePathForwardUpToTheCap)
{
  // 추정 자세가 3 cm 앞서 있다: 꺾이는 점을 앞 벽 쪽으로 옮기되 상한 0.02를 넘지 않는다
  fw_->feedMap(makeCornerMap(kPathY + 0.08));
  approach(kPathY + 0.08, -0.03);
  EXPECT_NEAR(fw_->frontFiltered(), 0.03, 0.002);
  EXPECT_NEAR(cornerX(primary_->last_plan), kCornerX + 0.02, 1e-6);
}

TEST_F(FollowWallFrontTest, FrontWallNeedsASideWall)
{
  // 옆 벽을 따라가는 다리가 아니면(옆 벽 없음) 앞 벽만으로는 옮기지 않는다
  fw_->feedMap(makeCornerMap(kNoWall));
  for (int k = 0; k < 60; ++k) {
    const double x = 2.32 + 0.002 * k;
    const auto c = stepScan({x, kPathY, 0.0}, makeCornerScan({x + kLag, kPathY, 0.0}, kNoWall));
    ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x) << k;
    ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z) << k;
  }
  EXPECT_FALSE(fw_->frontActive());
  EXPECT_FALSE(fw_->shifted());
}

TEST_F(FollowWallFrontTest, HandedToTheSideFilterAfterTheTurn)
{
  // 모퉁이를 돌아 그 벽이 옆 벽이 되면, 옆 필터가 0이 아니라 앞 벽 값에서 이어 간다
  fw_->feedMap(makeCornerMap(kPathY + 0.08));
  approach(kPathY + 0.08, kLag);
  ASSERT_TRUE(fw_->frontActive());
  const double before = fw_->frontFiltered();
  // 남쪽을 보고 선 자세: 세로 벽이 왼쪽 옆 벽, 같은 17 mm 오차
  stepScan({kCornerX - 0.02, 1.90, -M_PI / 2},
    makeCornerScan({kCornerX - 0.02 + kLag, 1.90, -M_PI / 2}, kPathY + 0.08));
  EXPECT_FALSE(fw_->frontActive());
  EXPECT_NEAR(fw_->filtered(), before, 0.001);
  EXPECT_NEAR(fw_->filtered(), -kLag, 0.002);
}

TEST_F(FollowWallFrontTest, NewPlanDropsTheFrontValue)
{
  // 새 경로를 받으면 앞 벽 값을 버린다(다음 다리에 옆 벽이 없어도 남지 않게)
  fw_->feedMap(makeCornerMap(kPathY + 0.08));
  approach(kPathY + 0.08, kLag);
  ASSERT_TRUE(fw_->frontActive());
  fw_->setPlan(makeLPath());
  EXPECT_FALSE(fw_->frontActive());
}

TEST_F(FollowWallFrontTest, ScanDelayIsTakenOutOfTheFrontError)
{
  // 추정 자세는 맞다. scan이 0.1 s 전에 찍혀 앞 벽이 0.12 m/s x 0.1 s = 12 mm 멀게 재진 것은 오차가 아니다
  fw_->feedMap(makeCornerMap(kPathY + 0.08));
  for (int k = 0; k < 60; ++k) {
    const double x = 2.32 + 0.002 * k;
    auto scan = makeCornerScan({x - 0.012, kPathY, 0.0}, kPathY + 0.08);
    scan.header.stamp = rclcpp::Time(scan.header.stamp) - rclcpp::Duration::from_seconds(0.1);
    stepScan({x, kPathY, 0.0}, scan);
  }
  EXPECT_TRUE(fw_->frontActive());
  EXPECT_NEAR(fw_->frontFiltered(), 0.0, 0.002);
  EXPECT_FALSE(fw_->shifted());
}

TEST_F(FollowWallFrontTest, AWallSeenFrontAndSideIsCorrectedOnce)
{
  // 비스듬히 선 자세(40도): 세로 벽이 앞 창과 오른쪽 옆 창에 함께 잡힌다. 옆 필터만 그 벽을 보정한다
  fw_->feedMap(makeCornerMap(kPathY + 0.08));
  approach(kPathY + 0.08, kLag);
  const double yaw = 40.0 * M_PI / 180.0;
  for (int k = 0; k < 40; ++k) {
    stepScan({2.50, 1.80, yaw}, makeCornerScan({2.50 + kLag, 1.80, yaw}, kPathY + 0.08));
  }
  EXPECT_FALSE(fw_->frontActive());
  EXPECT_NEAR(fw_->filtered(), -kLag, 0.002);
  ASSERT_FALSE(primary_->last_plan.poses.empty());
  EXPECT_NEAR(primary_->last_plan.poses.front().pose.position.x, kCornerX - kLag, 0.002);
}

TEST_F(FollowWallFrontTest, HandedOverEvenWhenANewFrontWallShowsUp)
{
  // 모퉁이를 돈 바로 그 주기에 앞 창에 다음 벽(남쪽)이 보여도, 옆 필터는 재던 벽의 값에서 이어 간다
  const double south = 1.53;
  fw_->feedMap(makeCornerMap(kPathY + 0.08, south));
  approach(kPathY + 0.08, kLag);
  ASSERT_TRUE(fw_->frontActive());
  stepScan({kCornerX - 0.02, 1.80, -M_PI / 2},
    makeCornerScan({kCornerX - 0.02 + kLag, 1.80, -M_PI / 2}, kPathY + 0.08, south));
  EXPECT_NEAR(fw_->filtered(), -kLag, 0.002);
  // 새 앞 벽(남쪽)은 0에서 다시 잰다
  EXPECT_TRUE(fw_->frontActive());
  EXPECT_NEAR(fw_->frontFiltered(), 0.0, 0.002);
}

class FollowWallFrontHoldTest : public FollowWallFrontTest
{
protected:
  FollowWallFrontHoldTest() {front_hold_ = 0.05;}
};

TEST_F(FollowWallFrontHoldTest, HeldBrieflyThenDropped)
{
  // 벽이 모두 안 보이면 front_hold 동안만 쥐고 있다가 버린다
  fw_->feedMap(makeCornerMap(kPathY + 0.08));
  approach(kPathY + 0.08, kLag);
  ASSERT_TRUE(fw_->frontActive());
  const Pose p{2.44, kPathY, 0.0};
  stepScan(p, makeScan(p, kNoWall));
  EXPECT_TRUE(fw_->frontActive());
  EXPECT_TRUE(fw_->shifted());
  EXPECT_DOUBLE_EQ(fw_->filtered(), 0.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  const auto c = stepScan(p, makeScan(p, kNoWall));
  EXPECT_FALSE(fw_->frontActive());
  EXPECT_FALSE(fw_->shifted());
  ASSERT_DOUBLE_EQ(c.fw.linear.x, c.rpp.linear.x);
  ASSERT_DOUBLE_EQ(c.fw.angular.z, c.rpp.angular.z);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
