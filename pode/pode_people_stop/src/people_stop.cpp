#include "pode_people_stop/people_stop.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <stdexcept>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"

namespace pode_people_stop
{

using nav2_util::declare_parameter_if_not_declared;
using rclcpp::ParameterValue;

namespace
{
constexpr char kSelf[] = "pode_people_stop::PeopleStop";
}  // namespace

PeopleStop::PeopleStop()
: loader_("nav2_core", "nav2_core::Controller")
{
}

PeopleStop::~PeopleStop()
{
  if (signal_) {
    signal_->leave(this);
  }
}

std::vector<Circle> PeopleStop::peerCircles(
  const fleet_interfaces::msg::RobotStatusArray & msg, const std::string & self, double radius)
{
  std::vector<Circle> peers;
  for (const auto & r : msg.robots) {
    // 통신이 끊겼거나 운영 밖인 로봇의 자리는 낡았을 수 있다: 빼지 않는다(그 자리의 사람을 놓치지 않게)
    if (r.robot_id == self || (!r.kind.empty() && r.kind != r.KIND_POD) ||
      r.fault == r.FAULT_COMM_LOST || r.fault == r.FAULT_OUT_OF_SERVICE ||
      !std::isfinite(r.x) || !std::isfinite(r.y))
    {
      continue;
    }
    peers.push_back({r.x, r.y, radius});
  }
  return peers;
}

nav2_core::Controller::Ptr PeopleStop::createInner(const std::string & type)
{
  return loader_.createSharedInstance(type);
}

// ---- 수명 주기 ----

void PeopleStop::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("PeopleStop: unable to lock node");
  }
  name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  tf_ = tf;

  // 모든 값은 <controller>.people. 아래(품은 controller는 같은 이름으로 그 값을 그대로 읽는다)
  const std::string pre = name + ".people.";
  const PeopleParams d;
  auto declare = [&](const std::string & key, const ParameterValue & value) {
      declare_parameter_if_not_declared(node, pre + key, value);
    };
  declare("inner_controller", ParameterValue(std::string("")));
  declare("scan_topic", ParameterValue(std::string("scan")));
  declare("map_topic", ParameterValue(std::string("map_fine")));
  declare("map_frame", ParameterValue(std::string("map")));
  declare("base_frame", ParameterValue(std::string("base_footprint")));
  declare("wait_topic", ParameterValue(std::string("people_wait")));
  declare("person_near", ParameterValue(false));
  declare("person_near_topic", ParameterValue(std::string("person_near")));
  declare("person_near_timeout_s", ParameterValue(0.5));
  declare("peers_topic", ParameterValue(std::string("/fleet/robots")));
  declare("peers_timeout_s", ParameterValue(3.0));
  declare("peer_radius", ParameterValue(d.peer_radius));
  declare("occupied_threshold", ParameterValue(65));
  declare("tau", ParameterValue(d.tau));
  declare("half_width", ParameterValue(d.half_width));
  declare("front", ParameterValue(d.front));
  declare("end_margin", ParameterValue(d.end_margin));
  declare("cluster", ParameterValue(d.cluster));
  declare("min_points", ParameterValue(d.min_points));
  declare("scans", ParameterValue(d.scans));
  declare("same_place", ParameterValue(d.same_place));
  declare("slow_m", ParameterValue(d.slow_m));
  declare("stop_m", ParameterValue(d.stop_m));
  declare("min_speed", ParameterValue(d.min_speed));
  declare("max_speed", ParameterValue(d.max_speed));
  declare("resume_s", ParameterValue(d.resume_s));
  declare("scan_timeout_s", ParameterValue(d.scan_timeout_s));
  declare("publish_hz", ParameterValue(5.0));
  // 12-05 Gazebo 실패(기다리는 동안 경로가 바뀜) 고침과 기록. 둘 다 기본 끔(지금 동작 그대로)
  declare("hold_band_on_wait", ParameterValue(false));
  // 서 있을 때 사람(반지름 0.04)이 멈춘 그 자리에 있으면 보이는 면 전체가 몸 앞면 0.04 + 정지 0.15 + 지름 0.08
  // = 0.27 m 안에 든다. 남쪽 틈으로 비킨 사람(12-05 판 로봇 (0.903, 0.570), 사람 (1.139, 0.31))의 가까운 면은
  // 0.31 m라 막지 않는다. 몸이 제자리에서 돌 때 쓰는 원(가장 먼 모서리 0.085 m)보다 크다
  declare("resume_clear_radius_m", ParameterValue(0.27));
  declare("diag_topic", ParameterValue(std::string("")));
  // 12-06(12-05 오후 판 TIMEOUT 다섯이 모두 둘레 조건): 둘 다 기본 끔(지금 동작 그대로)
  // 둘레 검사의 앞쪽 판: hold_band_on_wait일 때만 뜻이 있다. 가로 폭 0.12 m = 몸 반폭 0.056 + 여유 0.064.
  // 띠 반폭(0.076)보다 넓어 띠 바로 옆의 사람은 계속 막고, 12-05 p_pass 반복 5처럼 틈에 선 사람(가까운 면이 경로에서
  // 약 0.2 m)은 막지 않는다
  declare("resume_clear_ahead", ParameterValue(false));
  declare("resume_clear_half_width_m", ParameterValue(0.12));
  // 기다림 상한(s). 0이면 끔. 넘으면 계산을 nav2_core::PatienceExceeded로 끝낸다: controller_server가 0 속도를 내고
  // FollowPath를 실패로 끝낸다. 기다림과 people_wait 참은 그대로라 로봇은 서 있고 pode_fsm은 막힘으로 본다
  declare("wait_cap_s", ParameterValue(0.0));
  // 상한 표지 토픽: 상한으로 실패시킨 기다림이 이어지는 동안 참(TRANSIENT_LOCAL, 바뀔 때만 낸다). 행동 트리가 이 값으로
  // 사람 앞 상한 실패만 복구 없이 끝낸다. wait_cap_s가 0이면 publisher를 만들지 않는다
  declare("cap_topic", ParameterValue(std::string("people_wait_cap")));
  // 비전 종류 게이트(기본 끔): 띠 안 물체로 기다릴 때 vision/detections가 object · robot이라 하면 기다리지 않고 상한처럼
  // 바로 실패로 끝낸다(선 채로). 켰을 때만 구독하고 상한 표지 publisher를 만든다. 끊김 · 문턱은 pode_fsm 갈래와 같다
  declare("vision_kind_gate", ParameterValue(false));

  auto get_d = [&](const std::string & key) {return node->get_parameter(pre + key).as_double();};
  auto get_i = [&](const std::string & key) {
      return static_cast<int>(node->get_parameter(pre + key).as_int());
    };
  auto get_s = [&](const std::string & key) {return node->get_parameter(pre + key).as_string();};

  p_.tau = get_d("tau");
  p_.half_width = get_d("half_width");
  p_.front = get_d("front");
  p_.end_margin = get_d("end_margin");
  p_.cluster = get_d("cluster");
  p_.min_points = get_i("min_points");
  p_.scans = get_i("scans");
  p_.same_place = get_d("same_place");
  p_.slow_m = get_d("slow_m");
  p_.stop_m = get_d("stop_m");
  p_.min_speed = get_d("min_speed");
  p_.max_speed = get_d("max_speed");
  p_.resume_s = get_d("resume_s");
  p_.scan_timeout_s = get_d("scan_timeout_s");
  p_.peer_radius = get_d("peer_radius");
  map_frame_ = get_s("map_frame");
  base_frame_ = get_s("base_frame");
  occupied_threshold_ = get_i("occupied_threshold");
  use_person_near_ = node->get_parameter(pre + "person_near").as_bool();
  person_near_timeout_s_ = get_d("person_near_timeout_s");
  peers_timeout_s_ = get_d("peers_timeout_s");
  const double hz = get_d("publish_hz");
  if (!(hz > 0.0)) {
    throw std::runtime_error("PeopleStop " + name + ": publish_hz must be > 0");
  }
  period_s_ = 1.0 / hz;
  hold_band_ = node->get_parameter(pre + "hold_band_on_wait").as_bool();
  resume_clear_radius_m_ = get_d("resume_clear_radius_m");
  if (!(resume_clear_radius_m_ >= 0.0)) {
    throw std::runtime_error("PeopleStop " + name + ": resume_clear_radius_m must be >= 0");
  }
  resume_ahead_ = node->get_parameter(pre + "resume_clear_ahead").as_bool();
  resume_half_m_ = get_d("resume_clear_half_width_m");
  wait_cap_s_ = get_d("wait_cap_s");
  // 끄면 비전 값은 선언 · 읽기 · 검사를 하지 않는다(지금과 같게)
  vision_.enabled = node->get_parameter(pre + "vision_kind_gate").as_bool();
  if (vision_.enabled) {
    declare("vision_topic", ParameterValue(std::string("vision/detections")));
    declare("vision_stale_s", ParameterValue(0.5));
    declare("vision_score_min", ParameterValue(0.5));
    vision_.stale_s = get_d("vision_stale_s");
    vision_.score_min = get_d("vision_score_min");
    // 판단 결과는 base_footprint 좌표: 자세도 같은 틀이어야 한다
    if (!(vision_.stale_s > 0.0) || !(vision_.score_min >= 0.0 && vision_.score_min <= 1.0) ||
      base_frame_ != "base_footprint")
    {
      throw std::runtime_error("PeopleStop " + name + ": vision_kind_gate needs vision_stale_s > 0,"
              " 0 <= vision_score_min <= 1 and base_frame base_footprint");
    }
  }
  if (!(resume_half_m_ > 0.0) || !(wait_cap_s_ >= 0.0)) {
    throw std::runtime_error("PeopleStop " + name +
            ": need resume_clear_half_width_m > 0 and wait_cap_s >= 0");
  }
  if (!(p_.stop_m >= 0.0 && p_.slow_m >= p_.stop_m && p_.half_width > 0.0 && p_.min_points >= 1 &&
    p_.scans >= 1 && p_.resume_s >= 0.0 && p_.scan_timeout_s > 0.0))
  {
    throw std::runtime_error("PeopleStop " + name + ": need 0 <= stop_m <= slow_m, half_width > 0,"
            " min_points >= 1, scans >= 1, resume_s >= 0, scan_timeout_s > 0");
  }
  gate_ = WaitGate(p_);

  const std::string inner_type = get_s("inner_controller");
  if (inner_type.empty()) {
    throw std::runtime_error("PeopleStop " + name + ": parameter people.inner_controller is required");
  }
  if (inner_type == kSelf) {
    throw std::runtime_error("PeopleStop " + name + ": inner_controller must not be PeopleStop");
  }
  inner_ = createInner(inner_type);
  inner_->configure(parent, name, tf, costmap_ros);

  // 나는 다른 로봇 목록에서 뺀다(namespace가 로봇 이름)
  self_ = node->get_namespace();
  while (!self_.empty() && self_.front() == '/') {
    self_.erase(self_.begin());
  }

  scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    get_s("scan_topic"), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      scan_ = msg;
      scan_new_ = true;
    });
  map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    get_s("map_topic"), rclcpp::QoS(1).transient_local().reliable(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
      NearTable t;
      t.build(static_cast<int>(msg->info.width), static_cast<int>(msg->info.height),
      msg->info.resolution, msg->info.origin.position.x, msg->info.origin.position.y,
      msg->data, p_.tau, occupied_threshold_);
      std::lock_guard<std::mutex> lock(mutex_);
      table_ = std::move(t);
    });
  if (use_person_near_) {
    person_sub_ = node->create_subscription<std_msgs::msg::Bool>(
      get_s("person_near_topic"), rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        person_near_ = msg->data;
        person_near_at_ = clock_->now().seconds();
      });
  }
  const std::string peers_topic = get_s("peers_topic");
  if (!peers_topic.empty()) {
    peers_sub_ = node->create_subscription<fleet_interfaces::msg::RobotStatusArray>(
      peers_topic, rclcpp::QoS(1).transient_local().reliable(),
      [this](fleet_interfaces::msg::RobotStatusArray::ConstSharedPtr msg) {
        auto peers = peerCircles(*msg, self_, p_.peer_radius);
        std::lock_guard<std::mutex> lock(mutex_);
        peers_ = std::move(peers);
        peers_at_ = clock_->now().seconds();
      });
  }
  signal_ = signalFor(node, get_s("wait_topic"), period_s_);
  const std::string diag_topic = get_s("diag_topic");
  if (!diag_topic.empty()) {
    // controller마다 publisher 하나(같은 토픽), 줄마다 ctl로 가른다
    diag_pub_ = node->create_publisher<std_msgs::msg::String>(
      diag_topic, rclcpp::QoS(50).reliable().durability_volatile());
    diag_pub_->on_activate();
  }
  if (vision_.enabled) {
    vision_sub_ = node->create_subscription<vision_msgs::msg::Detection3DArray>(
      get_s("vision_topic"), rclcpp::QoS(5),
      [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr msg) {
        std::vector<VisionDetection> dets;
        dets.reserve(msg->detections.size());
        for (const auto & det : msg->detections) {
          if (det.results.empty()) {
            continue;  // 가설이 없는 것은 뺀다(pode_fsm vision_kind.from_msg와 같다)
          }
          VisionDetection v;
          v.class_id = det.results[0].hypothesis.class_id;
          v.score = det.results[0].hypothesis.score;
          v.x = det.bbox.center.position.x;
          v.y = det.bbox.center.position.y;
          dets.push_back(std::move(v));
        }
        const double at = steadyS();
        std::lock_guard<std::mutex> lock(mutex_);
        vision_dets_ = std::move(dets);
        vision_at_ = at;
      });
    // Nav2 노드는 WARN 수준으로 돌아 INFO는 화면에 안 나온다: 켬 표시는 WARN으로
    RCLCPP_WARN(logger_, "%s: people stop vision kind gate on (%s, stale %.2f s, score %.2f)",
      name.c_str(), get_s("vision_topic").c_str(), vision_.stale_s, vision_.score_min);
  }
  if (wait_cap_s_ > 0.0 || vision_.enabled) {
    cap_pub_ = node->create_publisher<std_msgs::msg::Bool>(
      get_s("cap_topic"), rclcpp::QoS(1).reliable().transient_local());
    cap_pub_->on_activate();
  }

  RCLCPP_INFO(logger_, "%s: people stop wrapping %s (band %.3f m, slow %.2f m, stop %.2f m,"
    " resume %.1f s, person_near %s, hold band %s r %.2f m ahead %s w %.3f m, wait cap %.1f s,"
    " diag %s)", name.c_str(),
    inner_type.c_str(), p_.half_width, p_.slow_m, p_.stop_m, p_.resume_s,
    use_person_near_ ? "on" : "off", hold_band_ ? "on" : "off", resume_clear_radius_m_,
    resume_ahead_ ? "on" : "off", resume_half_m_, wait_cap_s_,
    diag_topic.empty() ? "off" : diag_topic.c_str());
}

void PeopleStop::cleanup()
{
  if (inner_) {
    inner_->cleanup();
  }
  inner_.reset();
  scan_sub_.reset();
  map_sub_.reset();
  person_sub_.reset();
  peers_sub_.reset();
  diag_pub_.reset();
  cap_pub_.reset();
  vision_sub_.reset();
  if (signal_) {
    signal_->leave(this);
  }
  signal_.reset();
}

void PeopleStop::activate()
{
  inner_->activate();
  if (signal_) {
    std::lock_guard<std::mutex> lock(signal_->mutex);
    if (!activated_) {
      signal_->members.push_back(this);
      activated_ = true;
    }
  }
}

void PeopleStop::deactivate()
{
  inner_->reset();
  inner_->deactivate();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    gate_.reset();
    filter_.clear();
    now_filter_.clear();
    blind_logged_ = false;
    watch_ = false;
    last_wait_ = false;
    held_.clear();
    vision_blocked_ = false;
    setCapped(false);
  }
  if (signal_) {
    signal_->leave(this);
  }
}

// ---- 넘기기 ----

void PeopleStop::setPlan(const nav_msgs::msg::Path & path)
{
  inner_->setPlan(path);
  std::vector<Point2> pts;
  pts.reserve(path.poses.size());
  const std::string & frame = path.header.frame_id;
  double tx = 0.0, ty = 0.0, tyaw = 0.0;
  const bool same = frame.empty() || frame == map_frame_;
  if (!same && !lookup(frame, rclcpp::Time(0, 0, clock_->get_clock_type()), tx, ty, tyaw)) {
    RCLCPP_WARN(logger_, "%s: no transform %s -> %s, people stop holds the robot",
      name_.c_str(), frame.c_str(), map_frame_.c_str());
    std::lock_guard<std::mutex> lock(state_mutex_);
    path_.clear();
    path_ok_ = false;  // 띠를 못 그리면 볼 수 없는 것과 같다(정지)
    return;
  }
  const double c = std::cos(tyaw), s = std::sin(tyaw);
  for (const auto & ps : path.poses) {
    const double x = ps.pose.position.x, y = ps.pose.position.y;
    pts.push_back(same ? Point2{x, y} : Point2{tx + c * x - s * y, ty + s * x + c * y});
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  const bool changed = pts.size() != plan_pts_.size() ||
    !std::equal(pts.begin(), pts.end(), plan_pts_.begin(),
      [](const Point2 & a, const Point2 & b) {return a.x == b.x && a.y == b.y;});
  if (changed) {
    plan_pts_ = pts;
    ++plan_seq_;
    plan_at_ = clock_->now().seconds();
    plan_event_ = true;
  }
  path_ = std::move(pts);
  path_ok_ = true;
}

bool PeopleStop::lookup(
  const std::string & frame, const rclcpp::Time & stamp, double & x, double & y,
  double & yaw) const
{
  try {
    const auto t = stamp.nanoseconds() == 0 ?
      tf_->lookupTransform(map_frame_, frame, tf2::TimePointZero) :
      tf_->lookupTransform(map_frame_, frame, tf2_ros::fromRclcpp(stamp));
    x = t.transform.translation.x;
    y = t.transform.translation.y;
    const auto & q = t.transform.rotation;
    yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

std::vector<Point2> PeopleStop::band(double rx, double ry, double ryaw) const
{
  const double length = p_.front + p_.slow_m;
  const double extra = p_.front + p_.end_margin;
  double span = 0.0;
  for (std::size_t i = 1; i < path_.size(); ++i) {
    span += std::hypot(path_[i].x - path_[i - 1].x, path_[i].y - path_[i - 1].y);
  }
  if (span > 1e-6) {
    return bandLine(path_, rx, ry, length, extra);
  }
  // 점 하나(길이 0) 경로: 갈 방향을 모르니 로봇이 보는 방향으로 곧은 띠를 쓴다(띠가 사라지지 않게)
  const std::vector<Point2> straight{
    {rx, ry}, {rx + length * std::cos(ryaw), ry + length * std::sin(ryaw)}};
  return bandLine(straight, rx, ry, length, 0.0);
}

void PeopleStop::observe(double rx, double ry, double ryaw)
{
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  std::vector<Circle> peers;
  NearTable table;
  const double now = clock_->now().seconds();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (scan_new_) {
      scan = scan_;
      scan_new_ = false;
      table = table_;
      if (peers_at_ >= 0.0 && now - peers_at_ <= peers_timeout_s_) {
        peers = peers_;
      }
    }
  }
  // 시계가 뒤로 갔다(시뮬 재설정 등): 지금이 마지막으로 놓은 scan보다 이르다
  if (scan_ok_stamp_ >= 0.0 && now < scan_ok_stamp_ - kFutureS) {
    forgetScans();
  }
  // 고정 띠가 있으면(기다리는 중, hold_band_on_wait) 고정 띠와 지금 경로의 띠를 둘 다 본다
  const auto now_line = band(rx, ry, ryaw);
  const bool two = !held_.empty();
  const auto & line = two ? held_ : now_line;
  line_ = line;
  now_line_ = now_line;
  if (scan) {
    const rclcpp::Time stamp(scan->header.stamp, clock_->get_clock_type());
    if (last_stamp_ >= 0.0 && stamp.seconds() < last_stamp_ - kJumpBackS) {
      forgetScans();  // scan 시각이 뒤로 뛰었다: 버리지 않고 처음부터 다시 센다
    }
    // 이미 본 시각이거나 그보다 이른 scan(되풀이 · 늦게 온 옛 scan)은 새 scan이 아니다
    if (stamp.seconds() <= last_stamp_) {
      scan = nullptr;
    } else {
      last_stamp_ = stamp.seconds();
    }
  }
  if (!scan) {
    // scan 사이: 마지막 장애물 점까지의 거리를 지금 자세로 다시 잰다(거르개마다 제 띠로)
    auto remeasure = [this](ObstacleFilter & f, const std::vector<Point2> & l) {
        if (f.obstacle()) {
          const double d = alongBand(l, f.last().nearest, p_.front, p_.half_width);
          if (d >= 0.0) {
            f.setDistance(d);
          }
        }
      };
    remeasure(filter_, line);
    if (two) {
      remeasure(now_filter_, now_line);
    }
    return;
  }
  double lx = 0.0, ly = 0.0, lyaw = 0.0;
  if (!lookup(scan->header.frame_id, rclcpp::Time(scan->header.stamp, clock_->get_clock_type()),
    lx, ly, lyaw))
  {
    scan_failed_ = true;  // scan 시각의 자리를 모르면 놓지 않는다: 다시 놓을 때까지 볼 수 없다
    return;
  }
  const double c = std::cos(lyaw), s = std::sin(lyaw);
  // 띠 밖 먼 점은 일찍 버린다(둘레 검사 반경보다는 멀리 둔다). 거리는 라이다 원점에서, 둘레는 로봇 중심에서
  // 재므로 둘레 몫에 두 점 사이 거리를 더한다
  const double reach = std::max(p_.front + p_.slow_m + p_.half_width + 0.3,
      hold_band_ ? resume_clear_radius_m_ + std::hypot(lx - rx, ly - ry) + 0.1 : 0.0);
  std::vector<Point2> pts;
  pts.reserve(scan->ranges.size());
  for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
    const double r = scan->ranges[i];
    if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max || r > reach) {
      continue;
    }
    const double a = scan->angle_min + static_cast<double>(i) * scan->angle_increment;
    const double px = r * std::cos(a), py = r * std::sin(a);
    pts.push_back({lx + c * px - s * py, ly + s * px + c * py});
  }
  now_hit_ = findInBand(pts, table, now_line, peers, p_.front, p_.half_width, p_.cluster,
      p_.min_points);
  held_hit_ = two ? findInBand(pts, table, held_, peers, p_.front, p_.half_width, p_.cluster,
      p_.min_points) : BandHit();
  // 두 띠면 이어짐을 띠마다 따로 센다(더 가까운 쪽이 scan마다 바뀌어도 각 띠의 이어짐이 끊기지 않게)
  if (two) {
    filter_.update(held_hit_, p_.scans, p_.same_place);
    now_filter_.update(now_hit_, p_.scans, p_.same_place);
  } else {
    filter_.update(now_hit_, p_.scans, p_.same_place);
    now_filter_.clear();
  }
  // 기록용 거르기 전 판정: 어느 쪽이든 걸리면 걸림, 둘 다 걸리면 가까운 쪽(둘 다 비면 고정 띠의 점 수)
  scan_hit_ = !two ||
    (now_hit_.hit && (!held_hit_.hit || now_hit_.distance < held_hit_.distance)) ?
    now_hit_ : held_hit_;
  if (hold_band_ && resume_ahead_) {
    // 앞쪽 판: 지금 띠와(있으면) 고정 띠의 앞쪽 · 경로 가까이만
    std::vector<std::vector<Point2>> lines{now_line};
    if (two) {
      lines.push_back(held_);
    }
    around_hit_ = findAroundAhead(pts, table, {rx, ry}, resume_clear_radius_m_, lines,
        resume_half_m_, peers, p_.cluster, p_.min_points);
  } else if (hold_band_) {
    around_hit_ = findAround(pts, table, {rx, ry}, resume_clear_radius_m_, peers, p_.cluster,
        p_.min_points);
  }
  scan_ok_stamp_ = last_stamp_;
  scan_failed_ = false;
}

void PeopleStop::forgetScans()
{
  last_stamp_ = -1.0;
  scan_ok_stamp_ = -1.0;
  scan_failed_ = false;
  filter_.clear();
  now_filter_.clear();
  scan_hit_ = BandHit();
  held_hit_ = BandHit();
  now_hit_ = BandHit();
  around_hit_ = BandHit();
}

bool PeopleStop::sensing(double now) const
{
  // 나이가 음수면(scan이 지금보다 kFutureS 넘게 뒤 시각) 신선하지 않다
  const double age = now - scan_ok_stamp_;
  return path_ok_ && !scan_failed_ && scan_ok_stamp_ >= 0.0 && age >= -kFutureS &&
         age <= p_.scan_timeout_s;
}

bool PeopleStop::personNear(double now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return use_person_near_ && person_near_ && person_near_at_ >= 0.0 &&
         now - person_near_at_ <= person_near_timeout_s_;
}

geometry_msgs::msg::TwistStamped PeopleStop::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  // 품은 controller가 실패해도 아래에서 gate를 매기고 상한을 본 뒤 그 예외를 다시 던진다(명령은 0)
  geometry_msgs::msg::TwistStamped cmd;
  std::exception_ptr inner_error;
  try {
    cmd = inner_->computeVelocityCommands(pose, velocity, goal_checker);
  } catch (...) {
    inner_error = std::current_exception();
  }
  const double now = clock_->now().seconds();
  const bool near = personNear(now);
  bool map_ready = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ready = table_.ready();
  }
  Decision d;
  bool started = false, ended = false, blind_now = false, pose_ok = false, obstacle = false;
  bool over_cap = false, cap_first = false, vision_block = false, vision_stopping = false;
  std::string vision_why;
  BandHit h;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    computed_at_ = std::chrono::steady_clock::now();
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    pose_ok = lookup(base_frame_, rclcpp::Time(0, 0, clock_->get_clock_type()), rx, ry, ryaw);
    // 지켜보던 기다림을 새 계산이 이어받는다. 고정 띠를 켰으면 idleTick처럼 그 사이 움직였는지 먼저 본다.
    // 움직였으면 옛 고정 띠만 버린다(기다림 · 거르개 · gate는 그대로: 지금 경로의 띠와 둘레가 resume_s 비어야
    // 간다). 자세가 없으면 볼 수 있을 때까지 지켜보기를 남긴다
    bool dropped = false;
    if (watch_ && (!hold_band_ || pose_ok)) {
      if (hold_band_ && watchMoved(rx, ry) && !held_.empty()) {
        dropHeld();
        dropped = true;
      }
      watch_ = false;
    }
    if (pose_ok) {
      observe(rx, ry, ryaw);
    }
    // 고정 띠로 기다리는 동안은 둘레 반경 안의 덩어리도 띠 안 물체로 친다(빌 때까지 다시 출발하지 않는다)
    const bool around = hold_band_ && gate_.waiting() && around_hit_.hit;
    const BandHit * ob = bandObstacle();
    d = gate_.update(now, ob || around, ob ? ob->distance : filter_.last().distance, near,
        pose_ok && sensing(now));
    started = d.waiting && !last_wait_;
    ended = !d.waiting && last_wait_;
    blind_now = d.blind && !blind_logged_;
    blind_logged_ = d.blind;
    last_wait_ = d.waiting;
    h = ob ? *ob : filter_.last();
    obstacle = ob != nullptr;
    if (started) {
      wait_reason_ = obstacle ? "obstacle" : "person_near";
      end_reason_.clear();
      cap_reported_ = false;
      vision_blocked_ = false;
      vision_reason_.clear();
      if (hold_band_) {
        held_ = line_;
        held_seq_ = plan_seq_;
        held_hit_ = now_hit_;
        now_filter_ = filter_;  // 이 순간 두 띠는 같다: 지금 띠의 이어짐을 그대로 잇는다
      }
    } else if (ended) {
      endWait(hold_band_ ? "band_and_radius_clear_resume_s" : "band_clear_resume_s");
    }
    // 비전 종류 게이트: 띠 안 물체로 기다리는 동안 판단 결과가 object · robot이면 상한을 넘긴 것으로 친다
    if (vision_.enabled && d.waiting && obstacle && pose_ok && !vision_blocked_) {
      std::vector<VisionDetection> dets;
      double at = -1.0;
      {
        std::lock_guard<std::mutex> vlock(mutex_);
        dets = vision_dets_;
        at = vision_at_;
      }
      // 고정 띠가 있으면 두 띠 모두(장애물이 어느 띠에서든 올 수 있다)
      std::vector<std::vector<Point2>> lines{line_};
      if (!held_.empty()) {
        lines.push_back(now_line_);
      }
      const VisionGateResult g = visionGate(vision_, steadyS(), at, dets, lines, {rx, ry}, ryaw,
          p_.front, p_.half_width);
      vision_reason_ = g.reason;
      vision_blocked_ = g.verdict == VisionVerdict::GATE_BLOCK;
    }
    // 막아도 로봇이 선 뒤에 끝낸다(그동안은 기다림이라 명령 0). 속도는 controller_server가 넘긴 odom
    vision_block = d.waiting && vision_blocked_ &&
      visionStanding(vision_, velocity.linear.x, velocity.angular.z);
    vision_stopping = d.waiting && vision_blocked_ && !vision_block;
    vision_why = vision_reason_;  // 잠금 밖 기록용 사본
    over_cap = vision_block || (wait_cap_s_ > 0.0 && d.waiting && d.waited > wait_cap_s_);
    cap_first = over_cap && !cap_reported_;
    cap_reported_ = cap_reported_ || over_cap;
    // 예외를 던지기 전에 표지를 낸다(행동 트리가 실패 결과보다 먼저 받게)
    setCapped(cap_reported_ && d.waiting);
    sendDiag(now, d, near, started ? "wait_start" : ended ? "wait_end" :
      cap_first ? (vision_block ? "vision_block" : "wait_cap") :
      dropped ? "watch_moved_drop_band" : nullptr);
  }

  if (started) {
    if (obstacle) {
      RCLCPP_INFO(logger_, "%s: people stop waits, something %.2f m ahead at (%.2f, %.2f)%s",
        name_.c_str(), h.distance, h.nearest.x, h.nearest.y, near ? ", person_near" : "");
    } else {
      RCLCPP_INFO(logger_, "%s: people stop waits, person_near", name_.c_str());
    }
  } else if (ended) {
    RCLCPP_INFO(logger_, "%s: people stop goes on, the path is clear", name_.c_str());
  }
  if (blind_now) {
    RCLCPP_WARN(logger_, "%s: people stop holds the robot: %s", name_.c_str(),
      !pose_ok ? "no map pose" : "no path or no fresh scan placed on the map");
  }
  if (!map_ready) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000,
      "%s: people stop has no map yet, every scan point in the band counts", name_.c_str());
  }

  const Twist2 out = applyCap({cmd.twist.linear.x, cmd.twist.angular.z}, d.cap);
  cmd.twist.linear.x = out.v;
  cmd.twist.angular.z = out.w;
  setWait(d.waiting);
  if (vision_stopping && !over_cap) {
    // 막힘은 났고 서는 중: 품은 controller 실패로 끝내지 않고 명령 0으로 세운다(서면 게이트로 끝난다)
    inner_error = nullptr;
  }
  if (d.waiting && (over_cap || inner_error)) {
    // 예외로 끝나면 Nav2 Jazzy controller_server는 reset · cancel을 부르지 않는다: 기다리던 중이면 여기서
    // 지켜보기로 넘겨 신호 타이머가 기다림(people_wait 참)과 gate를 이어 가게 한다
    stopComputing();
  }
  if (over_cap) {
    // 기다림 상한: FollowPath를 실패로 끝내 부른 쪽(BT · pode_fsm · 관제)이 다른 길을 고르게 한다.
    // 기다림 · gate · people_wait 참은 그대로라 사람이 떠나 resume_s가 차기 전에는 다시 보낸 goal도 여기서 끝난다
    if (cap_first && vision_block) {
      RCLCPP_WARN(logger_, "%s: people stop vision kind gate: %s, failing the goal while standing",
        name_.c_str(), vision_why.c_str());
    } else if (cap_first) {
      RCLCPP_WARN(logger_, "%s: people stop waited %.1f s > wait_cap_s %.1f s, failing the goal"
        " while standing", name_.c_str(), d.waited, wait_cap_s_);
    }
    throw nav2_core::PatienceExceeded(vision_block ?
            "people stop vision kind gate: object or robot in the band" :
            "people stop waited longer than wait_cap_s");
  }
  if (inner_error) {
    std::rethrow_exception(inner_error);
  }
  return cmd;
}

double PeopleStop::steadyS()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void PeopleStop::setCapped(bool capped)
{
  if (capped == capped_) {
    return;
  }
  capped_ = capped;
  if (cap_pub_) {
    std_msgs::msg::Bool msg;
    msg.data = capped;
    cap_pub_->publish(msg);
  }
}

void PeopleStop::endWait(const char * reason)
{
  end_reason_ = reason;
  dropHeld();
}

void PeopleStop::dropHeld()
{
  if (!held_.empty()) {
    filter_ = now_filter_;  // 이제 filter_가 지금 경로의 띠를 본다
  }
  now_filter_.clear();
  held_.clear();
  held_hit_ = BandHit();
}

const BandHit * PeopleStop::bandObstacle() const
{
  const bool a = filter_.obstacle(), b = now_filter_.obstacle();
  if (b && (!a || now_filter_.last().distance < filter_.last().distance)) {
    return &now_filter_.last();
  }
  return a ? &filter_.last() : nullptr;
}

namespace
{
std::string num(double v)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.4f", v);
  return buf;
}

std::string xy(const Point2 & p)
{
  return "[" + num(p.x) + "," + num(p.y) + "]";
}

const char * flag(bool b)
{
  return b ? "true" : "false";
}
}  // namespace

void PeopleStop::sendDiag(double now, const Decision & d, bool near, const char * event)
{
  if (!diag_pub_) {
    return;
  }
  if (plan_event_ && !event) {
    event = "plan";
  }
  const auto wall = std::chrono::steady_clock::now();
  if (!event && std::chrono::duration<double>(wall - diag_at_).count() < period_s_ - 1e-3) {
    return;
  }
  diag_at_ = wall;
  plan_event_ = false;
  const char * state = d.waiting ? "wait" : d.blind ? "blind" :
    d.cap <= 0.0 ? "stop" : std::isfinite(d.cap) ? "slow" : "go";
  const BandHit * ob = bandObstacle();
  const bool obstacle = ob != nullptr;
  const BandHit & f = ob ? *ob : filter_.last();
  // controller 이름과 까닭은 jsonEscape를 지난다(state · event는 이 코드가 정한 낱말)
  std::string s = "{\"t\":" + num(now) + ",\"ctl\":\"" + jsonEscape(name_) + "\",\"state\":\"" +
    state + "\",\"event\":" + (event ? "\"" + std::string(event) + "\"" : std::string("null")) +
    ",\"cap\":" + num(d.cap) + ",\"waited\":" + num(d.waiting ? d.waited : 0.0) +
    ",\"wait_reason\":" +
    (d.waiting ? "\"" + jsonEscape(wait_reason_) + "\"" : std::string("null")) +
    ",\"end_reason\":" +
    (end_reason_.empty() ? std::string("null") : "\"" + jsonEscape(end_reason_) + "\"") +
    ",\"person_near\":" + flag(near) +
    ",\"pts\":" + std::to_string(scan_hit_.points) +
    ",\"clu\":" + std::to_string(scan_hit_.cluster) +
    ",\"hit\":" + flag(scan_hit_.hit) +
    ",\"held_hit\":" + (held_.empty() ? std::string("null") : std::string(flag(held_hit_.hit))) +
    ",\"now_hit\":" + flag(now_hit_.hit) + ",\"obstacle\":" + flag(obstacle) +
    ",\"d\":" + (obstacle ? num(f.distance) : std::string("null")) +
    ",\"nearest\":" + (obstacle ? xy(f.nearest) : std::string("null")) +
    ",\"hold\":" + flag(!held_.empty()) +
    ",\"around_pts\":" + std::to_string(around_hit_.points) +
    ",\"around_hit\":" + flag(around_hit_.hit) +
    ",\"around_d\":" + (around_hit_.hit ? num(around_hit_.distance) : std::string("null")) +
    ",\"plan_seq\":" + std::to_string(plan_seq_) + ",\"plan_t\":" + num(plan_at_) +
    ",\"band_seq\":" + std::to_string(held_.empty() ? plan_seq_ : held_seq_) +
    ",\"band\":" + (line_.empty() ? std::string("null") :
    "[" + xy(line_.front()) + "," + xy(line_.back()) + "]") +
    // 비전 게이트를 켰을 때만 칸을 더한다(끄면 지금 줄 그대로)
    (!vision_.enabled ? std::string() : ",\"vision\":" + (vision_reason_.empty() ?
    std::string("null") : "\"" + jsonEscape(vision_reason_) + "\"")) + "}";
  last_diag_ = s;
  std_msgs::msg::String msg;
  msg.data = std::move(s);
  diag_pub_->publish(msg);
}

void PeopleStop::setWait(bool waiting)
{
  if (signal_) {
    std::lock_guard<std::mutex> lock(signal_->mutex);
    sig_wait_ = waiting;
    sig_at_ = std::chrono::steady_clock::now();
  }
}

bool WaitSignal::current(std::chrono::steady_clock::time_point now) const
{
  for (const PeopleStop * m : members) {
    if (m->sig_wait_ && std::chrono::duration<double>(now - m->sig_at_).count() <= kStaleS) {
      return true;
    }
  }
  return false;
}

void WaitSignal::leave(PeopleStop * who)
{
  std::lock_guard<std::mutex> lock(mutex);
  members.erase(std::remove(members.begin(), members.end(), who), members.end());
  who->sig_wait_ = false;
  who->activated_ = false;
}

void WaitSignal::tick()
{
  std::lock_guard<std::mutex> lock(mutex);
  if (members.empty() || !pub) {
    return;  // 켜진(activate된) PeopleStop이 없으면 내지 않는다
  }
  for (PeopleStop * m : members) {
    const auto v = m->idleTick();
    if (v) {
      m->sig_wait_ = *v;
      m->sig_at_ = std::chrono::steady_clock::now();
    }
  }
  std_msgs::msg::Bool msg;
  msg.data = current(std::chrono::steady_clock::now());
  pub->publish(msg);
}

std::shared_ptr<WaitSignal> PeopleStop::signalFor(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic,
  double period_s)
{
  static std::mutex registry_mutex;
  static std::map<std::string, std::weak_ptr<WaitSignal>> registry;
  std::lock_guard<std::mutex> lock(registry_mutex);
  const std::string key = std::string(node->get_fully_qualified_name()) + "|" + topic;
  if (auto found = registry[key].lock()) {
    return found;
  }
  auto signal = std::make_shared<WaitSignal>();
  signal->pub = node->create_publisher<std_msgs::msg::Bool>(
    topic, rclcpp::QoS(10).reliable().durability_volatile());
  signal->pub->on_activate();  // 켜짐은 members로 따로 본다
  std::weak_ptr<WaitSignal> weak = signal;
  signal->timer = node->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(period_s)),
    [weak]() {
      if (auto s = weak.lock()) {
        s->tick();
      }
    });
  registry[key] = signal;
  return signal;
}

bool PeopleStop::cancel()
{
  const bool done = inner_->cancel();
  stopComputing();
  return done;
}

void PeopleStop::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  inner_->setSpeedLimit(speed_limit, percentage);
}

void PeopleStop::reset()
{
  inner_->reset();
  stopComputing();
}

void PeopleStop::stopComputing()
{
  bool clear = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    computed_at_ = {};
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (last_wait_) {
      // 기다리던 중에 goal이 끝났다(pode_fsm 양보 · 관제 취소): 이 기다림을 계산 대신 scan으로 지켜본다.
      // 사람이 띠를 resume_s 비우거나 로봇이 kWatchMoveM 움직이면 거짓이 된다. 지금 자세가 없으면
      // 다음에 자세를 얻을 때 기준 자리를 정하고, 끝내 없으면 신호의 kStaleS 신선도로 끝난다
      watch_ = true;
      watch_placed_ = lookup(base_frame_, rclcpp::Time(0, 0, clock_->get_clock_type()), rx, ry,
          ryaw);
      watch_at_ = {rx, ry};
    } else {
      watch_ = false;
      gate_.reset();
      filter_.clear();
      now_filter_.clear();
      last_wait_ = false;
      held_.clear();
      setCapped(false);
      clear = true;
    }
    blind_logged_ = false;
  }
  if (clear) {
    setWait(false);
  }
}

bool PeopleStop::watchMoved(double rx, double ry)
{
  if (!watch_placed_) {
    watch_at_ = {rx, ry};
    watch_placed_ = true;
  }
  return std::hypot(rx - watch_at_.x, ry - watch_at_.y) > kWatchMoveM;
}

void PeopleStop::endWatch(double now, bool near, const char * reason, const Decision & d)
{
  watch_ = false;
  gate_.reset();
  last_wait_ = false;
  setCapped(false);
  endWait(reason);
  filter_.clear();  // endWait가 넘긴 지금 띠의 거르개까지 비운다
  sendDiag(now, d, near, "wait_end");
}

std::optional<bool> PeopleStop::idleTick()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (std::chrono::duration<double>(std::chrono::steady_clock::now() - computed_at_).count() <
    kComputeGapS)
  {
    return std::nullopt;  // 계산 중: 값은 계산이 매긴다
  }
  if (!watch_) {
    return false;
  }
  const double now = clock_->now().seconds();
  const bool near = personNear(now);
  auto stop_watch = [&](const char * reason, const Decision & d) {
      endWatch(now, near, reason, d);
      return false;
    };
  // 볼 수 없는 동안: 빈 띠 시계를 처음부터 다시 세게 하고(gate가 sensing 거짓이면 시계를 끈다) 값은 매기지 않는다
  auto blind = [&]() -> std::optional<bool> {
      const BandHit * ob = bandObstacle();
      gate_.update(now, ob != nullptr, ob ? ob->distance : filter_.last().distance, near, false);
      return std::nullopt;
    };
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  if (!lookup(base_frame_, rclcpp::Time(0, 0, clock_->get_clock_type()), rx, ry, ryaw)) {
    return blind();
  }
  if (watchMoved(rx, ry)) {
    return stop_watch("watch_moved", Decision());
  }
  observe(rx, ry, ryaw);
  if (!sensing(now)) {
    return blind();
  }
  const bool around = hold_band_ && gate_.waiting() && around_hit_.hit;
  const BandHit * ob = bandObstacle();
  const Decision d = gate_.update(now, ob || around, ob ? ob->distance : filter_.last().distance,
      near, true);
  if (!d.waiting) {
    return stop_watch(hold_band_ ? "watch_band_and_radius_clear_resume_s" :
             "watch_band_clear_resume_s", d);
  }
  sendDiag(now, d, near, nullptr);
  return true;
}

}  // namespace pode_people_stop

PLUGINLIB_EXPORT_CLASS(pode_people_stop::PeopleStop, nav2_core::Controller)
