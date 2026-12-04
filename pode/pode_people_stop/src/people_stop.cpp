#include "pode_people_stop/people_stop.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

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

  RCLCPP_INFO(logger_, "%s: people stop wrapping %s (band %.3f m, slow %.2f m, stop %.2f m,"
    " resume %.1f s, person_near %s)", name.c_str(), inner_type.c_str(), p_.half_width, p_.slow_m,
    p_.stop_m, p_.resume_s, use_person_near_ ? "on" : "off");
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
    blind_logged_ = false;
    watch_ = false;
    last_wait_ = false;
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
  const auto line = band(rx, ry, ryaw);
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
    // scan 사이: 마지막 장애물 점까지의 거리를 지금 자세로 다시 잰다
    if (filter_.obstacle()) {
      const double d = alongBand(line, filter_.last().nearest, p_.front, p_.half_width);
      if (d >= 0.0) {
        filter_.setDistance(d);
      }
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
  const double reach = p_.front + p_.slow_m + p_.half_width + 0.3;  // 띠 밖 먼 점은 일찍 버린다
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
  const BandHit hit = findInBand(pts, table, line, peers, p_.front, p_.half_width, p_.cluster,
      p_.min_points);
  filter_.update(hit, p_.scans, p_.same_place);
  scan_ok_stamp_ = last_stamp_;
  scan_failed_ = false;
}

void PeopleStop::forgetScans()
{
  last_stamp_ = -1.0;
  scan_ok_stamp_ = -1.0;
  scan_failed_ = false;
  filter_.clear();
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
  geometry_msgs::msg::TwistStamped cmd = inner_->computeVelocityCommands(pose, velocity,
      goal_checker);
  const double now = clock_->now().seconds();
  const bool near = personNear(now);
  bool map_ready = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ready = table_.ready();
  }
  Decision d;
  bool started = false, ended = false, blind_now = false, pose_ok = false, obstacle = false;
  BandHit h;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    computed_at_ = std::chrono::steady_clock::now();
    watch_ = false;
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    pose_ok = lookup(base_frame_, rclcpp::Time(0, 0, clock_->get_clock_type()), rx, ry, ryaw);
    if (pose_ok) {
      observe(rx, ry, ryaw);
    }
    d = gate_.update(now, filter_.obstacle(), filter_.last().distance, near,
        pose_ok && sensing(now));
    started = d.waiting && !last_wait_;
    ended = !d.waiting && last_wait_;
    blind_now = d.blind && !blind_logged_;
    blind_logged_ = d.blind;
    last_wait_ = d.waiting;
    h = filter_.last();
    obstacle = filter_.obstacle();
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
  return cmd;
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
      last_wait_ = false;
      clear = true;
    }
    blind_logged_ = false;
  }
  if (clear) {
    setWait(false);
  }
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
  auto stop_watch = [this]() {
      watch_ = false;
      gate_.reset();
      filter_.clear();
      last_wait_ = false;
      return false;
    };
  const double now = clock_->now().seconds();
  const bool near = personNear(now);
  // 볼 수 없는 동안: 빈 띠 시계를 처음부터 다시 세게 하고(gate가 sensing 거짓이면 시계를 끈다) 값은 매기지 않는다
  auto blind = [&]() -> std::optional<bool> {
      gate_.update(now, filter_.obstacle(), filter_.last().distance, near, false);
      return std::nullopt;
    };
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  if (!lookup(base_frame_, rclcpp::Time(0, 0, clock_->get_clock_type()), rx, ry, ryaw)) {
    return blind();
  }
  if (!watch_placed_) {
    watch_at_ = {rx, ry};
    watch_placed_ = true;
  }
  if (std::hypot(rx - watch_at_.x, ry - watch_at_.y) > kWatchMoveM) {
    return stop_watch();
  }
  observe(rx, ry, ryaw);
  if (!sensing(now)) {
    return blind();
  }
  const Decision d = gate_.update(now, filter_.obstacle(), filter_.last().distance, near, true);
  if (!d.waiting) {
    return stop_watch();
  }
  return true;
}

}  // namespace pode_people_stop

PLUGINLIB_EXPORT_CLASS(pode_people_stop::PeopleStop, nav2_core::Controller)
