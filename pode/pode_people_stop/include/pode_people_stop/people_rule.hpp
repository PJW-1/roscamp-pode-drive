// 사람 앞 정지 규칙(TT-73): 경로 띠 안의 지도에 없는 점, 감속 · 정지, 다시 출발 시각.
// 설계 docs/design_people_stop_2026-12-05.md. ROS 없이 시험한다.
// NearTable · bandLine · findInBand · ObstacleFilter는 feat/cleaner-static-obstacle-2026-12-03의
// pode/pode_follow_wall/src/static_watch.cpp(TT-75)에서 옮겨 왔다. 바꾼 점: 경로를 점 목록으로 받고,
// 로봇을 경로 전체에서 가장 가까운 구간에 내리며, 다른 로봇 자리(원) 안의 점을 뺀다.
#ifndef PODE_PEOPLE_STOP__PEOPLE_RULE_HPP_
#define PODE_PEOPLE_STOP__PEOPLE_RULE_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace pode_people_stop
{

struct Point2
{
  double x{0.0};
  double y{0.0};
};

struct Circle
{
  double x{0.0};
  double y{0.0};
  double r{0.0};
};

// 띠 · 거리 · 시각 값. 기본값은 설계 4절 표와 같다
struct PeopleParams
{
  double tau{0.05};  // 지도 여유: 점에서 이 안에 지도의 막힌 칸이 있으면 지도에 있는 점
  double half_width{0.076};  // 띠 반폭(경로 중심선에서): 몸 반폭 0.056 + 0.02
  double front{0.04};  // 몸 앞면(중심에서)
  double end_margin{0.03};  // 경로 끝 너머로 front + 이만큼까지 본다
  double cluster{0.10};  // 덩어리 반지름
  int min_points{3};  // 덩어리 최소 점 수
  int scans{2};  // 이어짐 k(scan 수)
  double same_place{0.15};  // 이어지는 scan의 장애물 점이 이 안이면 같은 자리
  double slow_m{0.30};  // 몸 앞면에서 이 안이면 감속(띠 길이도 이것)
  double stop_m{0.15};  // 몸 앞면에서 이 안이면 정지하고 기다림
  double min_speed{0.04};  // 감속 구간의 가장 낮은 허용 속도(m/s)
  double max_speed{0.12};  // 감속 구간 시작의 허용 속도(m/s)
  double resume_s{1.0};  // 기다리는 중 띠가 이만큼 비면 다시 출발
  double scan_timeout_s{0.5};  // scan이 이만큼 안 오면 멈춤
  double peer_radius{0.15};  // 다른 로봇 자리에서 이 안의 점은 뺀다
};

// 지도에서 radius 안에 막힌 칸이 있는 칸 표
class NearTable
{
public:
  void build(
    int width, int height, double resolution, double origin_x, double origin_y,
    const std::vector<std::int8_t> & data, double radius, int occupied_threshold);
  bool ready() const {return width_ > 0;}
  bool near(double x, double y) const;  // 지도 밖이면 false

private:
  double ox_{0.0}, oy_{0.0}, res_{1.0};
  int width_{0}, height_{0};
  std::vector<std::uint8_t> near_;
};

// 로봇(x, y)을 경로에 내린 점부터 length까지의 꺾은선. 경로 끝 너머로는 마지막 구간 방향으로 extra까지
std::vector<Point2> bandLine(
  const std::vector<Point2> & path, double x, double y, double length, double extra);

struct BandHit
{
  bool hit{false};
  int points{0};  // 띠 안의 지도에 없는 점
  int cluster{0};  // 장애물 덩어리의 점
  double distance{0.0};  // 몸 앞면부터 띠를 따라 잰 거리
  Point2 nearest{};
};

// 지도 틀 점 가운데 띠(line에서 half 안) 안의 지도에 없는 점(peers 원 안의 점은 뺀다).
// 띠를 따라 가까운 점부터 보아 둘레 cluster 안에 min_points가 모이는 첫 점이 장애물(nearest)이다.
// table이 준비되지 않았으면 모든 점을 지도에 없는 점으로 본다(멈춤 쪽)
BandHit findInBand(
  const std::vector<Point2> & map_points, const NearTable & table,
  const std::vector<Point2> & line, const std::vector<Circle> & peers,
  double front, double half, double cluster, int min_points);

// 로봇 둘레(center에서 radius 안)의 지도에 없는 점(peers 원 안은 뺀다). 가까운 점부터 보아 둘레 cluster 안에
// min_points가 모이는 첫 점이 덩어리다(hit). distance는 center에서 그 점까지. 기다림 고정 띠의 다시 출발 검사
BandHit findAround(
  const std::vector<Point2> & map_points, const NearTable & table, const Point2 & center,
  double radius, const std::vector<Circle> & peers, double cluster, int min_points);

// 둘레 검사의 앞쪽 판(resume_clear_ahead): findAround와 같지만 lines 가운데 하나의 띠 위(띠 시작 뒤 · 끝 너머가
// 아니고 중심선에서 half 안)인 점만 센다. 띠는 로봇을 경로에 내린 점에서 갈 방향으로 그리므로 로봇 뒤와 경로에서
// 먼 옆의 점은 빠진다. 줄이 없으면(점 둘 미만인 줄만 있으면) 아무 점도 세지 않는다
BandHit findAroundAhead(
  const std::vector<Point2> & map_points, const NearTable & table, const Point2 & center,
  double radius, const std::vector<std::vector<Point2>> & lines, double half,
  const std::vector<Circle> & peers, double cluster, int min_points);

// 점 하나의 띠 위 거리(몸 앞면부터). 띠 밖이면 음수
double alongBand(const std::vector<Point2> & line, const Point2 & p, double front, double half);

// 같은 자리 k번 이어짐으로 "있음", 덩어리 없는 scan k번으로 "없음".
// "있음"인 동안 다른 자리의 hit는 k번 이어지기 전까지 last()보다 가까울 때만 last()를 바꾼다
class ObstacleFilter
{
public:
  bool update(const BandHit & h, int k, double same);
  bool obstacle() const {return obstacle_;}
  const BandHit & last() const {return last_;}
  void setDistance(double d) {last_.distance = d;}
  void clear();

private:
  bool obstacle_{false};
  bool have_prev_{false};
  Point2 prev_{};
  int hits_{0};
  int misses_{0};
  BandHit last_;
};

constexpr double kNoCap = std::numeric_limits<double>::infinity();

// 감속 구간의 허용 속도: stop_m 이하 0, slow_m 이상 제한 없음, 그 사이는 직선으로 min_speed~max_speed
double speedCap(double distance, const PeopleParams & p);

struct Decision
{
  double cap{kNoCap};  // 허용 속도(m/s). 0이면 정지
  bool waiting{false};  // 사람(띠 안 물체 또는 person_near) 때문에 서서 기다리는 중
  bool blind{false};  // scan · 지도 · 자세가 없어 서 있음(waiting은 거짓)
  double waited{0.0};  // 이번 기다림이 이어진 시간(s)
};

// 시각 규칙: 정지 거리 안에 물체가 있거나 person_near면 기다림을 시작한다.
// 기다리는 동안은 띠 전체(slow_m 안)에 물체가 없고 person_near도 아닌 때가 resume_s 이어져야 풀린다
class WaitGate
{
public:
  explicit WaitGate(const PeopleParams & p = PeopleParams()) : p_(p) {}
  // obstacle: 띠 안 물체 있음(거르개 뒤), distance: 그 거리, sensing: scan · 지도 · 자세가 모두 있음
  Decision update(double t, bool obstacle, double distance, bool person_near, bool sensing);
  void reset();
  bool waiting() const {return waiting_;}

private:
  PeopleParams p_;
  bool waiting_{false};
  double since_{0.0};
  bool clearing_{false};
  double clear_since_{0.0};
};

struct Twist2
{
  double v{0.0};
  double w{0.0};
};

// 명령을 허용 속도로 줄인다. |v|가 cap보다 크면 v와 w를 같은 비율로(곡률 그대로), cap 0이면 (0, 0)
Twist2 applyCap(const Twist2 & cmd, double cap);

// JSON 문자열 안에 넣을 수 있게 따옴표 · 역사선 · 제어 문자(0x00~0x1f)를 바꾼다(감지 상태 기록)
std::string jsonEscape(const std::string & s);

}  // namespace pode_people_stop

#endif  // PODE_PEOPLE_STOP__PEOPLE_RULE_HPP_
