#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace pode_closing_guard
{

// ---- 비키기 계획(ROS 없음). 좌표는 모두 계획할 때의 base 틀(x 앞, y 왼쪽) ----
struct Pt
{
  double x;
  double y;
};

struct Pose2
{
  double x;
  double y;
  double yaw;
};

struct DodgeParams
{
  double speed{0.08};       // 비키는 직선 · 호 속도(m/s)
  double back_m{0.15};      // 뒤 · 뒤 호 후보의 길이(m)
  double side_m{0.12};      // 옆 후보: 제자리 90도 돈 뒤 앞으로 가는 길이(m)
  double arc_w{0.6};        // 뒤 호 후보의 회전 속도(rad/s)
  double turn_w{1.0};       // 옆 후보의 제자리 회전 속도(rad/s)
  double margin_m{0.03};    // 지나는 자리마다 몸과 다른 물체 사이에 남길 거리(m)
  double keep_m{0.10};      // 끝 자리에서 같은 쪽으로 더 비어 있어야 할 거리: 벽 · 로봇 쪽으로 비키지 않는다(m)
  // 몸 다각형에서 이만큼 안의 점은 자기 몸(트레이 기둥 등)으로 보고 뺀다(m). 넓히면 그 안의 진짜 물체도 계획에서
  // 빠지므로 2 cm로 둔다. 12-23 실물 기록에서 pode1 기둥 점은 몸 뒤 테두리에서 최대 2.1 cm였다
  // (results/2026-12-23/closing_guard/replay/summary.md 9절): 실물 pode1 · pode3에서는 그 점이 남아 뒤로 비키기가
  // 막힐 수 있다(실물 전에 정할 것)
  double self_m{0.02};
  double away_m{0.03};      // 끝 자리가 다가오는 것에서 적어도 이만큼은 더 멀어져야 한다(m)
};

void check_dodge_params(const DodgeParams & p);

enum class DodgeKind {kBack, kBackLeft, kBackRight, kSideLeft, kSideRight};

const char * kind_name(DodgeKind kind);

// v가 0이 아니면 length는 지나는 길이(m), v가 0이면 도는 각(rad). w의 부호가 도는 쪽이다
struct Segment
{
  double v;
  double w;
  double length;
};

struct DodgePlan
{
  DodgeKind kind;
  std::vector<Segment> segs;
  Pose2 end;
  double score;
};

struct Candidate
{
  DodgeKind kind;
  bool ok;
  std::string why;  // 버린 까닭: blocked · costmap · no_room_beyond · not_away
  double score;
};

// 모양 도우미
std::vector<Pt> place(const std::vector<Pt> & footprint, const Pose2 & pose);
double polygon_distance(const std::vector<Pt> & polygon, const Pt & p);  // 안이면 0
double signed_polygon_distance(const std::vector<Pt> & polygon, const Pt & p);  // 안이면 음수(테두리까지)
double clearance(const std::vector<Pt> & footprint, const Pose2 & pose, const std::vector<Pt> & points);
// 조각들을 따라 step_m · step_rad보다 촘촘히 자세를 뽑는다(첫 자세 = 원점 포함)
std::vector<Pose2> trace(const std::vector<Segment> & segs, double step_m, double step_rad);

// 몸 다각형을 self_m만큼 키운 안쪽 점을 뺀다(자기 몸에서 돌아온 반환)
std::vector<Pt> drop_self(const std::vector<Pt> & footprint, const std::vector<Pt> & points, double self_m);

// 후보 다섯을 재서 고른다. points는 자기 몸을 뺀 라이다 점, threat는 다가오는 것의 점.
// pose_ok는 계획 틀의 자세가 local costmap에서 괜찮은지(비우면 보지 않는다). report에 후보마다 결과를 담는다
std::optional<DodgePlan> plan_dodge(
  const std::vector<Pt> & footprint, const std::vector<Pt> & points, const std::vector<Pt> & threat,
  const DodgeParams & p, const std::function<bool(const Pose2 &)> & pose_ok = {},
  std::vector<Candidate> * report = nullptr);

// 지금 명령 (v, w)를 horizon_s 동안 이어 가면 다른 점에 margin_m보다 가까워지는지. 멀어지는 점은 보지 않는다
bool step_safe(
  const std::vector<Pt> & footprint, const std::vector<Pt> & points, double v, double w,
  double horizon_s, double margin_m);

}  // namespace pode_closing_guard
