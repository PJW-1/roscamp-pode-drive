"""시뮬 전용 도크 대역(sim_dock_stub)의 판정과 켜도 되는지 검사. ROS 없이 돈다.
스테이션 측면 도킹(지도 dock_markers에 ID 1로 있을 때): 앞 자리에서 실물 도킹 노드 순서대로
마커로 다가가고, 벽을 보고, 벽 앞까지 가고, 왼쪽으로 돌아 도크 자리에 선다(side_plan, side_step).
그 밖의 스테이션 도크: 로봇은 움직이지 않고, 도크 지점에 놓인 실제 위치를 재서
APPROACH, ALIGN, DONE 피드백과 결과를 낸다.
주차 칸 마커 도킹(지도에 dock_markers가 있을 때): 앞 자리에서 실물 도킹 노드 순서대로
마커 쪽으로 다가가고, 제자리에서 돌고, 후진해 칸에 선다(park_plan, park_step).
Gazebo 시각(use_sim_time)과 isolation.py를 통과한 망에서만 켜진다.
"""
from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import yaml
from fleet_core.fleet_map.fleet_map import BODY_RADIUS_M
from fleet_core.fleet_map.geometry import point_rect_distance, wall_gap

from fleet_gz_sim.isolation import problems as isolation_problems

REACH_M = 0.15  # 성공 결과의 위치 기준(R4)과 같다
SIDE_MARKER = 1  # 측면 도킹 마커 ID(fleet_map markers.SIDE)
PARK_MARKER = 2  # 주차 마커 ID(fleet_map markers.PARK)
VIEW_RAD = math.radians(31.0)  # 카메라 가운데에서 이 안에 마커가 있어야 보인다(실물 camera_hfov_deg 62의 절반)
AIM_RAD = math.radians(10.0)  # 마커 쪽과 이보다 틀어져 있으면 제자리에서 먼저 돈다
PARK_SPEED_MPS = 0.05  # 주차 도킹 직진 상한
PARK_MIN_MPS = 0.01
PARK_TURN_RADPS = 0.6  # 주차 도킹 회전 상한
PARK_MIN_RADPS = 0.15
PARK_AT_M = 0.005  # 진행 방향 남은 거리가 이 안이면 그 단계 끝
PARK_YAW_RAD = math.radians(2.0)  # 제자리 회전 끝
PARK_LIMIT_S = 30.0  # Gazebo 시간으로 이만큼 안에 못 끝내면 멈추고 실패한다
_K_V, _K_YAW, _K_LAT, _K_TURN = 1.0, 2.0, 10.0, 1.5
_LAT_MAX_RAD = 0.35


@dataclass(frozen=True)
class ParkPlan:
    turn: tuple[float, float]  # 다가가기가 끝나는 자리(카메라~마커 park camera_m)
    end: tuple[float, float]   # 칸(P-n)
    face: float                # 앞 자리에서 마커를 보는 방향
    end_yaw: float             # 칸에서 보는 방향(마커 반대쪽)


def park_plan(site, dock_id: str) -> ParkPlan | None:
    """주차 칸 마커 도킹의 자리들. 주차 칸이 아니거나 지도에 마커 표가 없으면 None."""
    front = getattr(site, "fronts", {}).get(dock_id)
    if dock_id not in site.parking or front is None or front.marker != PARK_MARKER:
        return None
    reverse_m = float(yaml.safe_load(site.source_text)["dock_markers"]["park"]["reverse_m"])
    ex, ey = site.node_pose(dock_id)
    end_yaw = site.nodes[dock_id].yaw
    turn = (ex + reverse_m * math.cos(end_yaw), ey + reverse_m * math.sin(end_yaw))
    return ParkPlan(turn=turn, end=(ex, ey), face=front.yaw, end_yaw=end_yaw)


@dataclass(frozen=True)
class SidePlan:
    marker: tuple[float, float]
    camera_m: float  # 카메라가 회전 중심보다 앞선 거리
    start_m: float   # 다가가기가 끝나는 회전 중심~마커 거리
    wall_yaw: float  # 벽을 정면으로 보는 방향
    end: tuple[float, float]  # 도크 자리
    end_yaw: float


def side_plan(site, node: str) -> SidePlan | None:
    """스테이션 도크 자리(node)의 ID 1 측면 도킹 자리들. 스테이션이 아니거나 ID 1 마커가 없으면 None."""
    front = getattr(site, "fronts", {}).get(node)
    if front is None or node in site.parking or front.marker != SIDE_MARKER:
        return None
    table = yaml.safe_load(site.source_text)["dock_markers"]
    camera_m = float(table["camera_m"])
    end_yaw = site.nodes[node].yaw
    return SidePlan(marker=front.marker_xy, camera_m=camera_m,
                    start_m=camera_m + float(table["side"]["approach_m"]),
                    wall_yaw=math.remainder(end_yaw - math.pi / 2, math.tau),  # 끝에서 왼쪽으로 90도 돈다
                    end=site.node_pose(node), end_yaw=end_yaw)


def on_the_dock(plan: SidePlan, pose, front_xy) -> bool:
    """앞 자리를 끈 관제가 도크 자리까지 몰고 왔는지: 성공 범위 안이고, 앞 자리에서 마커를 보는 방향보다 끝 방향에 가깝다.

    앞 자리를 쓰는 관제는 마커 쪽 15도 안에서만 Dock을 부르므로 방향으로 갈린다(W와 W_F는 7 cm 사이라 거리로는 못 가른다)."""
    aim = math.atan2(plan.marker[1] - front_xy[1], plan.marker[0] - front_xy[0])
    off = [abs(math.remainder(pose[2] - yaw, math.tau)) for yaw in (plan.end_yaw, aim)]
    return math.dist(pose[:2], plan.end) <= REACH_M and off[0] < off[1]


def _clamp(value: float, top: float) -> float:
    return max(-top, min(top, value))


def _track(pose, goal, heading: float, forward: bool) -> tuple[float, float, float]:
    """heading을 보고 goal까지 곧게(앞이나 뒤로) 간다. (v, w, 진행 방향 남은 거리 절댓값)"""
    move = heading if forward else heading + math.pi
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    along = dx * math.cos(move) + dy * math.sin(move)
    if along < 0:  # goal을 지났다: 반대로 되돌아간다
        move, along, forward = move + math.pi, -along, not forward
    side = -dx * math.sin(move) + dy * math.cos(move)
    facing = pose[2] if forward else pose[2] + math.pi  # 뒤로 갈 때는 뒤를 앞으로 보고 계산한다
    want = move + _clamp(_K_LAT * side, _LAT_MAX_RAD)
    w = _clamp(_K_YAW * math.remainder(want - facing, math.tau), PARK_TURN_RADPS)
    speed = min(PARK_SPEED_MPS, max(PARK_MIN_MPS, _K_V * along))
    return (speed if forward else -speed), w, along


def _turn(pose, yaw: float) -> float | None:
    """제자리에서 yaw로 도는 속도. 다 돌았으면 None."""
    err = math.remainder(yaw - pose[2], math.tau)
    if abs(err) <= PARK_YAW_RAD:
        return None
    return math.copysign(min(PARK_TURN_RADPS, max(PARK_MIN_RADPS, _K_TURN * abs(err))), err)


# 실물이 실패로 끝내는 경우: 마커가 안 보임, 벽 쪽으로 더 갈 거리가 없음(후진하지 않는다)
SIDE_FAILED = {"hidden": "the marker is out of the camera view", "too_close": "closer to the wall than the dock"}


def side_step(plan: SidePlan, phase: str, pose) -> tuple[str, float, float]:
    """한 주기 명령. phase: approach -> face -> wall -> side -> step -> done, 또는 SIDE_FAILED. (다음 phase, v, w)

    속도는 주차 도킹과 같은 상한을 쓴다. 실물(0.03 m/s, 0.15 rad/s)보다 빠르므로 걸린 시간은 실물 값이 아니다."""
    if phase == "approach":
        dx, dy = plan.marker[0] - pose[0], plan.marker[1] - pose[1]
        cx, cy = dx - plan.camera_m * math.cos(pose[2]), dy - plan.camera_m * math.sin(pose[2])
        if abs(math.remainder(math.atan2(cy, cx) - pose[2], math.tau)) > VIEW_RAD:
            return "hidden", 0.0, 0.0
        left, err = math.hypot(dx, dy) - plan.start_m, math.remainder(math.atan2(dy, dx) - pose[2], math.tau)
        if left > PARK_AT_M:
            v = 0.0 if abs(err) > AIM_RAD else min(PARK_SPEED_MPS, max(PARK_MIN_MPS, _K_V * left))
            return phase, v, _clamp(_K_YAW * err, PARK_TURN_RADPS)
        phase = "face"
    if phase == "face":
        w = _turn(pose, plan.wall_yaw)
        if w is not None:
            return phase, 0.0, w
        phase = "wall"
    if phase == "wall":
        ux, uy = math.cos(plan.wall_yaw), math.sin(plan.wall_yaw)
        left = (plan.end[0] - pose[0]) * ux + (plan.end[1] - pose[1]) * uy
        if left < -PARK_AT_M:
            return "too_close", 0.0, 0.0
        if left > PARK_AT_M:
            v, w, _ = _track(pose, (pose[0] + left * ux, pose[1] + left * uy), plan.wall_yaw, True)
            return phase, v, w
        phase = "side"
    if phase == "side":
        w = _turn(pose, plan.end_yaw)
        if w is not None:
            return phase, 0.0, w
        phase = "step"
    if phase == "step":
        v, w, left = _track(pose, plan.end, plan.end_yaw, True)
        if left > PARK_AT_M:
            return phase, v, w
    return "done", 0.0, 0.0


def park_step(plan: ParkPlan, phase: str, pose) -> tuple[str, float, float]:
    """한 주기 명령. phase: approach -> turn -> reverse -> done. (다음 phase, v m/s, w rad/s)"""
    if phase == "approach":
        v, w, left = _track(pose, plan.turn, plan.face, True)
        if left > PARK_AT_M:
            return phase, v, w
        phase = "turn"
    if phase == "turn":
        w = _turn(pose, plan.end_yaw)
        if w is not None:
            return phase, 0.0, w
        phase = "reverse"
    if phase == "reverse":
        v, w, left = _track(pose, plan.end, plan.end_yaw, False)
        if left > PARK_AT_M:
            return phase, v, w
    return "done", 0.0, 0.0


def body_gaps(site, xy) -> tuple[float, float]:
    """기록 전용: (진열대까지 틈, 벽까지 틈) m. 몸은 반지름 BODY_RADIUS_M 원, 겹치면 음수.

    진열대는 지도 shelves와 sim_shelves를 모두 본다(fleet_core coverage와 같다)."""
    shelves = dict.fromkeys(tuple(r) for r in (*site.shelves, *site.sim_shelves))
    shelf = min((point_rect_distance(r, *xy) for r in shelves), default=math.inf)
    return shelf - BODY_RADIUS_M, wall_gap(site.bounds(), *xy) - BODY_RADIUS_M


def park_feedback(phase: str) -> str:
    """움직이는 도킹(주차, 측면)의 단계를 스테이션 도크와 같은 피드백 단계로."""
    return {"approach": "APPROACH", "done": "DONE"}.get(phase, "ALIGN")


def dock_phase(elapsed: float, duration: float) -> str:
    done = elapsed / max(duration, 1e-6)
    return "APPROACH" if done < 0.5 else "ALIGN" if done < 1.0 else "DONE"


def dock_outcome(pose, dock_xy, reach_m: float = REACH_M) -> tuple[bool, float, float, float]:
    """(성공, x 오차 cm, y 오차 cm, 방향 오차 deg). 오차는 지도 좌표다.

    레인 지도에는 도크 방향이 없어서 방향 오차는 재지 않는다(0)."""
    ex, ey = pose[0] - dock_xy[0], pose[1] - dock_xy[1]
    return math.hypot(ex, ey) <= reach_m + 1e-9, ex * 100.0, ey * 100.0, 0.0


class ClockWatch:
    """limit_s 실제 초 동안 Gazebo 시각이 멈췄는지 알려 준다."""

    def __init__(self, limit_s: float):
        self.limit_s = limit_s
        self._sim: float | None = None
        self._since = 0.0

    def stalled(self, sim_now: float, wall_now: float) -> bool:
        if self._sim is None or sim_now != self._sim:
            self._sim, self._since = sim_now, wall_now
            return False
        return wall_now - self._since > self.limit_s


def dock_done(elapsed: float, duration: float) -> bool:
    """도크 목표를 끝내도 되는지: duration_s가 지났고 목표 이후 Gazebo 시각이 움직였어야 한다."""
    return elapsed > 0.0 and elapsed >= duration


def stub_may_answer(ros_time_active: bool, now_s: float) -> bool:
    """Gazebo 시각이 흐르는 동안에만 도크 목표에 답한다."""
    return ros_time_active and now_s > 0.0


def dock_stub_problems(use_sim_time: bool, env: Mapping[str, str], *, rmw: str | None = None,
                       workdir: Path | None = None) -> list[str]:
    """도크 대역을 켜면 안 되는 이유 목록. 비면 켜도 된다."""
    found = [] if use_sim_time else ["use_sim_time is false: the dock stub runs only on "
                                     "Gazebo time"]
    return found + isolation_problems(env, rmw=rmw, workdir=workdir)


def require_dock_stub_allowed(use_sim_time: bool, env: Mapping[str, str], *,
                              rmw: str | None = None, workdir: Path | None = None) -> None:
    found = dock_stub_problems(use_sim_time, env, rmw=rmw, workdir=workdir)
    if found:
        raise RuntimeError("sim_dock_stub refused:\n  " + "\n  ".join(found))
