"""관제가 시킨 첫 이동을 판정한다. ROS 없이 돌고, 판이 남긴 파일만 읽는다:
관제 기록(fleet_record.jsonl), 참 자세(truth.csv), 토픽을 내는 쪽(topics.jsonl), 끝난 노드(exits.jsonl).

    python3 fleet_check.py --wait <fleet_record.jsonl> [--seconds 240]    첫 이동이 끝나거나 한도를 넘길 때까지 기다림
    python3 fleet_check.py <결과 폴더>    판정하고 <폴더>/fleet.json을 쓴다

기준은 README.md "관제 이동 하나의 판정 기준"과 같다.
"""

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import arena_map

ROBOT, LAYOUT = "pode1", "v7"
# ---- 판정 기준 (README.md "관제 이동 하나의 판정 기준") ----
TIME_LIMIT = 60.0  # s, 시뮬 시각
GOAL_ERROR = 0.080  # m
MIN_GAP = 0.0  # m, 이 값보다 커야 한다
REAL_TIME = 0.95
TRUTH_HOLE = 0.10  # s
WATCH_HOLE = 1.0  # s
# fleet.launch.py와 브리지가 내는 쪽 전부. behavior_server는 회복 동작(backup, wait)마다 하나씩 만든다
PUBLISHERS = {f"/{ROBOT}/cmd_vel": [f"/{ROBOT}/behavior_server"] * 2 + [f"/{ROBOT}/controller_server"],
              f"/{ROBOT}/sim/truth": [f"/{ROBOT}/isaac_robot_bridge"], "/clock": [f"/{ROBOT}/isaac_robot_bridge"]}


def first_move(lines) -> dict:
    """관제 기록에서 pode1의 첫 이동: 보낸 시각, 목표, 결과. 아직 안 끝났으면 result가 없다.
    이동을 이어 붙이려고 관제가 덮어쓴 goal의 끝(SUPERSEDED)은 이동의 끝으로 치지 않는다."""
    move, goals = {}, {}
    for line in lines:
        try:
            e = json.loads(line)
        except json.JSONDecodeError:  # 쓰는 중인 마지막 줄
            continue
        if e.get("out") in ("MoveOrderCmd", "MoveCmd") and e["robot"] == ROBOT:
            end = e["base"][-1] if e["out"] == "MoveOrderCmd" else e
            goals[e["goal_id"]] = (end["x"], end["y"], end["yaw"])
            move.setdefault("sent_t", e["t"])
            move.setdefault("stops", []).append(end.get("end_node") or end.get("target_id"))
        elif e.get("in") == "on_move_result" and e["args"][0] == ROBOT and e["args"][3] != "SUPERSEDED":
            _, goal_id, success, reason, _ = e["args"]
            return {**move, "done_t": e["t"], "success": success, "reason": reason, "goal": goals.get(goal_id)}
        elif e.get("in") == "on_goal_rejected" and e["args"][0] == ROBOT:
            return {**move, "done_t": e["t"], "success": False, "reason": "REJECTED", "goal": goals.get(e["args"][1])}
    return move


def _segment_distance(p, a, b) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    k = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - k * dx, p[1] - a[1] - k * dy)


def gap(one, two) -> float:
    """볼록 다각형 둘 사이 거리. 닿거나 겹치면 0."""
    def edges(shape):
        return list(zip(shape, [*shape[1:], shape[0]], strict=True))

    def apart(a, b):
        nx, ny = a[1] - b[1], b[0] - a[0]
        s, t = ([x * nx + y * ny for x, y in shape] for shape in (one, two))
        return max(s) < min(t) or max(t) < min(s)

    if not any(apart(*edge) for edge in edges(one) + edges(two)):
        return 0.0
    return min(_segment_distance(p, *edge) for a, b in ((one, two), (two, one)) for p in a for edge in edges(b))


def body(footprint, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in footprint]


def footprint() -> list:
    """Nav2 local costmap이 쓰는 몸 모양(바퀴 포함 폭 0.112 m)."""
    import yaml

    text = (arena_map.REPO / "pode/pode_nav_config/params/nav2_params.yaml").read_text(encoding="utf-8")
    return yaml.safe_load(yaml.safe_load(text)["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])


def at(truth, t):
    """시각 t의 앞뒤 줄. 어느 한쪽이 없으면 빈 목록."""
    before, after = [r for r in truth if r[0] <= t], [r for r in truth if r[0] >= t]
    return [before[-1], after[0]] if before and after else []


def driven(rows, x, y) -> float:
    return sum(math.dist((a[x], a[y]), (b[x], b[y])) for a, b in zip(rows, rows[1:], strict=False))


def exits_before(exits, end_wall):
    """이동이 끝나기 전에 끝난 노드. 할 일을 마친 wait_ready(코드 0)는 뺀다."""
    return [e for e in exits if e["wall"] <= end_wall and not (e["name"].startswith("wait_ready") and e["code"] == 0)]


def judge(move: dict, truth: list[tuple], real_time: float, shape, boxes: dict,
          topics: list[dict], exits: list[dict], end_wall: float | None) -> dict:
    """truth는 (t, x, y, yaw, odom_x, odom_y) 줄들. 닿음은 판 시작부터 이동이 끝난 때(그 바로 뒤 줄까지) 본다.
    end_wall은 이동이 끝난 것을 본 실제 시각(move_end 파일), exits의 wall과 같은 시계다."""
    out = {**move, "real_time_factor": real_time}
    sent, done = move.get("sent_t"), move.get("done_t")
    first, last = (at(truth, t) if t is not None else [] for t in (sent, done))
    rows = [r for r in truth if not last or r[0] <= last[1][0]]
    if rows:
        near = [(gap(body(shape, r[1:4]), [(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]), name, r[0])
                for r in rows for name, b in boxes.items()
                # 0.3 m 넘게 떨어진 상자는 건너뛴다(몸은 가운데에서 0.09 m 안)
                if b[0] - 0.3 < r[1] < b[2] + 0.3 and b[1] - 0.3 < r[2] < b[3] + 0.3]
        out["min_gap_m"], out["min_gap_to"], out["min_gap_t"] = min(near, default=(math.inf, "", 0.0))
    if sent is not None and rows:
        # 이동을 낸 때부터 첫 줄까지도 빈 곳이다
        times = [min(sent, rows[0][0]), *(r[0] for r in rows)]
        out["truth_hole_s"] = max(b - a for a, b in zip(times, times[1:], strict=False))
    if first and last:
        out["start"], out["end"] = first[0][1:4], last[0][1:4]
        out["sim_s"] = done - sent
        on_way = [r for r in rows if r[0] >= first[0][0]]
        out["driven_m"], out["wheels_driven_m"] = driven(on_way, 1, 2), driven(on_way, 4, 5)
        if move["goal"]:
            out["start_goal_m"] = math.dist(first[0][1:3], move["goal"][:2])
            out["goal_error_m"] = max(math.dist(r[1:3], move["goal"][:2]) for r in last)  # 앞뒤 줄 중 나쁜 쪽
            turn = last[0][3] - move["goal"][2]
            out["goal_error_yaw_deg"] = math.degrees(math.atan2(math.sin(turn), math.cos(turn)))
        during = [s for s in topics if sent <= s["t"] <= done]
        seen = [sent, *(s["t"] for s in during), done]
        out["watch_hole_s"] = max(b - a for a, b in zip(seen, seen[1:], strict=False))
        out["other_publishers"] = next(({"t": s["t"], **s["topics"]} for s in during if s["topics"] != PUBLISHERS), None)
    if end_wall is not None:
        out["died_during"] = exits_before(exits, end_wall)
        out["died_after"] = [e for e in exits if e["wall"] > end_wall and e["code"] != 0]  # 기준 없이 적기만 한다
    out["checks"] = {
        "result": out.get("success") is True,
        "time": out.get("sim_s", math.inf) <= TIME_LIMIT,
        "goal": out.get("goal_error_m", math.inf) <= GOAL_ERROR,
        "really moved": out.get("start_goal_m", 0.0) > GOAL_ERROR
        and min(out["driven_m"], out["wheels_driven_m"]) >= out["start_goal_m"] / 2,
        "only our publishers": out.get("watch_hole_s", math.inf) <= WATCH_HOLE and out["other_publishers"] is None,
        # wait_ready의 끝이 적혀 있어야 끝난 노드를 적는 장치가 돈 것이다
        "no node died": any(e["name"].startswith("wait_ready") for e in exits) and out.get("died_during") == [],
        "no contact": out.get("min_gap_m", 0.0) > MIN_GAP,
        "real time": real_time >= REAL_TIME,
        "truth is whole": bool(last) and out.get("truth_hole_s", math.inf) <= TRUTH_HOLE,
    }
    out["verdict"] = "PASS" if all(out["checks"].values()) else "FAIL"
    return out


def wait(record: Path, seconds: float) -> None:
    """첫 이동이 끝나거나, 보낸 지 TIME_LIMIT + 5 s가 지나거나, seconds(실제 s)가 지나면 move_end에 실제 시각을 적고 돌아온다."""
    end, sent = time.monotonic() + seconds, None
    while time.monotonic() < min(end, sent + TIME_LIMIT + 5 if sent else math.inf):
        if record.exists():
            move = first_move(record.read_text(encoding="utf-8").splitlines())
            if "done_t" in move:
                break
            if sent is None and "sent_t" in move:
                sent = time.monotonic()
        time.sleep(0.5)
    (record.parent / "move_end").write_text(repr(time.time()))


def read_lines(path: Path) -> list[dict]:
    out = []
    for line in path.read_text(encoding="utf-8").splitlines() if path.exists() else []:
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:  # 쓰는 중이던 마지막 줄
            pass
    return out


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path, nargs="?")
    p.add_argument("--wait", type=Path)
    p.add_argument("--seconds", type=float, default=240.0)
    a = p.parse_args()
    if a.wait:
        wait(a.wait, a.seconds)
        return 0
    record, bridge = a.folder / "fleet_record.jsonl", a.folder / "bridge.json"
    lines = record.read_text(encoding="utf-8").splitlines() if record.exists() else []
    real_time = json.loads(bridge.read_text())["real_time_factor"] if bridge.exists() else 0.0
    truth, mark = [], a.folder / "move_end"
    if (a.folder / "truth.csv").exists():
        with (a.folder / "truth.csv").open(newline="") as f:
            truth = [tuple(float(r[k]) for k in ("t", "x", "y", "yaw", "odom_x", "odom_y")) for r in csv.DictReader(f)]
    result = judge(first_move(lines), truth, real_time, footprint(), arena_map.boxes(LAYOUT),
                   read_lines(a.folder / "topics.jsonl"), read_lines(a.folder / "exits.jsonl"),
                   float(mark.read_text()) if mark.exists() else None)
    (a.folder / "fleet.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(json.dumps(result, indent=1))
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
