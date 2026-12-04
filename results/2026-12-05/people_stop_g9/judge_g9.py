"""TT-73 관제 판 G9 판정(docs/people_stop_criteria_2026-12-05.md 6절): 판 폴더마다 접촉, 상자 앞 정지, 정지→REROUTE, 다른 길 도착.
  python3 judge_g9.py --export RUN                 # bag(RUN/bag) -> RUN/truth.jsonl, RUN/people_wait.jsonl
  python3 judge_g9.py RUN_1 RUN_2 RUN_3 [--out g9.json]
판 폴더: fleet_record.jsonl(관제 기록), box_placed.json(place_box.py), truth.jsonl(없으면 bag에서 만든다), people_wait.jsonl.
정의는 같은 폴더 README.md 5절. 시각은 모두 시뮬 시각(s)이다.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
from people_report import GO_MPS, STILL_MPS, in_zone, speeds  # noqa: E402

MAP = ROOT / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_map_v7.yaml"
ROBOT = "pode1"
CONTACT_M = 0.005  # 기준 문서 collision_m: 이 밑이면 접촉
REROUTE_MAX_S = 20.0  # G9
STOP_HOLD_S = 1.0  # 정지: 0.01 m/s 밑이 이만큼 이상 이어진다
ARRIVE_M = 0.15  # 관제 arrival_tolerance_m
CORRIDOR_Y = (0.404, 0.754)  # 가운데 통로 띠(tools/nav_bench/people_stop.yaml corridor_band)
SHELF_A_EAST_X = 1.574  # 진열대 A 동쪽 끝(fleet_map_v7.yaml shelves[0])
ORDER_GOAL = "W"  # 시나리오 주문을 받는 WORK 도크. 도착은 이 노드로 본다
MAX_GAP_S = 0.1  # truth 공백 상한(창 양 끝 포함). speeds()의 0.2 s 창보다 짧게
MATCH_NS = 200_000_000  # people_wait 표본과 truth의 bag 기록 시각 차 상한(0.2 s)
WAIT_PER_S = 2.0  # people_wait 표본 하한: 판 구간 s당(5 Hz의 40 %, 기준 5절 손 확인 ①)
TRUTH_TOPIC = f"/{ROBOT}/sim/truth"
WAIT_TOPIC = f"/{ROBOT}/people_wait"
RUNS = 3


# ---- 읽기 ----
def read_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def node_pose(name: str, path=MAP) -> tuple[float, float]:
    node = yaml.safe_load(Path(path).read_text(encoding="utf-8"))["nodes"][name]
    return node["x"], node["y"]


def fleet_facts(lines: list[dict], robot=ROBOT) -> dict:
    """관제 기록에서: 첫 · 마지막 입력 시각, 로봇 사건(시각, 코드, 글), BLOCKED 보고 시각."""
    timed = [ln for ln in lines if "t" in ln]
    events = [(ln["t"], ln["code"], ln.get("detail", "")) for ln in timed
              if ln.get("out") == "EventOut" and ln.get("robot") == robot]
    blocked = [ln["t"] for ln in timed if ln.get("in") == "on_robot_state"
               and ln["args"][0] == robot and ln["args"][4] == "BLOCKED"]
    states = [ln for ln in timed if ln.get("in") == "on_robot_state" and ln["args"][0] == robot]
    return {"first_t": timed[0]["t"] if timed else None, "last_t": timed[-1]["t"] if timed else None,
            "events": events, "blocked": blocked, "states": len(states)}


def goal_of(detail: str) -> str:
    """REROUTE 글의 목적지(blocked.py: "another way to <goal>"). 물러나기 글이면 주문 목적지."""
    found = re.search(r"another way to (\S+)", detail)
    return found.group(1) if found else ORDER_GOAL


# ---- bag 내보내기(WSL에서만) ----
def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def to_sim(bag_ns: int, pairs: list[tuple[int, float]]) -> float | None:
    """bag 기록 시각(벽시계 ns)을 시뮬 시각으로: 기록 시각이 가장 가까운 truth가 MATCH_NS 안이면 그 머리글 시각,
    아니면 None(그 표본은 세지 않는다). 외삽하지 않는다."""
    if not pairs:
        return None
    k = bisect.bisect_left(pairs, (bag_ns, -math.inf))
    near = min(pairs[max(0, k - 1):k + 1], key=lambda p: abs(p[0] - bag_ns))
    return near[1] if abs(near[0] - bag_ns) <= MATCH_NS else None


def export_bag(run: Path) -> None:
    """RUN/bag의 truth(머리글 시각)와 people_wait(header가 없어 truth로 맞춘 시뮬 시각, 값)를 판정 입력 파일로 쓴다."""
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import Bool
    bag = run / "bag"
    info = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))
    storage = info["rosbag2_bagfile_information"]["storage_identifier"]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    truth, pairs, waits = [], [], []
    while reader.has_next():
        topic, data, bag_ns = reader.read_next()
        if topic == TRUTH_TOPIC:
            msg = deserialize_message(data, Odometry)
            p = msg.pose.pose
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            truth.append({"t": t, "x": p.position.x, "y": p.position.y, "yaw": yaw_of(p.orientation)})
            pairs.append((bag_ns, t))
        elif topic == WAIT_TOPIC:
            waits.append((bag_ns, bool(deserialize_message(data, Bool).data)))
    truth.sort(key=lambda r: r["t"])
    pairs.sort()
    rows = [{"t": to_sim(ns, pairs), "v": v} for ns, v in waits]
    (run / "truth.jsonl").write_text("".join(json.dumps(r) + "\n" for r in truth), encoding="utf-8")
    (run / "people_wait.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows),
                                           encoding="utf-8")


# ---- 한 판 ----
def box_shape(box: dict):
    hx, hy = box["size_m"][0] / 2, box["size_m"][1] / 2
    return mv.to_world(mv.rect(-hx, -hy, hx, hy), box["x"], box["y"], box["yaw"])


def first_stop(truth, vel, box, box_t):
    """상자가 앞 띠에 든 채 속도가 STILL_MPS 밑으로 STOP_HOLD_S 이상 이어진 첫 구간의 시작(한 번 움직인 뒤)."""
    radius = math.hypot(box["size_m"][0], box["size_m"][1]) / 2
    moved, start = False, None
    for (t, x, y, yaw), (_, v) in zip(truth, vel, strict=True):
        moved = moved or (v is not None and v > GO_MPS)
        still = (t >= box_t and moved and v is not None and v < STILL_MPS
                 and in_zone((x, y, yaw), (box["x"], box["y"]), radius))
        if not still:
            start = None
            continue
        start = start or (t, x, y)
        if t - start[0] >= STOP_HOLD_S:
            return start
    return None


def crossed_box_x(way, box_x: float, y_min: float) -> bool:
    """이어진 두 표본을 잇는 구간이 상자 x를 지나고, 그 x에서 선형 보간한 y가 y_min 이상이면 참."""
    for a, b in zip(way, way[1:]):
        if a[1] == b[1] or (a[1] - box_x) * (b[1] - box_x) > 0:
            continue
        if a[2] + (box_x - a[1]) / (b[1] - a[1]) * (b[2] - a[2]) >= y_min:
            return True
    return False


def coverage_gap(times, t0: float, t1: float) -> tuple[float, str]:
    """[t0, t1] 안 표본 시각으로 본 가장 긴 공백과 그 자리(start, inside, end). 창 양 끝까지의 공백도 센다."""
    inside = [t for t in times if t0 <= t <= t1]
    if not inside:
        return t1 - t0, "inside"
    gaps = [(inside[0] - t0, "start"), (t1 - inside[-1], "end")]
    gaps += [(b - a, "inside") for a, b in zip(inside, inside[1:])]
    return max(gaps)


def judge_run(run: Path, body=None) -> dict:
    out = {"run": run.name, "path": str(run.resolve()), "mode": None, "valid": True, "invalid": [],
           "pass": False, "fails": [], "contacts": None, "box_min_m": None, "box_t": None,
           "contact_from_t": None, "robot_box_m_after": None, "stop_t": None, "blocked_t": None,
           "mark_t": None, "mark": None, "reroute_t": None, "reroute_s": None, "reroute": None,
           "goal": ORDER_GOAL, "reroute_goal": None, "goal_is_order_goal": None, "arrive_t": None, "passed_before": None,
           "passed_box": None, "south_min_y": None, "people_wait": None}

    def invalid(why):
        out["valid"] = False
        out["invalid"].append(why)

    need = {name: run / name for name in
            ("fleet_record.jsonl", "box_placed.json", "truth.jsonl", "people_wait.jsonl")}
    for name, path in need.items():
        if not path.is_file():
            invalid(f"no {name}")
    if not out["valid"]:
        return out
    box = json.loads(need["box_placed.json"].read_text(encoding="utf-8"))
    out["mode"] = box.get("mode", "start")
    out["robot_box_m_after"] = box.get("robot_box_m_after")
    fleet = fleet_facts(read_jsonl(need["fleet_record.jsonl"]))
    truth = sorted((r["t"], r["x"], r["y"], r["yaw"]) for r in read_jsonl(need["truth.jsonl"]))
    waits = read_jsonl(need["people_wait.jsonl"])
    box_t = out["box_t"] = box["sim_t"]
    # 접촉 창은 생성 호출 직전 시각부터(그 사이에 놓였을 수 있다)
    early = out["contact_from_t"] = box.get("sim_t_call", box_t)
    if fleet["states"] == 0:
        invalid(f"no {ROBOT} state in fleet_record")
    if len(truth) < 2:
        invalid(f"only {len(truth)} truth samples")
    if not out["valid"]:
        return out
    vel = speeds(truth)

    first_move = next((t for t, v in vel if v is not None and v > GO_MPS), None)
    if out["mode"] == "start" and first_move is not None and first_move < box_t:
        invalid(f"{ROBOT} moved at {first_move:.2f} s before the box was placed at {box_t:.2f} s")
    if fleet["first_t"] is not None and out["mode"] == "start" and fleet["first_t"] < box_t:
        invalid(f"fleet started at {fleet['first_t']:.2f} s before the box at {box_t:.2f} s")

    # 접촉: 발자국 다각형과 상자 단면의 가장 짧은 거리
    body = body or mt.footprint()
    shape = box_shape(box)
    dist = [(t, mv.poly_dist(mv.to_world(body, x, y, yaw), shape))
            for t, x, y, yaw in truth if t >= early]
    if dist:
        out["box_min_m"] = round(min(d for _, d in dist), 4)
        out["contacts"] = sum(1 for a, b in zip([(0, math.inf)] + dist, dist, strict=False)
                              if b[1] < CONTACT_M <= a[1])

    # 상자 앞 정지와 그 뒤 첫 REROUTE
    stop = first_stop(truth, vel, box, box_t)
    reroute_raw = None
    if stop is not None:
        stop_t = out["stop_t"] = stop[0]
        out["blocked_t"] = next((t for t in fleet["blocked"] if t >= stop_t), None)
        mark = next((e for e in fleet["events"] if e[0] >= stop_t and e[1] == "ZONE_MARKED_BLOCKED"),
                    None)
        reroute = next((e for e in fleet["events"]
                        if e[0] >= stop_t and e[1] == "REROUTE"), None)
        if mark:
            out["mark_t"], out["mark"] = mark[0], mark[2]
        if reroute:
            out["reroute_t"], out["reroute"] = reroute[0], reroute[2]
            reroute_raw = reroute[0] - stop_t
            out["reroute_s"] = round(reroute_raw, 2)

    # 다른 길: REROUTE 전에 상자 동쪽 통로에 든 적이 없고, REROUTE 뒤 통로 쪽(y ≥ 0.404)에서 상자 x를 지나지 않고 도착
    until = out["reroute_t"] if out["reroute_t"] is not None else math.inf
    out["passed_before"] = any(box["x"] < x <= SHELF_A_EAST_X and CORRIDOR_Y[0] <= y <= CORRIDOR_Y[1]
                               for t, x, y, _ in truth if early <= t < until)
    if out["reroute_t"] is not None:
        out["reroute_goal"] = goal_of(out["reroute"])
        out["goal_is_order_goal"] = out["reroute_goal"] == ORDER_GOAL
        gx, gy = node_pose(ORDER_GOAL)
        after = [p for p in truth if p[0] >= out["reroute_t"]]
        out["arrive_t"] = next((t for t, x, y, _ in after if math.dist((x, y), (gx, gy)) <= ARRIVE_M),
                               None)
        stop_at = out["arrive_t"] if out["arrive_t"] is not None else math.inf
        # REROUTE를 걸친 구간도 보도록 그 직전 표본부터 잇는다
        before = [p for p in truth if early <= p[0] < out["reroute_t"]][-1:]
        way = before + [p for p in after if p[0] <= stop_at]
        out["passed_box"] = crossed_box_x(way, box["x"], CORRIDOR_Y[0])
        south = [y for _, x, y, _ in way if 0.704 <= x <= SHELF_A_EAST_X]
        out["south_min_y"] = round(min(south), 3) if south else None

    # 기록이 판 구간을 덮는가: 창 [상자 호출 직전, max(관제 기록 끝, 도착)], 양 끝과 사이 공백 MAX_GAP_S 이하
    end = max(t for t in (fleet["last_t"], out["arrive_t"], early) if t is not None)
    gap, where = coverage_gap([p[0] for p in truth], early, end)
    if gap > MAX_GAP_S:
        invalid(f"truth gap {gap:.3f} s at the {where} of [{early:.2f}, {end:.2f}] > {MAX_GAP_S:g} s")
    in_window = [w for w in waits if w["t"] is not None and early <= w["t"] <= end]
    out["people_wait"] = {"samples": len(in_window), "true": sum(1 for w in in_window if w["v"])}
    if len(in_window) < WAIT_PER_S * (end - early):
        invalid(f"people_wait {len(in_window)} samples < {WAIT_PER_S:g}/s x {end - early:.1f} s")

    # G9
    if out["contacts"] != 0:
        out["fails"].append(f"contacts {out['contacts']}")
    if stop is None:
        out["fails"].append("no stop in front of the box")
    elif reroute_raw is None:
        out["fails"].append("no REROUTE after the stop")
    elif reroute_raw > REROUTE_MAX_S:
        out["fails"].append(f"stop to REROUTE {reroute_raw:.3f} s > {REROUTE_MAX_S:g} s")
    if out["passed_before"]:
        out["fails"].append("went past the box in the middle corridor before REROUTE")
    if out["reroute_t"] is not None and out["arrive_t"] is None:
        out["fails"].append(f"did not reach {ORDER_GOAL} after REROUTE")
    if out["passed_box"]:
        out["fails"].append("crossed the box x on the corridor side after REROUTE (not another way)")
    out["pass"] = not out["fails"]
    return out


def verdict(rows: list[dict]) -> str:
    """서로 다른 판 폴더 3개가 아니면 INCOMPLETE. entry 판만이면 REFERENCE(합격 · 불합격 없음),
    start와 entry가 섞이면 ValueError. 유효 판에 실패가 있으면 FAIL, 실패 없이 무효가 있으면 INVALID, 다 지키면 PASS."""
    modes = {r["mode"] for r in rows if r["mode"] is not None}
    if len(modes) > 1:
        raise ValueError(f"start and entry runs are mixed: {sorted(modes)}")
    if len({r["path"] for r in rows}) != RUNS or len(rows) != RUNS:
        return "INCOMPLETE"
    if modes == {"entry"}:
        return "REFERENCE"
    if any(r["valid"] and not r["pass"] for r in rows):
        return "FAIL"
    if not all(r["valid"] for r in rows):
        return "INVALID"
    return "PASS"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", nargs="*", type=Path)
    parser.add_argument("--export", type=Path, help="RUN/bag을 판정 입력 파일로 내보내고 끝낸다")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    if args.export:
        export_bag(args.export)
        return 0
    rows = []
    for run in args.runs:
        if not (run / "truth.jsonl").is_file() and (run / "bag" / "metadata.yaml").is_file():
            export_bag(run)
        rows.append(judge_run(run))
    try:
        result = {"verdict": verdict(rows), "runs": rows}
    except ValueError as error:
        print(f"error: {error}")
        return 2
    for r in rows:
        print(f"{r['run']}: {'PASS' if r['pass'] else 'FAIL'}{'' if r['valid'] else ' INVALID'} "
              f"mode={r['mode']} contacts={r['contacts']} box_min={r['box_min_m']} "
              f"robot_box_after={r['robot_box_m_after']} stop={r['stop_t']} "
              f"reroute_s={r['reroute_s']} reroute_goal={r['reroute_goal']} same_as_order={r['goal_is_order_goal']} "
              f"arrive={r['arrive_t']} passed_before={r['passed_before']} passed_box={r['passed_box']} "
              f"{'; '.join(r['invalid'] + r['fails'])}")
    print(f"G9 {result['verdict']}")
    if args.out:
        args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
