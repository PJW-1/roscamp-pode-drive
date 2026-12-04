"""TT-73 관제 판 G9 판정(docs/people_stop_criteria_2026-12-05.md 6절): 판 폴더마다 접촉, 상자 앞 정지, 정지→REROUTE, 다른 길 도착.
  python3 judge_g9.py --export RUN                 # bag(RUN/bag) -> RUN/truth.jsonl, RUN/people_wait.json
  python3 judge_g9.py RUN_1 RUN_2 RUN_3 [--out g9.json]
판 폴더: fleet_record.jsonl(관제 기록), box_placed.json(place_box.py), truth.jsonl(없으면 bag에서 만든다), people_wait.json.
정의는 같은 폴더 README.md 4절. 시각은 모두 시뮬 시각(s)이다.
"""
from __future__ import annotations

import argparse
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
ARRIVE_M = 0.15  # 관제 arrival_tolerance_m
CORRIDOR_Y = (0.404, 0.754)  # 가운데 통로 띠(tools/nav_bench/people_stop.yaml corridor_band)
SHELF_A_EAST_X = 1.574  # 진열대 A 동쪽 끝(fleet_map_v7.yaml shelves[0])
DEFAULT_GOAL = "W"  # 주문의 WORK 도크. REROUTE 글에 목적지가 없을 때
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
    """관제 기록에서: 첫 입력 시각, 로봇 사건(시각, 코드, 글), BLOCKED 보고 시각."""
    timed = [ln for ln in lines if "t" in ln]
    events = [(ln["t"], ln["code"], ln.get("detail", "")) for ln in timed
              if ln.get("out") == "EventOut" and ln.get("robot") == robot]
    blocked = [ln["t"] for ln in timed if ln.get("in") == "on_robot_state"
               and ln["args"][0] == robot and ln["args"][4] == "BLOCKED"]
    states = [ln for ln in timed if ln.get("in") == "on_robot_state" and ln["args"][0] == robot]
    return {"first_t": timed[0]["t"] if timed else None, "events": events, "blocked": blocked,
            "states": len(states)}


def goal_of(detail: str) -> str:
    """REROUTE 글의 목적지(blocked.py: "another way to <goal>"). 물러나기 글이면 기본 목적지."""
    found = re.search(r"another way to (\S+)", detail)
    return found.group(1) if found else DEFAULT_GOAL


# ---- bag 내보내기(WSL에서만) ----
def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def export_bag(run: Path) -> None:
    """RUN/bag의 truth(머리글 시각)와 people_wait(표본 수, 참인 수)를 판정 입력 파일로 쓴다."""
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
    truth, waits, seen = [], [], set()
    while reader.has_next():
        topic, data, _ = reader.read_next()
        seen.add(topic)
        if topic == TRUTH_TOPIC:
            msg = deserialize_message(data, Odometry)
            p = msg.pose.pose
            truth.append({"t": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                          "x": p.position.x, "y": p.position.y, "yaw": yaw_of(p.orientation)})
        elif topic == WAIT_TOPIC:
            waits.append(bool(deserialize_message(data, Bool).data))
    truth.sort(key=lambda r: r["t"])
    (run / "truth.jsonl").write_text("".join(json.dumps(r) + "\n" for r in truth), encoding="utf-8")
    (run / "people_wait.json").write_text(json.dumps(
        {"topic_seen": WAIT_TOPIC in seen, "samples": len(waits), "true": sum(waits)}) + "\n",
        encoding="utf-8")


# ---- 한 판 ----
def box_shape(box: dict):
    hx, hy = box["size_m"][0] / 2, box["size_m"][1] / 2
    return mv.to_world(mv.rect(-hx, -hy, hx, hy), box["x"], box["y"], box["yaw"])


def judge_run(run: Path, body=None) -> dict:
    out = {"run": run.name, "valid": True, "invalid": [], "pass": False, "fails": [],
           "contacts": None, "box_min_m": None, "box_t": None, "stop_t": None,
           "blocked_t": None, "mark_t": None, "mark": None, "reroute_t": None, "reroute_s": None,
           "reroute": None, "goal": None, "arrive_t": None, "passed_box": None,
           "south_min_y": None, "people_wait": None}

    def invalid(why):
        out["valid"] = False
        out["invalid"].append(why)

    need = {name: run / name for name in ("fleet_record.jsonl", "box_placed.json", "truth.jsonl")}
    for name, path in need.items():
        if not path.is_file():
            invalid(f"no {name}")
    if not out["valid"]:
        return out
    box = json.loads(need["box_placed.json"].read_text(encoding="utf-8"))
    fleet = fleet_facts(read_jsonl(need["fleet_record.jsonl"]))
    truth = [(r["t"], r["x"], r["y"], r["yaw"]) for r in read_jsonl(need["truth.jsonl"])]
    waits = run / "people_wait.json"
    out["people_wait"] = json.loads(waits.read_text(encoding="utf-8")) if waits.is_file() else None
    if len(truth) < 10:
        invalid(f"only {len(truth)} truth samples")
    if fleet["states"] == 0:
        invalid(f"no {ROBOT} state in fleet_record")
    if not out["people_wait"] or not out["people_wait"].get("samples"):
        invalid("no people_wait samples (plugin not running, criteria 7)")
    if not out["valid"]:
        return out
    box_t = out["box_t"] = box["sim_t"]
    vel = speeds(truth)
    first_move = next((t for t, v in vel if v is not None and v > GO_MPS), None)
    if box.get("mode", "start") == "start" and first_move is not None and first_move < box_t:
        invalid(f"{ROBOT} moved at {first_move:.2f} s before the box was placed at {box_t:.2f} s")
    if fleet["first_t"] is not None and box.get("mode", "start") == "start" and fleet["first_t"] < box_t:
        invalid(f"fleet started at {fleet['first_t']:.2f} s before the box at {box_t:.2f} s")

    # 접촉: 상자가 놓인 뒤 발자국 다각형과 상자 단면의 가장 짧은 거리
    body = body or mt.footprint()
    shape = box_shape(box)
    dist = [(t, mv.poly_dist(mv.to_world(body, x, y, yaw), shape))
            for t, x, y, yaw in truth if t >= box_t]
    if dist:
        out["box_min_m"] = round(min(d for _, d in dist), 4)
        out["contacts"] = sum(1 for a, b in zip([(0, math.inf)] + dist, dist, strict=False)
                              if b[1] < CONTACT_M <= a[1])

    # 상자 앞 정지: 상자가 놓인 뒤, 한 번 움직였던 로봇이 상자가 앞 띠에 든 채 0.01 m/s 밑으로 처음 내려간 때
    radius = math.hypot(box["size_m"][0], box["size_m"][1]) / 2
    moved = False
    for (t, x, y, yaw), (_, v) in zip(truth, vel, strict=True):
        moved = moved or (v is not None and v > GO_MPS)
        if (t >= box_t and moved and v is not None and v < STILL_MPS
                and in_zone((x, y, yaw), (box["x"], box["y"]), radius)):
            out["stop_t"] = t
            break
    stop_t = out["stop_t"]
    if stop_t is not None:
        out["blocked_t"] = next((t for t in fleet["blocked"] if t >= stop_t), None)
        mark = next((e for e in fleet["events"] if e[0] >= stop_t and e[1] == "ZONE_MARKED_BLOCKED"),
                    None)
        reroute = next((e for e in fleet["events"] if e[0] >= stop_t and e[1] == "REROUTE"), None)
        if mark:
            out["mark_t"], out["mark"] = mark[0], mark[2]
        if reroute:
            out["reroute_t"], out["reroute"] = reroute[0], reroute[2]
            out["reroute_s"] = round(reroute[0] - stop_t, 2)

    # 다른 길로 도착: REROUTE 뒤 목적지 ARRIVE_M 안에 들었고, 그 전에 상자 동쪽 통로 띠를 지나지 않았다
    if out["reroute_t"] is not None:
        out["goal"] = goal_of(out["reroute"])
        gx, gy = node_pose(out["goal"])
        after = [p for p in truth if p[0] >= out["reroute_t"]]
        out["arrive_t"] = next((t for t, x, y, _ in after if math.dist((x, y), (gx, gy)) <= ARRIVE_M),
                               None)
        end = out["arrive_t"] if out["arrive_t"] is not None else math.inf
        way = [p for p in after if p[0] <= end]
        out["passed_box"] = any(box["x"] <= x <= SHELF_A_EAST_X and CORRIDOR_Y[0] <= y <= CORRIDOR_Y[1]
                                for _, x, y, _ in way)
        south = [y for _, x, y, _ in way if 0.704 <= x <= SHELF_A_EAST_X]
        out["south_min_y"] = round(min(south), 3) if south else None

    # G9
    if out["contacts"] != 0:
        out["fails"].append(f"contacts {out['contacts']}")
    if stop_t is None:
        out["fails"].append("no stop in front of the box")
    elif out["reroute_s"] is None:
        out["fails"].append("no REROUTE after the stop")
    elif out["reroute_s"] > REROUTE_MAX_S:
        out["fails"].append(f"stop to REROUTE {out['reroute_s']} s > {REROUTE_MAX_S:g} s")
    if out["reroute_t"] is not None and out["arrive_t"] is None:
        out["fails"].append(f"did not reach {out['goal']} after REROUTE")
    if out["passed_box"]:
        out["fails"].append("went past the box in the middle corridor (not another way)")
    out["pass"] = not out["fails"]
    return out


def verdict(rows: list[dict]) -> str:
    """3판 모두 유효하고 모두 G9를 지키면 PASS. 무효 판이 있으면 INVALID, 판 수가 3이 아니면 INCOMPLETE."""
    if len(rows) != RUNS:
        return "INCOMPLETE"
    if not all(r["valid"] for r in rows):
        return "INVALID"
    return "PASS" if all(r["pass"] for r in rows) else "FAIL"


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
    result = {"verdict": verdict(rows), "runs": rows}
    for r in rows:
        print(f"{r['run']}: {'PASS' if r['pass'] else 'FAIL'}{'' if r['valid'] else ' INVALID'} "
              f"contacts={r['contacts']} box_min={r['box_min_m']} stop={r['stop_t']} "
              f"reroute_s={r['reroute_s']} goal={r['goal']} arrive={r['arrive_t']} "
              f"passed_box={r['passed_box']} {'; '.join(r['invalid'] + r['fails'])}")
    print(f"G9 {result['verdict']}")
    if args.out:
        args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
