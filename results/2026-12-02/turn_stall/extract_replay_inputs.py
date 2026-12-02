#!/usr/bin/env python3
"""실기 bag을 pode_fsm 정체 감시 재생 입력(로봇 · 판마다 json.gz 하나)으로 뽑는다.

사용(source 없이):
  PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:$WS/install/fleet_interfaces/lib/python3.12/site-packages \
  LD_LIBRARY_PATH=/opt/ros/jazzy/lib:$WS/install/fleet_interfaces/lib \
  python3 extract_replay_inputs.py [출력 폴더] [판 이름 ...]
bag과 자료 폴더는 읽기만 한다. zstd bag은 출력 폴더 아래 _tmp에 풀었다가 지운다.
"""
import bisect
import datetime as dt
import gzip
import json
import math
import os
import re
import shutil
import subprocess
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HOME = "/home/ane/ros2camp"
REPO = f"{HOME}/podedrive_ws/src/roscamp-pode-drive"  # 11-23 bag은 저장소 사본뿐
REAL = f"{HOME}/real_data"
D1202 = f"{HOME}/podedrive_ws/mppi_pi4_2026-12-02"
OUT = "/home/ane/gg_build/fsm-turn/replay_inputs"
DT = 0.05  # pode_fsm control_rate_hz 20
KST = dt.timezone(dt.timedelta(hours=9))

# ---- 11-24 4단계: navigate_to_pose 직접(관제 없음), 목표는 측정 기록 ----
M1124 = "results/2026-11-24/measure_2026-11-24.md"
T1124 = {"Q2": (1.66, 0.15, 0.0), "O_X": (0.71, 0.868, 180.0), "O_IN": (0.49, 0.625, 110.0)}

# ---- 판 목록 (같은 bag이 여러 곳에 있으면 원본 하나) ----
RUNS = [
    dict(date="2026-11-23", run="1123_ds_off2", robot="pode1",
         bag=f"{REPO}/results/2026-11-23/robot/1123_ds_off2/pode1/bag", zst=True,
         legs=("fleet", f"{REPO}/results/2026-11-23/runs/1123_ds_off2.jsonl"),
         notes="두 로봇 판(pode1, pode2)인데 bag은 pode1만 있다. 원본 bag은 PC에 없고 저장소 zstd 사본뿐이다."),
    dict(date="2026-11-24", run="1124_step2_stand", robot="pode2",
         bag=f"{REAL}/2026-11-24/pode2/1124_step2_stand_pode2", legs=("none", None),
         notes="2~3단계(라이다 · 명령 계단 cmd_step_probe, 경기장 밖). state 토픽이 없고 주행 목표도 없다. "
               "measure_2026-11-24.md: 전원이 끊겨 mcap이 마무리되지 않아 reindex한 bag. "
               "AMCL이 없어 map→odom tf가 없으므로 pose는 비어 있다(odom→base_footprint와 speed는 있음)."),
    dict(date="2026-11-24", run="1124_amcl_base", robot="pode2",
         bag=f"{REAL}/2026-11-24/pode2/1124_amcl_base_pode2", legs=("plans_1124", None),
         notes="4단계 AMCL 기준값. 목표는 PC CLI navigate_to_pose로 직접 보냈다(관제 · pode_fsm move_to 없음). "
               "pode_fsm은 떠 있어 state는 나오지만 주행을 맡지 않았다. 21:37:23~21:43:40은 initialpose를 잘못 준 구간."),
    dict(date="2026-11-26", run="1126_express", robot="pode2",
         bag=f"{REAL}/2026-11-26/bags/1126_real", window_from=f"{REAL}/2026-11-26/fleet_express.jsonl",
         legs=("fleet", f"{REAL}/2026-11-26/fleet_express.jsonl"),
         notes="급행 판(pode2 혼자). bag 1126_real은 하루 전체(4606 s) 녹화라 관제 기록 구간만 잘랐다."),
    dict(date="2026-11-26", run="1126_run1", robot="pode2",
         bag=f"{REAL}/2026-11-26/bags/1126_real", window_from=f"{REAL}/2026-11-26/fleet_run1.jsonl",
         legs=("fleet", f"{REAL}/2026-11-26/fleet_run1.jsonl"),
         notes="두 로봇 첫째 판(keeper 꺼짐). bag 1126_real에서 관제 기록 구간만 잘랐다."),
    dict(date="2026-11-26", run="1126_run1", robot="pode1",
         bag=f"{REAL}/2026-11-26/bags/1126_real_pode1", window_from=f"{REAL}/2026-11-26/fleet_run1.jsonl",
         legs=("fleet", f"{REAL}/2026-11-26/fleet_run1.jsonl"),
         notes="두 로봇 첫째 판(keeper 꺼짐). bag에서 관제 기록 구간만 잘랐다."),
    dict(date="2026-11-26", run="1126_run2", robot="pode2",
         bag=f"{REAL}/2026-11-26/bags/1126_real", window_from=f"{REAL}/2026-11-26/fleet_run2.jsonl",
         legs=("fleet", f"{REAL}/2026-11-26/fleet_run2.jsonl"),
         notes="두 로봇 둘째 판(keeper 켬). bag 1126_real에서 관제 기록 구간만 잘랐다."),
    dict(date="2026-11-26", run="1126_run2", robot="pode1",
         bag=f"{REAL}/2026-11-26/bags/1126_real_pode1", window_from=f"{REAL}/2026-11-26/fleet_run2.jsonl",
         legs=("fleet", f"{REAL}/2026-11-26/fleet_run2.jsonl"),
         notes="두 로봇 둘째 판(keeper 켬). bag에서 관제 기록 구간만 잘랐다."),
    dict(date="2026-12-02", run="1202_dry2", robot="pode2",
         bag=f"{D1202}/robot/1202_dry2", legs=("none", None),
         notes="MPPI 준비 시험 녹화(42 s). cmd_vel · plan 0개, 주행 없음."),
    dict(date="2026-12-02", run="1202_l1", robot="pode2",
         bag=f"{D1202}/robot/1202_l1", legs=("laps_sh", f"{D1202}/legs_1202_l1.txt"),
         notes="MPPI L1 계산 시간 판. laps.sh가 navigate_to_pose로 직접 보냈다(pode_fsm은 떠 있으나 주행을 맡지 않음). controller MPPI."),
    dict(date="2026-12-02", run="1202_rpp", robot="pode2",
         bag=f"{D1202}/robot/1202_rpp", legs=("laps_sh", f"{D1202}/legs_1202_rpp.txt"),
         notes="RPP 대조 판. laps.sh가 navigate_to_pose로 직접 보냈다(pode_fsm은 떠 있으나 주행을 맡지 않음). controller RPP."),
    dict(date="2026-12-02", run="1202_l1_once", robot="pode2",
         bag=f"{D1202}/robot/1202_l1_once", legs=("laps_sh", f"{D1202}/legs_1202_l1_once.txt"),
         notes="MPPI(RotationShim 한 번) 판. laps.sh가 navigate_to_pose로 직접 보냈다(pode_fsm은 주행을 맡지 않음). lap2 B가 120 s 시간 초과(NO_RESULT)."),
    dict(date="2026-12-02", run="1202_cpu_p12_1", robot="pode2",
         bag=f"{D1202}/robot/1202_cpu_p12_1", legs=("fsm_laps", f"{D1202}/legs_1202_cpu_p12_1.txt"),
         notes="TT-56 pode_fsm CPU 판(p12 빌드). fsm_laps.py가 관제 heartbeat를 흉내 내고 move_to nav_goal을 보냈다. controller RPP."),
    dict(date="2026-12-02", run="1202_cpu_nop12", robot="pode2",
         bag=f"{D1202}/robot/1202_cpu_nop12", legs=("fsm_laps", f"{D1202}/legs_1202_cpu_nop12.txt"),
         notes="TT-56 pode_fsm CPU 판(main 빌드, P1 · P2 없음). fsm_laps.py move_to nav_goal. controller RPP."),
    dict(date="2026-12-02", run="1202_cpu_p12_2", robot="pode2",
         bag=f"{D1202}/robot/1202_cpu_p12_2", legs=("fsm_laps", f"{D1202}/legs_1202_cpu_p12_2.txt"),
         notes="TT-56 pode_fsm CPU 판(p12 빌드, 둘째). fsm_laps.py move_to nav_goal. controller RPP."),
]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(s):
    return s.sec + s.nanosec * 1e-9


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def open_bag(path, zst):
    """zstd bag이면 _tmp에 풀어 그 경로를 준다."""
    if not zst:
        return path, None
    tmp = os.path.join(OUT, "_tmp", os.path.basename(os.path.dirname(path)) + "_" + os.path.basename(path))
    os.makedirs(tmp, exist_ok=True)
    shutil.copy(os.path.join(path, "metadata.yaml"), tmp)
    for f in os.listdir(path):
        if f.endswith(".zst"):
            with open(os.path.join(tmp, f[:-4]), "wb") as o:
                subprocess.run(["zstd", "-d", "-c", os.path.join(path, f)], stdout=o, check=True)
    return tmp, tmp


def read_bag(path, robot, t_lo=None, t_hi=None):
    want = {f"/{robot}/{n}": n for n in ("tf", "odom", "cmd_vel", "state", "plan")}
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in want if t in types]))
    d = {"map_odom": [], "odom_base": [], "speed": [], "cmd_vel": [], "state": [], "plan": [], "frames": set()}
    t_first = t_last = None
    while r.has_next():
        topic, raw, t_rec = r.read_next()
        t = t_rec * 1e-9
        if (t_lo is not None and t < t_lo) or (t_hi is not None and t > t_hi):
            continue
        t_first = t if t_first is None else t_first
        t_last = t
        name = want[topic]
        m = deserialize_message(raw, get_message(types[topic]))
        if name == "tf":
            for tr in m.transforms:
                pa, ch = tr.header.frame_id.split("/")[-1], tr.child_frame_id.split("/")[-1]
                d["frames"].add((tr.header.frame_id, tr.child_frame_id))
                p, q = tr.transform.translation, tr.transform.rotation
                row = (stamp(tr.header.stamp), p.x, p.y, yaw_of(q))
                if (pa, ch) == ("map", "odom"):
                    d["map_odom"].append(row)
                elif (pa, ch) == ("odom", "base_footprint"):
                    d["odom_base"].append(row)
        elif name == "odom":
            tw = m.twist.twist
            d["speed"].append((stamp(m.header.stamp), math.hypot(tw.linear.x, tw.linear.y), tw.angular.z))
        elif name == "cmd_vel":
            d["cmd_vel"].append((t, m.linear.x, m.angular.z))
        elif name == "state":
            ts = stamp(m.stamp)
            d["state"].append((ts if ts > 0 else t, m.state, m.local_yield, m.current_goal))
        elif name == "plan":
            if m.poses:
                e = m.poses[-1].pose
                d["plan"].append((t, e.position.x, e.position.y, len(m.poses)))
    d["t_first"], d["t_last"] = t_first, t_last
    return d


def compose(a, b):
    """a(map->odom) ∘ b(odom->base)."""
    _, ax, ay, ath = a
    _, bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return ax + c * bx - s * by, ay + s * bx + c * by, wrap(ath + bth)


def sample_pose(d):
    mo = sorted(d["map_odom"])
    ob = sorted(d["odom_base"])
    if not mo or not ob:
        return []
    mo_t = [r[0] for r in mo]
    ob_t = [r[0] for r in ob]
    t0 = math.ceil(max(mo_t[0], ob_t[0]) / DT) * DT
    t_end = max(d["t_last"], mo_t[-1], ob_t[-1])
    out = []
    k = 0
    while True:
        t = round(t0 + k * DT, 3)
        if t > t_end:
            break
        i = bisect.bisect_right(mo_t, t) - 1
        j = bisect.bisect_right(ob_t, t) - 1
        x, y, th = compose(mo[i], ob[j])
        out.append([t, round(x, 4), round(y, 4), round(th, 4)])
        k += 1
    return out


def state_changes(rows):
    out, prev = [], None
    for t, s, ly, g in sorted(rows):
        key = (s, ly, g)
        if key != prev:
            out.append([round(t, 3), s, ly, g])
            prev = key
    return out


def count_events(changes):
    ly = bl = 0
    prev = None
    for _, s, y, _ in changes:
        if s == "RECOVERING" and y and not (prev and prev[0] == "RECOVERING" and prev[1]):
            ly += 1
        if s == "BLOCKED" and not (prev and prev[0] == "BLOCKED"):
            bl += 1
        prev = (s, y)
    return ly, bl


# ---- 구간(leg) 만들기 ----

FAIL_CODES = ("GOAL_RETRY", "GOAL_FAILED", "GOAL_ABORTED_LOCALIZING", "BLOCKED_WAIT", "LOCAL_YIELD",
              "ROBOT_ISOLATED", "COMM_LOST", "ROBOT_NOT_REPORTING")


def fleet_window(jsonl):
    ts = [json.loads(l)["t"] for l in open(jsonl) if '"t"' in l[:8]]
    return min(ts), max(ts)


def legs_fleet(jsonl, robot):
    """관제 기록 MoveOrderCmd · SEGMENT_DONE로 구간을 만든다(관제 PC 시계)."""
    src = os.path.basename(jsonl)
    recs = [json.loads(l) for l in open(jsonl)][1:]
    legs, queue, active = [], [], None
    t_last = recs[-1]["t"]

    def start(t, first):
        nonlocal active
        if queue:
            s = queue.pop(0)
            active = dict(t_start=t, t_end=None, target_id=s["end_node"],
                          target=[s["x"], s["y"], round(s["yaw"], 4)], mode=s["mode"],
                          outcome=None, events=[], order=s["order"], seq=s["seq_id"], first=first)

    def close(t, outcome):
        nonlocal active
        a = active
        ev = "; ".join(a.pop("events"))
        a["t_end"] = t
        a["outcome"] = outcome
        a["how"] = (f"{src}: 시작 = {'MoveOrderCmd' if a.pop('first') else '앞 SEGMENT_DONE'} 시각, "
                    f"끝 = {outcome.split(' ')[0]} 시각, 목표 · mode = MoveOrderCmd base "
                    f"{a.pop('order')} seq {a.pop('seq')} (관제 PC 시계)" + (f"; 사건: {ev}" if ev else ""))
        legs.append(a)
        active = None

    for d in recs:
        if d.get("robot") != robot or "out" not in d:
            continue
        t = d["t"]
        if d["out"] == "MoveOrderCmd":
            segs = [dict(s, order=d["order_id"]) for s in d["base"]]
            if d["update_id"] == 0:
                if active:
                    close(t, f"SUPERSEDED by {d['order_id']}")
                queue = segs
            else:
                queue += segs
            if not active:
                start(t, True)
        elif d["out"] == "EventOut" and d["code"] == "SEGMENT_DONE" and active:
            close(t, "SEGMENT_DONE")
            start(t, False)
        elif d["out"] == "EventOut" and active and d["code"] in FAIL_CODES:
            active["events"].append(f"{t:.2f} {d['code']} {d['detail']}")
    if active:
        close(t_last, "OPEN at end of record")
    return legs


def parse_legs_txt(path):
    """laps.sh / fsm_laps.py 기록: 'HH:MM:SS tag lapN A -> (x, y) dt s RESULT'."""
    lines = open(path).read().splitlines()
    date = lines[0].split()[0]
    rows = []
    for ln in lines[1:]:
        m = re.match(r"(\d\d:\d\d:\d\d) \S+ (lap\d+) ([AB]) -> \(([-\d.]+), ([-\d.]+)\) ([\d.]+) s (.+)", ln)
        if not m:
            continue
        end = dt.datetime.fromisoformat(f"{date}T{m[1]}").replace(tzinfo=KST).timestamp()
        rows.append(dict(end=end, dur=float(m[6]), lap=m[2], name=m[3],
                         x=float(m[4]), y=float(m[5]), result=m[7]))
    return rows


def leg_yaws(rows, start=(0.12, 0.10)):
    """laps.sh · fsm_laps.py와 같게 도착 방향 = 앞 점에서 가는 방향."""
    px, py = start
    for r in rows:
        r["yaw"] = round(math.atan2(r["y"] - py, r["x"] - px), 4)
        px, py = r["x"], r["y"]


def legs_laps_sh(path):
    rows = parse_legs_txt(path)
    leg_yaws(rows)
    src = os.path.basename(path)
    return [dict(t_start=round(r["end"] - r["dur"], 3), t_end=r["end"], target_id=f"{r['lap']}_{r['name']}",
                 target=[r["x"], r["y"], r["yaw"]], mode="nav2_direct", outcome=r["result"],
                 how=f"{src}: 끝 = 줄 시각(PC 시계, 1 s 단위, CLI 결과 뒤 찍음), 시작 = 끝 − 걸린 시간, "
                     f"목표 x, y = 줄, yaw = laps.sh 규칙(앞 점 → 목표 방향, 첫 구간은 P-1에서)")
            for r in rows]


def legs_fsm_laps(path, changes):
    """목표 · 결과는 legs 파일, 시작 · 끝은 state current_goal이 TT56_*인 구간(로봇 시계)."""
    rows = parse_legs_txt(path)
    leg_yaws(rows)
    src = os.path.basename(path)
    spans, cur = [], None
    for t, s, ly, g in changes:
        if cur and g != cur[1]:
            spans.append((cur[0], t, cur[1]))
            cur = None
        if g.startswith("TT56_") and not cur:
            cur = (t, g)
    if cur:
        spans.append((cur[0], changes[-1][0], cur[1]))
    legs = []
    for r in rows:
        mid = r["end"] - r["dur"] / 2
        cand = [s for s in spans if s[2] == f"TT56_{r['name']}" and s[0] - 3 <= mid <= s[1] + 3]
        if cand:
            t0, t1, how = cand[0][0], cand[0][1], "state current_goal 구간(로봇 시계)"
            spans.remove(cand[0])
        else:
            t0, t1, how = r["end"] - r["dur"], r["end"], "legs 줄(PC 시계, state에 맞는 구간 없음)"
        legs.append(dict(t_start=round(t0, 3), t_end=round(t1, 3), target_id=f"TT56_{r['name']}",
                         target=[r["x"], r["y"], r["yaw"]], mode="nav_goal", outcome=r["result"],
                         how=f"시작 · 끝 = {how}; 목표 x, y · 결과 = {src}; yaw = fsm_laps.py 규칙(앞 점 → 목표, 첫 구간은 P-1에서)"))
    return legs


def legs_plans_1124(d):
    """plan 묶음(2 s 넘게 끊기면 새 목표)으로 시작을 잡고, 측정 기록의 목표와 시각으로 이름을 붙인다."""
    groups = []
    for t, x, y, n in d["plan"]:
        if groups and t - groups[-1][-1][0] <= 2.0:
            groups[-1].append((t, x, y))
        else:
            groups.append([(t, x, y)])
    cmd = d["cmd_vel"]
    legs = []
    for i, g in enumerate(groups):
        t0 = g[0][0]
        t_next = groups[i + 1][0][0] if i + 1 < len(groups) else d["t_last"]
        moving = [c[0] for c in cmd if t0 <= c[0] < t_next and (abs(c[1]) > 1e-3 or abs(c[2]) > 1e-3)]
        t1 = moving[-1] if moving else g[-1][0]
        ex, ey = g[-1][1], g[-1][2]
        kst = dt.datetime.fromtimestamp(t0, KST).strftime("%H:%M:%S")
        # 측정 기록의 시각 · 목표와 맞춘다
        if kst < "21:30:00":
            tid, outcome = "Q2", "SUCCEEDED (measure 표)"
        elif kst < "21:35:00":
            tid, outcome = "O_X", "SUCCEEDED, 목표 아님 (1차, measure 표)"
        elif kst < "21:37:00":
            tid, outcome = "O_X", "SUCCEEDED, 목표 아님 (2차, measure 표)"
        elif kst < "21:39:00":
            tid, outcome = "O_IN", "CANCELED 21:38 (initialpose 잘못 준 구간, measure 본문)"
        elif kst < "21:43:00":
            # 기록에 없는 목표: plan 하나뿐이고 움직임도 거의 없다
            tid, outcome = None, "알 수 없음 (measure에 기록 없음, initialpose 잘못 준 구간)"
        else:
            tid, outcome = "O_IN", "SUCCEEDED (measure 표)"
        target = None
        if tid:
            tx, ty, tyaw = T1124[tid]
            target = [tx, ty, round(math.radians(tyaw), 4)]
        legs.append(dict(t_start=round(t0, 3), t_end=round(t1, 3), target_id=tid,
                         target=target, mode="nav2_direct", outcome=outcome,
                         how=f"시작 = 이 목표 첫 /plan 수신(로봇 시계, 실제 goal보다 조금 늦음), 끝 = 다음 plan 묶음 전 "
                             f"마지막 0 아닌 cmd_vel, 목표 = {M1124} 4단계 표(시각 {kst}로 맞춤), "
                             f"plan 끝점 마지막 ({ex:.3f}, {ey:.3f}), plan {len(g)}개"))
    return legs


def main():
    global OUT
    args = sys.argv[1:]
    if args and args[0].startswith("/"):
        OUT = args.pop(0)
    os.makedirs(OUT, exist_ok=True)
    inv = []
    for cfg in RUNS:
        if args and cfg["run"] not in args:
            continue
        path, tmp = open_bag(cfg["bag"], cfg.get("zst", False))
        try:
            lo = hi = None
            if cfg.get("window_from"):
                lo, hi = fleet_window(cfg["window_from"])
                lo, hi = lo - 5.0, hi + 5.0
            d = read_bag(path, cfg["robot"], lo, hi)
        finally:
            if tmp:
                shutil.rmtree(tmp)
        changes = state_changes(d["state"])
        kind, lsrc = cfg["legs"]
        if kind == "fleet":
            legs = legs_fleet(lsrc, cfg["robot"])
        elif kind == "laps_sh":
            legs = legs_laps_sh(lsrc)
        elif kind == "fsm_laps":
            legs = legs_fsm_laps(lsrc, changes)
        elif kind == "plans_1124":
            legs = legs_plans_1124(d)
        else:
            legs = []
        for lg in legs:
            lg["t_start"], lg["t_end"] = round(lg["t_start"], 3), round(lg["t_end"], 3)
        pose = sample_pose(d)
        notes = cfg["notes"]
        if lo is not None:
            notes += f" 자른 구간 {lo:.1f}~{hi:.1f} (관제 기록 처음 − 5 s ~ 끝 + 5 s)."
        if kind == "fleet":
            notes += " 구간 시각은 관제 PC 시계, pose · state는 로봇 시계(두 시계 차이는 따로 재지 않음)."
        out = dict(run=cfg["run"], robot=cfg["robot"], source=cfg["bag"], notes=notes, pose=pose,
                   speed=[[round(t, 3), round(v, 4), round(w, 4)] for t, v, w in sorted(d["speed"])],
                   cmd_vel=[[round(t, 3), round(v, 4), round(w, 4)] for t, v, w in d["cmd_vel"]],
                   state=changes, legs=legs)
        name = f"{cfg['date']}_{cfg['run']}_{cfg['robot']}.json.gz"
        with gzip.open(os.path.join(OUT, name), "wt") as f:
            json.dump(out, f, ensure_ascii=False, separators=(",", ":"))
        ly, bl = count_events(changes)
        modes = [lg["mode"] for lg in legs]
        row = dict(file=name, date=cfg["date"], run=cfg["run"], robot=cfg["robot"], bag=cfg["bag"],
                   dur=(d["t_last"] - d["t_first"]) if d["t_first"] else 0.0,
                   fsm=kind in ("fleet", "fsm_laps"), n_nav=modes.count("nav_goal"),
                   n_follow=modes.count("follow_path"), n_direct=modes.count("nav2_direct"),
                   n_other=len(modes) - modes.count("nav_goal") - modes.count("follow_path") - modes.count("nav2_direct"),
                   ly=ly, bl=bl, n_pose=len(pose), n_state=len(d["state"]), frames=sorted(d["frames"]),
                   notes=notes)
        inv.append(row)
        print(json.dumps({k: v for k, v in row.items() if k not in ("notes", "bag")}, ensure_ascii=False), flush=True)
    if os.path.isdir(os.path.join(OUT, "_tmp")):
        shutil.rmtree(os.path.join(OUT, "_tmp"))
    with open(os.path.join(OUT, "inventory_rows.json"), "w") as f:
        json.dump(inv, f, ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
