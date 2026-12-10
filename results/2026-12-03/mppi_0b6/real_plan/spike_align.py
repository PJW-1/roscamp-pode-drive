#!/usr/bin/env python3
"""보드 CPU 97 % 넘는 초와 compute_ms 50 ms 넘는 호출을 같은 시계에 놓고, 그때 일어난 일을 붙인다.

  python3 spike_align.py --run <판> --cpu robot/cpu_<판>.csv --launch robot/launch_<HHMMSS>.log \\
      [--bag robot/<판>] [--pc-bag runs/pcbag_<판>] [--top robot/top_<판>.txt] \\
      [--bag-log robot/bag_<판>.log] [--fleet-out runs/fleet_<판>.out] \\
      [--fleet-jsonl runs/fleet_<판>.jsonl] [--run-log runs/run_<판>.log] --out <폴더>
- bag을 읽을 때만 ROS가 필요하다(source /opt/ros/jazzy/setup.bash). 파서는 표준 라이브러리만 쓴다.
- --bag 폴더에 .mcap이 없고 .mcap.zst만 있으면 임시 폴더에 풀어 읽고 지운다.
- 낸 것: spikes.csv(한 줄 = 넘은 초 하나 또는 넘은 호출 하나), events.csv(모은 사건 전체),
  mapping.json(CPU 기록 시각을 벽시계로 옮긴 값), summary.md.
- CPU 기록의 t_s는 cpu_log 시작부터 잰 초다. 시작 시각(t0)은 기록에 없다. 아래 셋으로 잡는다.
  1. 범위: bag 녹화 시작 뒤에 cpu_log가 떴다(order_g.sh 순서) · 감시 프로세스가 처음 보인 줄과 launch 시각.
  2. 상관: compute_ms 합(초당 ms / 10 = 한 코어 %)과 컨테이너 스레드별 CPU %의 피어슨 상관이 가장 큰 t0.
  3. top: top 머리줄 시각(초 단위)과 top의 component_conta %CPU를 cpu csv 프로세스 줄과 맞춘다.
"""
import argparse
import bisect
import csv
import json
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
from datetime import datetime, timedelta, timezone
from pathlib import Path

PERIODIC_IN = {"tick", "on_robot_state", "on_move_feedback", "on_order_board", "on_arm_state",
               "on_fill_feedback"}
GOAL_STATUS = {0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING", 4: "SUCCEEDED",
               5: "CANCELED", 6: "ABORTED"}
GAP_TOPICS = ("odom", "scan", "tf")

# ---- 시각 ----
_TS_LINE = re.compile(r"^(?:\[(?P<proc>[^\]]+)\] )?\[(?P<lvl>[A-Z]+)\] \[(?P<t>\d+\.\d+)\] "
                      r"\[(?P<node>[^\]]+)\]: (?P<msg>.*)$")
_LAUNCH_DIR = re.compile(r"/log/(\d{4})-(\d\d)-(\d\d)-(\d\d)-(\d\d)-(\d\d)-(\d{6})-")
_TIMING = re.compile(r"timing (?P<ctl>\S+): n=(?P<n>\d+) p50=(?P<p50>[\d.]+) p95=(?P<p95>[\d.]+) "
                     r"max=(?P<max>[\d.]+) over_slow=(?P<over>\d+) window_s=(?P<win>[\d.]+)")
_RUN_LOG = re.compile(r"^(\d\d):(\d\d):(\d\d) (.*)$")


def tz_of(hours: float):
    return timezone(timedelta(hours=hours))


def local_str(t: float, tz) -> str:
    return datetime.fromtimestamp(t, tz).strftime("%H:%M:%S.%f")[:-4]


def parse_stamped_line(line: str):
    """'[proc] [LVL] [epoch] [node]: msg' 줄 → dict, 아니면 None(launch · bag · 관제 로그 공통)."""
    m = _TS_LINE.match(line.rstrip("\n"))
    if not m:
        return None
    return {"t": float(m["t"]), "proc": m["proc"] or "", "lvl": m["lvl"], "node": m["node"],
            "msg": m["msg"]}


def parse_launch_dir_time(line: str, tz):
    """launch 첫 줄의 로그 폴더 이름(현지 시각, µs)에서 launch 시작 epoch."""
    m = _LAUNCH_DIR.search(line)
    if not m:
        return None
    y, mo, d, h, mi, s, us = (int(x) for x in m.groups())
    return datetime(y, mo, d, h, mi, s, us, tz).timestamp()


def parse_timing(msg: str):
    """TimingShim 창 줄 → dict. 창 줄은 창이 끝난 뒤 다음 호출이 올 때 찍힌다(늦게 찍힐 수 있다)."""
    m = _TIMING.search(msg)
    if not m:
        return None
    return {"ctl": m["ctl"], "n": int(m["n"]), "p50": float(m["p50"]), "p95": float(m["p95"]),
            "max": float(m["max"]), "over_slow": int(m["over"]), "window_s": float(m["win"])}


def parse_run_log_line(line: str, ref_t: float, tz):
    """'HH:MM:SS 글' 줄 → (epoch, 글). 날짜는 ref_t(같은 판의 epoch)에서 가져온다. 1 s 단위."""
    m = _RUN_LOG.match(line.rstrip("\n"))
    if not m:
        return None
    day = datetime.fromtimestamp(ref_t, tz)
    t = day.replace(hour=int(m[1]), minute=int(m[2]), second=int(m[3]), microsecond=0)
    return t.timestamp(), m[4]


# ---- launch 로그 ----
def node_cat(node: str) -> str:
    short = node.rsplit(".", 1)[-1]
    return short if short in {"controller_server", "planner_server", "pode_fsm", "pinky_bringup",
                              "amcl", "bt_navigator", "behavior_server", "plan_keep",
                              "cmd_watchdog", "sllidar_node"} else "other_node"


def read_launch(path: Path, tz):
    """→ (launch 시작 epoch, 가장 이른 시각 줄 epoch, 사건 목록, 창 줄 목록)."""
    start, first, events, windows = None, None, [], []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if start is None:
            start = parse_launch_dir_time(line, tz)
        p = parse_stamped_line(line)
        if p is None:
            continue
        first = p["t"] if first is None else min(first, p["t"])
        w = parse_timing(p["msg"])
        if w:
            windows.append({"t": p["t"], **w})
            events.append((p["t"], "timing_window",
                           f"창 줄(늦게 찍힘) n={w['n']} max={w['max']} over={w['over_slow']} "
                           f"win={w['window_s']}"))
            continue
        events.append((p["t"], "log_" + node_cat(p["node"]), f"{p['lvl']} {p['msg'][:90]}"))
    return start, first, events, windows


# ---- 관제 ----
def read_fleet_out(path: Path):
    out = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        p = parse_stamped_line(line)
        if p and p["node"] == "fleet_manager":
            out.append((p["t"], "fleet", p["msg"][:90]))
        elif p:
            out.append((p["t"], "fleet_other", f"{p['node']}: {p['msg'][:70]}"))
    return out


def parse_fleet_jsonl(lines):
    """관제 기록 → 사건. 주기적으로 오는 입력은 빼고, 로봇 상태가 바뀐 때만 넣는다."""
    out, last_state = [], {}
    for line in lines:
        line = line.strip()
        if not line:
            continue
        d = json.loads(line)
        t = d.get("t")
        if t is None:
            continue
        if "out" in d:
            if d["out"] != "EventOut":  # EventOut은 .out 줄과 같다
                out.append((t, "fleet_cmd", d["out"]))
        elif "in" in d:
            kind = d["in"]
            if kind == "on_robot_state":
                args = d.get("args", [])
                robot, state = (args[0], args[4]) if len(args) > 4 else (None, None)
                if robot is not None and last_state.get(robot) != state:
                    if robot in last_state:
                        out.append((t, "robot_state", f"{robot} {last_state[robot]}->{state}"))
                    last_state[robot] = state
            elif kind not in PERIODIC_IN:
                out.append((t, "fleet_in", kind))
    return out


# ---- CPU 기록 ----
def read_cpu_csv(path: Path):
    """→ {'rows': [(t_prev, t, board%, temp, thr)], 'threads': {t: [...]}, 'procs': {t: [...]}}."""
    rows, threads, procs = [], {}, {}
    with path.open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            t = float(r["t_s"])
            if r["kind"] == "board":
                prev = rows[-1][1] if rows else 0.0
                pct = float(r["cpu_pct"]) if r["cpu_pct"] else float("nan")
                rows.append((prev, t, pct, r["temp_c"], r["throttled"]))
            elif r["kind"] == "thread":
                threads.setdefault(t, []).append((int(r["pid"]), int(r["tid"]), r["name"],
                                                  float(r["cpu_pct"])))
            elif r["kind"] == "proc":
                procs.setdefault(t, []).append((int(r["pid"]), r["name"], float(r["cpu_pct"])))
    return {"rows": rows, "threads": threads, "procs": procs}


def proc_pct(cpu, t, prefix):
    return sum(p[2] for p in cpu["procs"].get(t, []) if p[1].startswith(prefix))


def first_proc_row(cpu):
    """감시 프로세스 줄이 처음 나온 board 줄 번호(없으면 None)."""
    for i, row in enumerate(cpu["rows"]):
        if cpu["procs"].get(row[1]):
            return i
    return None


def cpu_bounds(cpu, launch_start, first_stamp, bag_start):
    """t0 범위. 처음 보인 줄 i의 차이 계산 시작 스냅숏(rows[i].t_prev)에는 프로세스가 있었고
    그 앞 스냅숏(rows[i-1].t_prev)에는 없었다. 프로세스 시작은 launch 시작 ~ 가장 이른 시각 줄 사이."""
    lo, hi, notes = None, None, []
    i = first_proc_row(cpu)
    if i is not None and i >= 1:
        seen, unseen = cpu["rows"][i][0], cpu["rows"][i - 1][0]
        if launch_start is not None:
            lo = launch_start - seen
            notes.append(f"launch 시작 {launch_start:.3f} - 처음 보인 스냅숏 {seen:.2f} s")
        if first_stamp is not None:
            hi = first_stamp - unseen
            notes.append(f"가장 이른 launch 시각 줄 {first_stamp:.3f} - 못 본 스냅숏 {unseen:.2f} s")
    if bag_start is not None:
        lo = bag_start if lo is None else max(lo, bag_start)
        notes.append(f"bag 녹화 시작 {bag_start:.3f} 뒤에 cpu_log가 떴다")
    return lo, hi, notes


def pearson(a, b):
    if len(a) < 3:
        return 0.0
    ma, mb = statistics.fmean(a), statistics.fmean(b)
    va = sum((x - ma) ** 2 for x in a)
    vb = sum((y - mb) ** 2 for y in b)
    if va <= 0 or vb <= 0:
        return 0.0
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (va * vb) ** 0.5


def calls_core_pct(rows, call_t, call_ms, t0):
    """줄마다 그 간격 안 호출 ms 합 → 한 코어 %."""
    out = []
    for prev, t, *_ in rows:
        a = bisect.bisect_right(call_t, t0 + prev)
        b = bisect.bisect_right(call_t, t0 + t)
        dur = max(t - prev, 1e-6)
        out.append(sum(call_ms[a:b]) / dur / 10.0)
    return out


def offsets(lo, hi, step):
    n = int(round((hi - lo) / step))
    return [lo + k * step for k in range(n + 1)]


def live_rows(cpu, prefix="component_conta"):
    return [r for r in cpu["rows"] if any(p[1].startswith(prefix) for p in cpu["procs"].get(r[1], []))]


def goal_thread_keys(cpu, prefix="component_conta"):
    """컨테이너의 짧게 사는 스레드(살아 있는 줄 5개 이상, 컨테이너 수명의 80 % 미만).
    Nav2 action 서버는 goal마다 실행 스레드를 새로 띄우므로 controller 계산은 이 스레드에 든다."""
    rows = live_rows(cpu, prefix)
    seen = {}
    for _, t, *_ in rows:
        for pid, tid, name, _pct in cpu["threads"].get(t, []):
            if name.startswith(prefix):
                seen[tid] = seen.get(tid, 0) + 1
    return {tid for tid, n in seen.items() if 5 <= n < 0.8 * len(rows)}


def goal_threads_pct(cpu, t, keys):
    return sum(x[3] for x in cpu["threads"].get(t, []) if x[1] in keys)


def xcorr_t0(cpu, calls, lo, hi, step=0.05, prefix="component_conta"):
    """compute_ms 합(한 코어 %)과 goal 스레드 CPU 합의 피어슨 상관이 가장 큰 t0.
    줄은 컨테이너가 살아 있는 동안만 쓴다."""
    rows = live_rows(cpu, prefix)
    keys = goal_thread_keys(cpu, prefix)
    if len(rows) < 5 or not calls or not keys:
        return None
    call_t = [c[0] for c in calls]
    call_ms = [c[1] for c in calls]
    y = [goal_threads_pct(cpu, r[1], keys) for r in rows]
    curve = [(k0, pearson(calls_core_pct(rows, call_t, call_ms, k0), y)) for k0 in offsets(lo, hi, step)]
    t0, r = max(curve, key=lambda c: c[1])
    band = [k0 for k0, rr in curve if rr >= r - 0.05]
    return {"t0": t0, "r": r, "goal_tids": sorted(keys), "band": [min(band), max(band)],
            "grid": [lo, hi, step], "curve": [(round(k0, 3), round(rr, 4)) for k0, rr in curve]}


# ---- top ----
_TOP_HEAD = re.compile(r"^top - (\d\d):(\d\d):(\d\d) ")
_TOP_CPU = re.compile(r"^%Cpu\(s\):(.*)$")
_TOP_FIELD = re.compile(r"([\d.]+)\s+(us|sy|ni|id|wa|hi|si|st)")


def parse_top(text: str, ref_t: float, tz):
    """`top -b -d 1 -w 512` 출력 → 블록 목록 {t, us..st, procs: [(pid, command, %CPU)]}.
    t는 머리줄 시각(초 단위로 잘림). 블록의 CPU 값은 그 앞 약 1 s 동안의 값이다."""
    blocks, cur, cols = [], None, None
    day = datetime.fromtimestamp(ref_t, tz)
    for line in text.splitlines():
        m = _TOP_HEAD.match(line)
        if m:
            t = day.replace(hour=int(m[1]), minute=int(m[2]), second=int(m[3]),
                            microsecond=0).timestamp()
            cur = {"t": t, "procs": []}
            blocks.append(cur)
            cols = None
            continue
        if cur is None:
            continue
        m = _TOP_CPU.match(line)
        if m:
            for val, key in _TOP_FIELD.findall(m[1]):
                cur[key] = float(val)
            continue
        if line.strip().startswith("PID") and "%CPU" in line:
            cols = line.split()
            continue
        if cols and line.strip():
            parts = line.split(None, len(cols) - 1)
            if len(parts) < len(cols) or not parts[0].isdigit():
                continue
            rec = dict(zip(cols, parts))
            try:
                cur["procs"].append((int(rec["PID"]), rec["COMMAND"].strip(),
                                     float(rec["%CPU"].replace(",", "."))))
            except (KeyError, ValueError):
                continue
    return blocks


def top_block_at(blocks, t):
    """t를 담은 블록: 머리줄 시각이 t 뒤 첫 초(floor(t)+1)인 블록, 없으면 가장 가까운 것(±1 s)."""
    if not blocks:
        return None
    want = int(t) + 1
    best = min(blocks, key=lambda b: abs(b["t"] - want))
    return best if abs(best["t"] - want) <= 1.0 else None


def top_align_t0(cpu, blocks, lo, hi, step=0.05, prefix="component_conta"):
    """top의 컨테이너 %CPU와 cpu csv 컨테이너 줄의 상관이 가장 큰 t0(top 시각은 초 단위)."""
    rows = [r for r in cpu["rows"] if any(p[1].startswith(prefix) for p in cpu["procs"].get(r[1], []))]
    if len(rows) < 5 or not blocks:
        return None
    y = [proc_pct(cpu, r[1], prefix) for r in rows]
    best = None
    for k0 in offsets(lo, hi, step):
        xs, ys = [], []
        for r, yy in zip(rows, y):
            b = top_block_at(blocks, k0 + (r[0] + r[1]) / 2)
            if b is not None:
                xs.append(sum(p[2] for p in b["procs"] if p[1].startswith(prefix)))
                ys.append(yy)
        rr = pearson(xs, ys) if len(xs) >= 5 else 0.0
        if best is None or rr > best[1]:
            best = (k0, rr, len(xs))
    return {"t0": best[0], "r": best[1], "n": best[2]}


# ---- bag (ROS) ----
def _open_bag_dir(path: Path):
    """.mcap이 없고 .mcap.zst만 있으면 임시 폴더에 풀어 그 폴더와 지울 폴더를 돌려준다."""
    if list(path.glob("*.mcap")) or list(path.glob("*.db3")):
        return path, None
    zst = sorted(path.glob("*.mcap.zst"))
    if not zst:
        raise SystemExit(f"spike_align: {path}에 bag 파일이 없다")
    tmp = Path(tempfile.mkdtemp(prefix="spike_align_"))
    shutil.copy(path / "metadata.yaml", tmp / "metadata.yaml")
    for z in zst:
        with (tmp / z.name[:-4]).open("wb") as f:
            subprocess.run(["zstd", "-q", "-d", "-c", str(z)], stdout=f, check=True)
    return tmp, tmp


def read_bag(path: Path, ns: str, controller: str, only_calls=False):
    """→ {'calls': 고른 controller의 [(t, ms)], 'all_calls': 모든 */compute_ms, 'goals': [(시작, 끝)],
    'events': [...], 'topics': [...]}. 시각은 bag 수신 시각."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    real, tmp = _open_bag_dir(path)
    try:
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(real), storage_id=""),
                    rosbag2_py.ConverterOptions("", ""))
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        want = f"{ns}/{controller}/compute_ms"
        calls, all_calls, stamps, events = [], [], {}, []
        goal_state, goal_win, sel_last = {}, {}, None
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            t = t_ns / 1e9
            short = topic[len(ns) + 1:] if topic.startswith(ns + "/") else topic
            if topic.endswith("/compute_ms"):
                ms = float(deserialize_message(data, get_message(types[topic])).data)
                all_calls.append((t, ms))
                if topic == want:
                    calls.append((t, ms))
                continue
            if only_calls:
                continue
            stamps.setdefault(short, []).append(t)
            if short == "amcl_pose":
                events.append((t, "amcl", "amcl_pose"))
            elif short in ("plan", "plan_kept"):
                msg = deserialize_message(data, get_message(types[topic]))
                events.append((t, short, f"{short} {len(msg.poses)} poses"))
            elif short == "local_costmap/costmap":
                events.append((t, "costmap", "local costmap"))
            elif short == "controller_selector":
                msg = deserialize_message(data, get_message(types[topic]))
                if msg.data != sel_last:
                    events.append((t, "selector", f"controller {msg.data}"))
                    sel_last = msg.data
            elif short == "navigate_to_pose/_action/status":
                msg = deserialize_message(data, get_message(types[topic]))
                for st in msg.status_list:
                    gid = bytes(st.goal_info.goal_id.uuid).hex()[:6]
                    if goal_state.get(gid) != st.status:
                        goal_state[gid] = st.status
                        win = goal_win.setdefault(gid, [t, None])
                        if st.status in (4, 5, 6) and win[1] is None:
                            win[1] = t
                        events.append((t, "nav_goal",
                                       f"goal {gid} {GOAL_STATUS.get(st.status, st.status)}"))
        gaps = []
        for short in GAP_TOPICS:
            ts = stamps.get(short, [])
            if len(ts) < 10:
                continue
            d = [b - a for a, b in zip(ts, ts[1:])]
            med = statistics.median(d)
            lim = max(3 * med, 0.15)
            for a, dd in zip(ts, d):
                if dd > lim:
                    gaps.append((a + dd, "gap", f"{short} 수신 끊김 {dd * 1000:.0f} ms"))
        goals = sorted((a, b if b is not None else float("inf")) for a, b in goal_win.values())
        return {"calls": calls, "all_calls": sorted(all_calls), "goals": goals,
                "events": events + gaps, "topics": sorted(types)}
    finally:
        if tmp is not None:
            shutil.rmtree(tmp, ignore_errors=True)


def read_pc_bag_calls(path: Path, ns: str, controller: str):
    b = read_bag(path, ns, controller, only_calls=True)
    return b["calls"], b["all_calls"]


def clock_offset(robot_calls, pc_calls):
    """같은 호출(같은 값)을 순서대로 짝지어 PC 수신 - 로봇 수신의 중앙값과 범위."""
    rv = [round(c[1], 4) for c in robot_calls]
    pv = [round(c[1], 4) for c in pc_calls]
    if not rv or not pv:
        return None
    best = None
    for shift in range(-50, 51):
        n = sum(1 for i in range(len(rv)) if 0 <= i + shift < len(pv) and rv[i] == pv[i + shift])
        if best is None or n > best[1]:
            best = (shift, n)
    shift = best[0]
    d = [pc_calls[i + shift][0] - robot_calls[i][0] for i in range(len(rv))
         if 0 <= i + shift < len(pv) and rv[i] == pv[i + shift]]
    if len(d) < 3:
        return None
    return {"median_s": statistics.median(d), "min_s": min(d), "max_s": max(d), "n": len(d)}


# ---- 구간 · 넘은 것 ----
def legs_of(calls, goals=None, gap_s=5.0):
    """G 구간 = 고른 controller 호출이 든 Nav2 goal 창. 구간 시작 = 그 창의 첫 호출, 끝 = 마지막 호출.
    goal 창이 없으면(bag 없음) 호출이 gap_s 넘게 끊길 때 나눈다(RotationShim 회전 중에는 호출이 없다)."""
    legs = []
    if goals:
        for a, b in goals:
            inside = [t for t, _ in calls if a <= t <= b]
            if inside:
                legs.append((inside[0], inside[-1]))
        return legs
    for t, _ in calls:
        if legs and t - legs[-1][1] <= gap_s:
            legs[-1][1] = t
        else:
            legs.append([t, t])
    return [tuple(x) for x in legs]


def leg_at(legs, t):
    for i, (a, b) in enumerate(legs):
        if a - 0.5 <= t <= b + 0.5:
            return i, t - a
    return None, None


def near(events, t_lo, t_hi):
    lo = bisect.bisect_left(events, (t_lo,))
    hi = bisect.bisect_right(events, (t_hi, "￿"))
    return events[lo:hi]


def row_at(rows, t0, t):
    """벽시계 t를 담은 CPU 줄 번호."""
    for i, (prev, tt, *_) in enumerate(rows):
        if t0 + prev < t <= t0 + tt:
            return i
    return None


def top_threads(cpu, t, k=3):
    ths = sorted(cpu["threads"].get(t, []), key=lambda x: -x[3])[:k]
    return " ".join(f"{name}/{tid}:{pct:.0f}" for _, tid, name, pct in ths)


def build_spikes(cpu, t0, calls, events, legs, *, cpu_thr, ms_thr, window, goal_tids, top_blocks,
                 work_start=None):
    rows = cpu["rows"]
    out = []
    items = []
    if t0 is not None:
        for i, (prev, t, pct, *_) in enumerate(rows):
            if pct > cpu_thr:
                items.append(("cpu", t0 + (prev + t) / 2, pct, i, (t - prev) / 2))
    for t, ms in calls:
        if ms > ms_thr:
            i = row_at(rows, t0, t) if t0 is not None else None
            items.append(("call", t, ms, i, 0.0))
    items.sort(key=lambda x: x[1])
    for kind, t, val, i, half in items:
        leg, t_leg = leg_at(legs, t)
        row = rows[i] if i is not None else None
        ev = near(events, t - half - window, t + half + window)
        if leg is not None:
            phase = "G구간"
        elif work_start is not None and t < work_start:
            phase = "기동"
        else:
            phase = "그밖"
        rec = {"kind": kind, "t": round(t, 3), "value": round(val, 2), "phase": phase,
               "leg": "" if leg is None else leg, "t_in_leg_s": "" if t_leg is None else round(t_leg, 2),
               "cpu_row_t_s": "" if row is None else row[1],
               "board_pct": "" if row is None else row[2],
               "board_pct_nb": "" if row is None else "/".join(
                   f"{rows[j][2]:.0f}" for j in range(max(0, i - 1), min(len(rows), i + 2))),
               "container_pct": "" if row is None else proc_pct(cpu, row[1], "component_conta"),
               "pode_fsm_pct": "" if row is None else proc_pct(cpu, row[1], "pode_fsm"),
               "goal_threads_pct": "", "top_threads": "" if row is None else top_threads(cpu, row[1]),
               "events": " | ".join(f"{e[0] - t:+.2f} {e[1]}: {e[2]}" for e in ev),
               "cats": sorted({e[1] for e in ev})}
        if row is not None:
            rec["others_core_pct"] = round(others_core(cpu, row), 1)
            if goal_tids:
                rec["goal_threads_pct"] = goal_threads_pct(cpu, row[1], goal_tids)
        else:
            rec["others_core_pct"] = ""
        b = top_block_at(top_blocks, t) if top_blocks else None
        if b:
            rec["top_t"] = b["t"]
            for key in ("us", "sy", "wa", "hi", "si", "st", "id"):
                rec["top_" + key] = b.get(key, "")
            rec["top5"] = " ".join(f"{c}:{p:.0f}" for _, c, p in sorted(b["procs"], key=lambda x: -x[2])[:5])
        out.append(rec)
    return out


def others_core(cpu, row):
    """보드×4 - 컨테이너 - pode_fsm(코어 %). cpu csv에 없는 프로세스 · 커널이 쓴 몫."""
    return 4 * row[2] - proc_pct(cpu, row[1], "component_conta") - proc_pct(cpu, row[1], "pode_fsm")


def others_bumps(cpu, t0, margin):
    """감시 프로세스가 사는 줄 중 '그 밖'이 판 중앙값 + margin 이상인 줄을 붙여 묶는다.
    → (중앙값, [[(벽시계 가운데, 그 밖, 보드 %), ...], ...])"""
    live = [r for r in cpu["rows"] if cpu["procs"].get(r[1])]
    if not live:
        return None, []
    vals = [(t0 + (r[0] + r[1]) / 2, others_core(cpu, r), r[2]) for r in live]
    med = statistics.median(v[1] for v in vals)
    groups = []
    for v in vals:
        if v[1] < med + margin:
            continue
        if groups and v[0] - groups[-1][-1][0] < 1.6:
            groups[-1].append(v)
        else:
            groups.append([v])
    return med, groups


def enrichment(spikes, events, base_times, window, half=0.0):
    """사건 종류별: 넘은 줄 중 ±window 안에 그 사건이 있는 비율 대 기준 시각들 중 비율."""
    cats = sorted({e[1] for e in events})
    res = {}
    for c in cats:
        ts = [e[0] for e in events if e[1] == c]

        def has(t, h):
            k = bisect.bisect_left(ts, t - h - window)
            return k < len(ts) and ts[k] <= t + h + window
        s = [has(x["t"], half) for x in spikes]
        b = [has(t, half) for t in base_times]
        res[c] = (sum(s), len(s), sum(b), len(b))
    return res


# ---- 쓰기 ----
SPIKE_FIELDS = ["kind", "t", "t_local", "value", "phase", "leg", "t_in_leg_s", "cpu_row_t_s",
                "board_pct", "board_pct_nb", "container_pct", "pode_fsm_pct", "others_core_pct", "goal_threads_pct",
                "top_threads",
                "top_t", "top_us", "top_sy", "top_wa", "top_hi", "top_si", "top_st", "top_id", "top5",
                "events"]


def write_outputs(out: Path, run, spikes, events, mapping, summary_md, tz):
    out.mkdir(parents=True, exist_ok=True)
    with (out / "spikes.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=SPIKE_FIELDS, extrasaction="ignore", lineterminator="\n")
        w.writeheader()
        for s in spikes:
            w.writerow({**s, "t_local": local_str(s["t"], tz)})
    with (out / "events.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["t", "t_local", "cat", "label"])
        for t, c, label in events:
            w.writerow([f"{t:.3f}", local_str(t, tz), c, label])
    (out / "mapping.json").write_text(json.dumps(mapping, ensure_ascii=False, indent=1) + "\n",
                                      encoding="utf-8")
    (out / "summary.md").write_text(summary_md, encoding="utf-8")


def fmt(v, nd=1):
    return "" if v == "" or v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def make_summary(run, mapping, spikes, calls, legs, cpu, t0, enrich_cpu, enrich_call, notes, tz,
                 cpu_thr, ms_thr, window):
    L = [f"# spike_align: {run}", ""]
    L.append(f"- compute_ms 출처: {mapping['calls_source']} · 호출 {len(calls)}개 · 구간 {len(legs)}개")
    for i, (a, b) in enumerate(legs):
        L.append(f"  - 구간 {i}: {local_str(a, tz)} ~ {local_str(b, tz)} ({b - a:.1f} s)")
    m = mapping
    L.append(f"- CPU 시각 t0 = {fmt(m.get('t0'), 2)} ({m.get('t0_local', '')}), 방법 {m.get('method')},"
             f" 불확실 ±{fmt(m.get('t0_unc_s'), 2)} s")
    if m.get("bounds"):
        L.append(f"  - 범위 {fmt(m['bounds'][0], 2)} ~ {fmt(m['bounds'][1], 2)}")
    if m.get("xcorr"):
        x = m["xcorr"]
        L.append(f"  - 상관: goal 스레드 {len(x['goal_tids'])}개 합, r={x['r']:.3f}, r≥최대-0.05 띠 "
                 f"{x['band'][0]:.2f} ~ {x['band'][1]:.2f}")
    if m.get("top_align"):
        L.append(f"  - top 맞춤: t0={m['top_align']['t0']:.2f}, r={m['top_align']['r']:.3f}")
    if m.get("clock_offset"):
        L.append(f"  - PC bag - 로봇 bag 수신 차 중앙값 {m['clock_offset']['median_s']:.3f} s")
    for n in notes:
        L.append(f"- {n}")
    calls_sp = [s for s in spikes if s["kind"] == "call"]
    cpu_sp = [s for s in spikes if s["kind"] == "cpu"]
    rows = cpu["rows"]
    L += ["", f"## {ms_thr:.0f} ms 넘은 호출 ({len(calls_sp)}개)", "",
          "| 시각 | 구간 · 구간 안 s | ms | 보드 % (앞/그/뒤 초) | 컨테이너 % | goal 스레드 % | pode_fsm % | 그 밖 코어 % | 스레드 상위 | 사건(±1 s, 종류) |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for s in calls_sp:
        L.append(f"| {local_str(s['t'], tz)} | {s['leg']} · {fmt(s['t_in_leg_s'], 2)} | {s['value']:.1f} | "
                 f"{fmt(s['board_pct'])} ({s['board_pct_nb']}) | {fmt(s['container_pct'], 0)} | {fmt(s['goal_threads_pct'], 0)} | "
                 f"{fmt(s['pode_fsm_pct'], 0)} | {fmt(s['others_core_pct'], 0)} | {s['top_threads']} | "
                 f"{', '.join(s['cats'])} |")
    ph = {k: sum(1 for s in cpu_sp if s["phase"] == k) for k in ("기동", "G구간", "그밖")}
    L += ["", f"## 보드 CPU {cpu_thr:.0f} % 넘은 초: {len(cpu_sp)} / {len(rows)}줄"
          f" (기동 {ph['기동']} · G 구간 {ph['G구간']} · 그 밖 {ph['그밖']})", ""]
    for s in cpu_sp:
        if s["phase"] != "기동":
            L.append(f"- {local_str(s['t'], tz)} {s['phase']} 보드 {fmt(s['board_pct'])} % · 컨테이너 "
                     f"{fmt(s['container_pct'], 0)} · pode_fsm {fmt(s['pode_fsm_pct'], 0)} · 그 밖 "
                     f"{fmt(s['others_core_pct'], 0)} · {', '.join(s['cats'])}")
    if cpu_sp:
        oth = [s["others_core_pct"] for s in cpu_sp if s["others_core_pct"] != ""]
        con = [s["container_pct"] for s in cpu_sp if s["container_pct"] != ""]
        allo = [4 * r[2] - proc_pct(cpu, r[1], "component_conta") - proc_pct(cpu, r[1], "pode_fsm")
                for r in rows if cpu["procs"].get(r[1])]
        if oth and allo:
            L.append(f"- 넘은 초의 '그 밖'(보드×4 - 컨테이너 - pode_fsm, 코어 %) 중앙값 "
                     f"{statistics.median(oth):.0f}, 컨테이너 중앙값 {statistics.median(con):.0f};"
                     f" 판 전체(감시 프로세스가 있는 줄) '그 밖' 중앙값 {statistics.median(allo):.0f}")
    bumps = mapping.get("bumps")
    if bumps:
        L += ["", f"## '그 밖' 혹(판 중앙값 {bumps['median']:.0f} + {bumps['margin']:.0f} 코어 % 이상, "
              f"붙은 초는 하나로): {len(bumps['groups'])}개", ""]
        L.append("| 시작 | 초 수 | 그 밖 최대 | 보드 최대 | 앞 혹과 간격 s | G 구간 | 넘은 호출(±1 s) |")
        L.append("|---|---|---|---|---|---|---|")
        for g in bumps["groups"]:
            L.append(f"| {local_str(g['t'], tz)} | {g['n']} | {g['others_max']:.0f} | {g['board_max']:.0f} | "
                     f"{fmt(g['gap_s'], 1)} | {g['leg']} | {g['calls_over']} |")
    L += ["", f"## 사건 종류별 동시 비율 (±{window} s)", "",
          "| 사건 | CPU 넘은 초 | 판 전체 초 | 넘은 호출 | 전체 호출 |", "|---|---|---|---|---|"]
    for c in sorted(set(enrich_cpu) | set(enrich_call)):
        a = enrich_cpu.get(c, (0, 0, 0, 0))
        b = enrich_call.get(c, (0, 0, 0, 0))

        def pc(x, n):
            return f"{x}/{n} ({100 * x / n:.0f} %)" if n else "-"
        L.append(f"| {c} | {pc(a[0], a[1])} | {pc(a[2], a[3])} | {pc(b[0], b[1])} | {pc(b[2], b[3])} |")
    L.append("")
    return "\n".join(L)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--run", required=True)
    ap.add_argument("--cpu", type=Path, required=True, help="cpu_log.py CSV")
    ap.add_argument("--launch", type=Path, help="로봇 launch 로그")
    ap.add_argument("--bag", type=Path, help="로봇 bag 폴더(.mcap 또는 .mcap.zst)")
    ap.add_argument("--pc-bag", type=Path, help="PC에서 받은 compute_ms만 든 bag 폴더")
    ap.add_argument("--top", type=Path, help="로봇 `top -b -d 1 -w 512` 기록")
    ap.add_argument("--bag-log", type=Path)
    ap.add_argument("--fleet-out", type=Path)
    ap.add_argument("--fleet-jsonl", type=Path)
    ap.add_argument("--run-log", type=Path)
    ap.add_argument("--ns", default="/pode2")
    ap.add_argument("--controller", default="FollowPathMPPI_G")
    ap.add_argument("--cpu-thr", type=float, default=97.0)
    ap.add_argument("--ms-thr", type=float, default=50.0)
    ap.add_argument("--window", type=float, default=1.0)
    ap.add_argument("--bump-margin", type=float, default=50.0,
                    help="'그 밖'(보드×4 - 컨테이너 - pode_fsm) 혹 문턱: 판 중앙값 + 이 값(코어 %%)")
    ap.add_argument("--tz-hours", type=float, default=9.0)
    ap.add_argument("--t0", type=float, help="CPU 기록 시작 epoch를 손으로 준다(맞춤을 건너뛴다)")
    ap.add_argument("--t0-range", type=float, nargs=2, help="맞춤을 찾을 t0 범위(epoch 둘)")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    tz = tz_of(a.tz_hours)
    notes = []
    events = []
    launch_start = first_stamp = None
    if a.launch:
        launch_start, first_stamp, ev, _ = read_launch(a.launch, tz)
        events += ev
    bag_start = None
    if a.bag_log and a.bag_log.exists():
        for line in a.bag_log.read_text(encoding="utf-8", errors="replace").splitlines():
            p = parse_stamped_line(line)
            if p:
                if "Starting recording" in p["msg"] and bag_start is None:
                    bag_start = p["t"]
                events.append((p["t"], "bag_rec", p["msg"][:90]))
    ref_t = first_stamp or launch_start or bag_start
    if a.fleet_out:
        events += read_fleet_out(a.fleet_out)
    if a.fleet_jsonl:
        events += parse_fleet_jsonl(a.fleet_jsonl.read_text(encoding="utf-8").splitlines())
    if a.run_log and ref_t:
        for line in a.run_log.read_text(encoding="utf-8", errors="replace").splitlines():
            p = parse_run_log_line(line, ref_t, tz)
            if p:
                events.append((p[0], "run_log", p[1][:90]))
    calls, src = [], "없음"
    robot_calls = pc_calls = robot_all = pc_all = None
    goals = None
    if a.bag:
        b = read_bag(a.bag, a.ns, a.controller)
        robot_calls, robot_all, goals = b["calls"], b["all_calls"], b["goals"]
        events += b["events"]
        notes.append("로봇 bag 토픽: " + ", ".join(t.replace(a.ns + "/", "") for t in b["topics"]))
    if a.pc_bag:
        pc_calls, pc_all = read_pc_bag_calls(a.pc_bag, a.ns, a.controller)
    mapping = {"run": a.run}
    all_calls = []
    if robot_calls:
        calls, all_calls, src = robot_calls, robot_all, "로봇 bag(로봇 수신 시각)"
        if pc_calls:
            mapping["clock_offset"] = clock_offset(robot_calls, pc_calls)
    elif pc_calls:
        calls, all_calls, src = pc_calls, pc_all, "PC bag(PC 수신 시각, 로봇 시계와의 차는 모름)"
        notes.append("로봇 bag이 없다: 호출 시각은 PC 수신 시각이고 launch 로그 사건은 로봇 시계다."
                     " 두 시계 차(+ 전송 지연)만큼 어긋날 수 있다")
    else:
        notes.append("compute_ms 호출 시각이 없다(bag 없음): 호출 줄은 만들지 않는다")
    mapping["calls_source"] = src
    legs = legs_of(calls, goals)
    for i, (s, e) in enumerate(legs):
        events += [(s, "g_leg", f"G 구간 {i} 첫 호출"), (e, "g_leg", f"G 구간 {i} 끝 호출")]
    cpu = read_cpu_csv(a.cpu)
    top_blocks = None
    if a.top:
        top_blocks = parse_top(a.top.read_text(encoding="utf-8", errors="replace"),
                               ref_t or (calls[0][0] if calls else 0), tz)
    lo, hi, bnotes = cpu_bounds(cpu, launch_start, first_stamp, bag_start)
    mapping["bounds"] = [lo, hi] if lo is not None and hi is not None else None
    mapping["bounds_notes"] = bnotes
    t0, method, unc = None, None, None
    if a.t0 is not None:
        t0, method, unc = a.t0, "손으로 줌", None
    else:
        if a.t0_range:
            slo, shi = a.t0_range
        elif lo is not None and hi is not None:
            slo, shi = lo - 3, hi + 3
        else:
            slo = shi = None
        if slo is not None:
            x = xcorr_t0(cpu, all_calls, slo, shi)
            if x:
                mapping["xcorr"] = {k: v for k, v in x.items() if k != "curve"}
                (a.out).mkdir(parents=True, exist_ok=True)
                with (a.out / "xcorr_curve.csv").open("w", newline="") as f:
                    w = csv.writer(f, lineterminator="\n")
                    w.writerow(["t0", "r"])
                    w.writerows(x["curve"])
            if top_blocks:
                mapping["top_align"] = top_align_t0(cpu, top_blocks, slo, shi)
            if x and x["r"] >= 0.5:
                t0, method = x["t0"], "상관(모든 compute_ms 합 대 goal 스레드 CPU 합)"
                b_lo, b_hi = x["band"]
                if mapping["bounds"]:  # 상관 띠와 범위가 겹치는 곳
                    b_lo, b_hi = max(b_lo, lo), min(b_hi, hi)
                unc = max(b_hi - x["t0"], x["t0"] - b_lo, 0.05)
            elif mapping.get("top_align") and mapping["top_align"]["r"] >= 0.5:
                t0, method, unc = mapping["top_align"]["t0"], "top 맞춤", 1.0
            elif mapping["bounds"]:
                t0, method, unc = (lo + hi) / 2, "범위 가운데", (hi - lo) / 2
        if t0 is not None and mapping["bounds"] and not (lo - 0.5 <= t0 <= hi + 0.5):
            notes.append(f"주의: 고른 t0가 범위 {lo:.2f} ~ {hi:.2f} 밖이다")
    if t0 is None:
        notes.append("CPU 시각을 맞추지 못했다: CPU 넘은 초 줄은 만들지 않는다")
    mapping.update({"t0": t0, "t0_local": local_str(t0, tz) if t0 else "", "method": method,
                    "t0_unc_s": unc})
    if t0 is not None and bag_start is not None:
        mapping["t0_minus_bag_start_s"] = round(t0 - bag_start, 3)
    if t0 is not None:
        med, groups = others_bumps(cpu, t0, a.bump_margin)
        gl, prev_t = [], None
        for g in groups:
            t = g[0][0]
            leg, _ = leg_at(legs, t)
            over = sum(1 for ct, ms in calls if ms > a.ms_thr and g[0][0] - 1.5 <= ct <= g[-1][0] + 1.5)
            gl.append({"t": t, "n": len(g), "others_max": max(v[1] for v in g),
                       "board_max": max(v[2] for v in g), "gap_s": None if prev_t is None else t - prev_t,
                       "leg": "" if leg is None else leg, "calls_over": over})
            prev_t = t
            for v in g:
                events.append((v[0], "others_bump", f"그 밖 {v[1]:.0f} 코어 % (보드 {v[2]:.0f} %)"))
        mapping["bumps"] = {"median": med, "margin": a.bump_margin, "groups": gl}
    events.sort(key=lambda e: (e[0], e[1]))
    work = [e[0] for e in events if e[1] in ("fleet", "nav_goal", "g_leg")]
    spikes = build_spikes(cpu, t0, calls, events, legs, cpu_thr=a.cpu_thr, ms_thr=a.ms_thr,
                          window=a.window, goal_tids=goal_thread_keys(cpu), top_blocks=top_blocks,
                          work_start=min(work) if work else None)
    enrich_cpu = enrich_call = {}
    if t0 is not None:
        live = [r for r in cpu["rows"] if cpu["procs"].get(r[1])]
        base = [t0 + (r[0] + r[1]) / 2 for r in live]
        enrich_cpu = enrichment([s for s in spikes if s["kind"] == "cpu"], events, base, a.window, 0.5)
    if calls:
        enrich_call = enrichment([s for s in spikes if s["kind"] == "call"], events,
                                 [c[0] for c in calls], a.window)
    md = make_summary(a.run, mapping, spikes, calls, legs, cpu, t0, enrich_cpu, enrich_call, notes,
                      tz, a.cpu_thr, a.ms_thr, a.window)
    write_outputs(a.out, a.run, spikes, events, mapping, md, tz)
    print(md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
