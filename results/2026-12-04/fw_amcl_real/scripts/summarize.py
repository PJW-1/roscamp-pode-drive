"""FollowWall amcl 후보 실물 판(12-04)의 판 숫자와 판정. 기준은 docs/real_follow_wall_amcl_plan_2026-12-04.md 5절.

    python3 summarize.py run TAG MODE --tape-bias-mm B     # 판 하나 -> runs/summary.jsonl에 한 줄 더함
    python3 summarize.py judge [runs/summary.jsonl]         # 짝과 기준별 판정 표

MODE는 off(후보 끔) 또는 on(후보 켬). B는 줄자 확인(계획서 3절)에서 낸 lidar 옆 거리 치우침(mm, 읽음 − 줄자).
읽는 것(이 폴더 기준): robot/<TAG>/(로봇 bag), robot/logs/launch_*.log(run_<TAG>.log에 적힌 이름),
robot/logs/cpu_<TAG>.csv, runs/fleet_<TAG>.jsonl(관제 기록), runs/run_<TAG>.log(시계 차, cpu 시작 시각).
"""
import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parent.parent
NS = "pode2"
LEG_ENDS = {"CLEAN_SENT", "CLEAN_LINE_DONE", "CLEAN_EDGE_LEG_DONE", "CLEAN_EDGE_DONE", "CLEAN_LAP_DONE"}
# 기준 값(계획서 5절, 판 전에 고정)
GAP_LO, GAP_HI, GAP_RATIO = 0.020, 0.040, 0.90
SEEN_MIN = 0.80
SPIN_MAX_S = 3.0
EDGE_LEGS = 4  # v7 가장자리 다리 수(edge 0~3)
STUCK_STOP = 5  # 계획서 3.4: CLEAN_STUCK이 이보다 많으면 판을 끝내고 실패로 센다
FAR_SHIFT_MAX = 0.05
BOARD_MEAN_MAX = 90.0
THROTTLE_BITS = 0xF  # get_throttled 비트 0~3: 저전압, 주파수 제한, 쓰로틀, 온도 소프트 제한(지금 상태)
LOG_COUNTS = {
    "extrapolation": re.compile(r"extrapolat", re.I),
    "message_filter_drop": re.compile(r"Message Filter dropping"),
    "missed_rate": re.compile(r"Control loop missed its desired rate"),
    "no_progress": re.compile(r"Failed to make progress"),
}


# ---- 위치와 몸 ----
def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """평면 자세 a 뒤에 b(a 틀 기준)를 잇는다."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def between(a, b):
    """a 틀에서 본 b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, b[2] - a[2])


def latest(seq, t):
    """seq [(t, x)]에서 t 이하의 마지막 것(없으면 None)."""
    lo, hi = 0, len(seq)
    while lo < hi:
        mid = (lo + hi) // 2
        if seq[mid][0] <= t:
            lo = mid + 1
        else:
            hi = mid
    return seq[lo - 1] if lo else None


def estimate(amcl, odom, t):
    """t의 추정 map 자세: 마지막 amcl_pose에 그 뒤 odom 변화를 잇는다(관제가 받는 자세와 같은 뜻)."""
    a = latest(amcl, t)
    o_now = latest(odom, t)
    if a is None or o_now is None:
        return None
    o_then = latest(odom, a[0])
    if o_then is None:
        return None
    return compose(a[1], between(o_then[1], o_now[1]))


def wall_side(x, y, yaw, bounds):
    """몸 중심과 가장 가까운 바깥 벽까지의 거리, 진행 방향이 그 벽과 이루는 각(rad, 0~π/2), 벽 이름."""
    x0, y0, x1, y1 = bounds
    d = {"S": y - y0, "N": y1 - y, "W": x - x0, "E": x1 - x}
    name = min(d, key=d.get)
    along = yaw if name in ("S", "N") else yaw - math.pi / 2
    return d[name], abs(math.asin(max(-1.0, min(1.0, math.sin(along))))), name


def protrusion(line_start, line_end, footprint):
    """맞춘 벽 직선(몸 틀) 쪽으로 몸 발자국이 중심에서 나온 길이(m)."""
    dx, dy = line_end[0] - line_start[0], line_end[1] - line_start[1]
    n = math.hypot(dx, dy)
    if n < 1e-9:
        return None
    nx, ny = -dy / n, dx / n
    if nx * line_start[0] + ny * line_start[1] < 0:
        nx, ny = -nx, -ny
    return max(px * nx + py * ny for px, py in footprint)


CMD_GAP_MAX_S = 2.0  # 다리 구간에서 cmd_vel 기록이 이보다 길게 비면 잰 것이 아니다


def covers(seg, t0, t1):
    """seg(시각순 cmd_vel)가 [t0, t1]을 CMD_GAP_MAX_S보다 긴 빈틈 없이 덮는가."""
    if len(seg) < 2:
        return False
    times = [t0, *(t for t, _ in seg), t1]
    return all(b - a <= CMD_GAP_MAX_S for a, b in zip(times, times[1:]))


def spin_time(cv, t_end):
    """|v| < 0.01, |w| > 0.01인 cmd_vel 시간(11.2 기준 4와 같은 셈, cleaner_fix_gz/analyze.py)."""
    total = 0.0
    last = [min(t_end, cv[-1][0] + 0.5)] if cv else []
    for (t, m), t2 in zip(cv, [t for t, _ in cv[1:]] + last):
        if abs(m[0]) < 0.01 and abs(m[1]) > 0.01:
            total += t2 - t
    return total


# ---- 판 하나 ----
def legs_from_record(rows):
    """관제 기록 사건에서 다리 [(종류, 이름, 시작, 끝)](PC 시각)."""
    ev = [r for r in rows if r.get("out") == "EventOut" and r.get("robot") == NS]
    out = []
    for i, r in enumerate(ev):
        if r["code"] != "CLEAN_SENT":
            continue
        words = r["detail"].split(" ")
        end = next((e["t"] for e in ev[i + 1:] if e["code"] in LEG_ENDS), r["t"] + 600)
        out.append((words[0], " ".join(words[:2]), r["t"], end))
    return out


def edge_gaps(states, amcl, odom, legs, offset, bounds, footprint, bias_m):
    """가장자리 다리 안, 추정 자세가 바깥 벽 0.12 m 안 · 벽과 15° 안인 FollowWall 주기의 몸–벽 틈."""
    picked, gaps, walls = 0, [], []
    for kind, _, a, b in legs:
        if kind != "edge":
            continue
        for t, m in states:
            if not a + offset <= t <= b + offset:
                continue
            pose = estimate(amcl, odom, t)
            if pose is None:
                continue
            d, ang, wall = wall_side(*pose, bounds)
            if d >= 0.12 or ang >= math.radians(15):
                continue
            picked += 1
            if not m["wall_seen"]:
                continue
            p = protrusion(m["line_start"], m["line_end"], footprint)
            if p is not None:
                gaps.append(m["measured_dist"] - bias_m - p)
                walls.append(wall)
    return picked, gaps, walls


def far_shift(states, amcl, odom, legs, offset, bounds):
    """줄 다리에서 바깥 벽 0.2 m 밖(추정 자세) 주기 수와 그중 applied_shift ≠ 0 수(11.2 기준 3)."""
    n = nz = 0
    for kind, _, a, b in legs:
        if kind != "line":
            continue
        for t, m in states:
            if a + offset <= t <= b + offset:
                pose = estimate(amcl, odom, t)
                if pose is not None and wall_side(*pose, bounds)[0] > 0.2:
                    n += 1
                    nz += abs(m["applied_shift"]) > 1e-6
    return n, nz


def log_counts(text):
    return {k: sum(bool(p.search(ln)) for ln in text.splitlines()) for k, p in LOG_COUNTS.items()}


def pct(values, q):
    if not values:
        return None
    s = sorted(values)
    return s[min(len(s) - 1, int(round(q / 100 * (len(s) - 1))))]


def cpu_summary(rows, t0, t1):
    """cpu_log 줄 가운데 [t0, t1](cpu 기록 시작 기준 s) 안의 값."""
    rows = [r for r in rows if t0 <= float(r["t_s"]) <= t1]
    cont = {}
    fsm = {}
    board, temps, throttled, n_unread = [], [], set(), 0
    for r in rows:
        if r["kind"] == "proc" and r["name"].startswith("component_cont"):
            cont[r["t_s"]] = cont.get(r["t_s"], 0.0) + float(r["cpu_pct"])
        elif r["kind"] == "proc" and "pode_fsm" in r["name"]:
            fsm[r["t_s"]] = fsm.get(r["t_s"], 0.0) + float(r["cpu_pct"])
        elif r["kind"] == "board":
            if r["cpu_pct"]:
                board.append(float(r["cpu_pct"]))
            if r["temp_c"]:
                temps.append(float(r["temp_c"]))
            if r["throttled"]:
                throttled.add(r["throttled"])
            elif r["cpu_pct"]:
                n_unread += 1  # CPU는 있는데 쓰로틀을 못 읽은 보드 표본

    def mean(v):
        return sum(v) / len(v) if v else None
    return {"samples": len(board), "nav2_container_mean": mean(list(cont.values())),
            "nav2_container_p95": pct(list(cont.values()), 95), "pode_fsm_mean": mean(list(fsm.values())),
            "board_mean": mean(board), "board_p95": pct(board, 95), "temp_max_c": max(temps, default=None),
            "throttled": sorted(throttled), "throttle_unread": n_unread,
            "throttle_bits_0_3": any(int(x, 16) & THROTTLE_BITS for x in throttled)}


def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    cls = {t: get_message(types[t]) for t in topics if t in types}
    while reader.has_next():
        topic, data, t = reader.read_next()
        out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    return out


def stamp(msg, t_bag):
    """메시지 header 시각(로봇 시계, s). 비었으면 bag 기록 시각."""
    st = msg.header.stamp
    return st.sec + st.nanosec * 1e-9 if st.sec or st.nanosec else t_bag


def run_meta(text):
    """run_<TAG>.log에서 시계 차(로봇 − PC, s), cpu 기록 시작(로봇 epoch), launch 기록 이름."""
    def last(pat):
        found = re.findall(pat, text)
        return found[-1] if found else None
    offs = [float(x) for x in re.findall(r"시계 차 robot-pc ([-+0-9.]+) s", text)]
    cpu0 = last(r"cpu 기록 시작 robot ([0-9.]+)")
    launch = last(r"launch 기록 (launch_[0-9]+\.log)")
    return (sum(offs) / len(offs) if offs else None, float(cpu0) if cpu0 else None, launch,
            [round(x, 3) for x in offs])


def analyze(tag, mode, bias_mm, contact):
    from fleet_core.coverage import FOOTPRINT
    from fleet_core.fleet_map import load_fleet_map
    bounds = load_fleet_map("v7").bounds()
    meta = (BASE / "runs" / f"run_{tag}.log").read_text(encoding="utf-8")
    offset, cpu0, launch, offs = run_meta(meta)
    if offset is None:
        raise SystemExit(f"{tag}: run log has no clock offset line")
    rows = [json.loads(ln) for ln in open(BASE / "runs" / f"fleet_{tag}.jsonl", encoding="utf-8") if ln.strip()]
    rows = [r for r in rows if "t" in r]
    legs = legs_from_record(rows)
    ev = [r for r in rows if r.get("out") == "EventOut" and r.get("robot") == NS]
    res = {"tag": tag, "mode": mode, "tape_bias_mm": bias_mm, "contact": contact, "clock_offset_s": offs,
           "clean_stuck": sum(r["code"] == "CLEAN_STUCK" for r in ev),
           "lap_done": next((r["detail"] for r in ev if r["code"] == "CLEAN_LAP_DONE"), None),
           "laps_end": any(r["code"] == "CLEAN_LAPS_END" for r in ev),
           "edge_done": any(r["code"] == "CLEAN_EDGE_DONE" for r in ev),
           "edge_legs_sent": sorted({name for kind, name, *_ in legs if kind == "edge"})}
    res["lap_skipped_none"] = bool(res["lap_done"]) and "skipped []" in res["lap_done"]
    # 가장자리 다리를 포기한 것은 CLEAN_EDGE_DONE 상세의 skipped에 따로 남는다(cleaning.py _clean_edge)
    edge_done = next((r["detail"] for r in ev if r["code"] == "CLEAN_EDGE_DONE"), "")
    res["edge_skipped_none"] = edge_done.endswith("skipped []")
    start = next((r["t"] for r in ev if r["code"] == "CLEAN_LAP_START"), None)
    done = next((r["t"] for r in ev if r["code"] == "CLEAN_LAP_DONE"), None)
    bag = read_bag(BASE / "robot" / tag, [f"/{NS}/FollowWall/state", f"/{NS}/amcl_pose", f"/{NS}/odom",
                                          f"/{NS}/cmd_vel"])
    res["bag_counts"] = {t: len(v) for t, v in bag.items()}
    # header 시각으로 다시 줄 세운다(bag 기록 순서와 다를 수 있다)
    amcl = [(stamp(m, t), (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)))
            for t, m in bag[f"/{NS}/amcl_pose"]]
    odom = [(stamp(m, t), (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)))
            for t, m in bag[f"/{NS}/odom"]]
    amcl.sort(key=lambda x: x[0])
    odom.sort(key=lambda x: x[0])
    states = [(t, {"wall_seen": m.wall_seen, "measured_dist": m.measured_dist,
                   "applied_shift": m.applied_shift, "line_start": (m.line_start.x, m.line_start.y),
                   "line_end": (m.line_end.x, m.line_end.y)}) for t, m in bag[f"/{NS}/FollowWall/state"]]
    cv = [(t, (m.linear.x, m.angular.z)) for t, m in bag[f"/{NS}/cmd_vel"]]
    picked, gaps, walls = edge_gaps(states, amcl, odom, legs, offset, bounds, FOOTPRINT, bias_mm / 1000)
    res["edge_picked"] = picked
    # 판정에 쓰는 값은 반올림하지 않는다(문턱 근처에서 반올림이 미달을 통과로 바꾸지 않게)
    res["edge_seen_frac"] = len(gaps) / picked if picked else None
    res["edge_gap_in_2_4cm"] = sum(GAP_LO <= g <= GAP_HI for g in gaps) / len(gaps) if gaps else None
    # 벽 이름(S, N, W, E)마다 표본 수와 2~4 cm 비율: 빠진 자리가 있는지 본다
    res["edge_gap_by_wall"] = {w: [walls.count(w), round(sum(GAP_LO <= g <= GAP_HI for g, x in zip(gaps, walls)
                                                             if x == w) / walls.count(w), 3)]
                               for w in sorted(set(walls))}
    res["edge_gap_mm_p0_50_100"] = [round(pct(gaps, q) * 1000, 1) for q in (0, 50, 100)] if gaps else None
    spins = {}
    for kind, name, a, b in legs:
        if kind == "edge":
            seg = [(t, m) for t, m in cv if a + offset <= t <= b + offset]
            # 명령 기록이 구간을 덮지 못한 다리는 잰 것이 아니다(0 s로 세지 않는다)
            got = spin_time(seg, b + offset) if covers(seg, a + offset, b + offset) else None
            # 같은 다리를 다시 보낸 것은 더한다(11.2 기준 4는 다리마다의 합)
            prev = spins.get(name, 0.0)
            spins[name] = None if got is None or prev is None else prev + got
    res["edge_spin"] = spins
    res["edge_spin_max_s"] = (None if not spins or any(v is None for v in spins.values())
                              else max(spins.values()))
    n, nz = far_shift(states, amcl, odom, legs, offset, bounds)
    res["far_line_samples"] = n
    res["far_line_shift_nonzero_frac"] = nz / n if n else None
    if launch and (BASE / "robot" / "logs" / launch).exists():
        res["launch_log"] = launch
        res["log_counts"] = log_counts((BASE / "robot" / "logs" / launch).read_text(encoding="utf-8",
                                                                                     errors="replace"))
    cpu_file = BASE / "robot" / "logs" / f"cpu_{tag}.csv"
    if cpu0 is not None and start is not None and done is not None and cpu_file.exists():
        with open(cpu_file, encoding="utf-8") as f:
            cpu_rows = list(csv.DictReader(f))
        # 바퀴 구간(PC 시각)을 cpu 기록 시각(로봇 epoch − cpu 시작)으로
        res["cpu_lap"] = cpu_summary(cpu_rows, start + offset - cpu0, done + offset - cpu0)
    return res


# ---- 판정 ----
def judge(runs):
    """계획서 5절 규칙. 판정 항목마다 (켬 판이 모두 채웠나, 근거)."""
    on = [r for r in runs if r["mode"] == "on"]
    off = [r for r in runs if r["mode"] == "off"]
    out = {}
    out["2 gap"] = (bool(on) and all((r.get("edge_seen_frac") or 0) >= SEEN_MIN
                                     and (r.get("edge_gap_in_2_4cm") or 0) >= GAP_RATIO for r in on),
                    [(r["tag"], r.get("edge_seen_frac"), r.get("edge_gap_in_2_4cm")) for r in runs])
    out["3 far shift"] = (bool(on) and all(r.get("far_line_shift_nonzero_frac") is not None
                                           and r["far_line_shift_nonzero_frac"] <= FAR_SHIFT_MAX for r in on),
                          [(r["tag"], r.get("far_line_shift_nonzero_frac")) for r in runs])
    out["4 spin"] = (bool(on) and all(r.get("edge_spin_max_s") is not None
                                      and r["edge_spin_max_s"] <= SPIN_MAX_S for r in on),
                     [(r["tag"], r.get("edge_spin_max_s")) for r in runs])
    # 켬 · 끔 판 수가 다를 수 있어(판이 모자란 경우) 판당 평균으로 견준다. 끔 판이 없으면 견줄 수 없어 못 채움
    def mean(rs, f):
        return sum(f(r) for r in rs) / len(rs)
    both = bool(on) and bool(off)
    out["1 stuck"] = (both and mean(on, lambda r: r["clean_stuck"]) <= mean(off, lambda r: r["clean_stuck"]),
                      [(r["tag"], r["clean_stuck"]) for r in runs])
    # 바퀴 끝: 포기한 줄 없이 줄과 가장자리 다리 4개를 마치고 집에 섬. CLEAN_STUCK이 5번 넘으면 실패(계획서 3.4)
    out["lap"] = (bool(on) and all(r["lap_done"] and r.get("lap_skipped_none") and r["laps_end"] and r["edge_done"]
                                   and r.get("edge_skipped_none")
                                   and len(r["edge_legs_sent"]) == EDGE_LEGS and r["clean_stuck"] <= STUCK_STOP
                                   for r in on),
                  [(r["tag"], bool(r["lap_done"]), r.get("lap_skipped_none"), r["edge_done"],
                    len(r["edge_legs_sent"]), r["laps_end"], r["clean_stuck"]) for r in runs])
    # 접촉: 끔 판을 포함해 모든 판 0
    out["5 contact"] = (bool(on) and all(r.get("contact") == 0 for r in runs),
                        [(r["tag"], r.get("contact")) for r in runs])
    # 기록을 못 가져온 판은 켬이면 못 채움, 끔이면 비교에서 뺀다
    ext_off = [r for r in off if (r.get("log_counts") or {}).get("extrapolation") is not None]
    ext_ok = (both and bool(ext_off)
              and all((r.get("log_counts") or {}).get("extrapolation") is not None for r in on)
              and mean(on, lambda r: r["log_counts"]["extrapolation"])
              <= mean(ext_off, lambda r: r["log_counts"]["extrapolation"]))
    out["tf extrapolation"] = (ext_ok,
                               [(r["tag"], (r.get("log_counts") or {}).get("extrapolation")) for r in runs])
    out["missed rate"] = (bool(on) and all((r.get("log_counts") or {}).get("missed_rate", 1) == 0 for r in on),
                          [(r["tag"], (r.get("log_counts") or {}).get("missed_rate")) for r in runs])

    def board_ok(r):
        c = r.get("cpu_lap")
        # 쓰로틀을 모든 표본에서 읽었어야 한다(못 읽은 표본이 있으면 잰 것이 아니다)
        return bool(c) and c["board_mean"] is not None and c["board_mean"] <= BOARD_MEAN_MAX \
            and c["samples"] > 0 and c.get("throttle_unread") == 0 and not c["throttle_bits_0_3"]
    out["board"] = (bool(on) and all(board_ok(r) for r in on),
                    [(r["tag"], (r.get("cpu_lap") or {}).get("board_mean"),
                      (r.get("cpu_lap") or {}).get("temp_max_c"), (r.get("cpu_lap") or {}).get("throttled"))
                     for r in runs])
    out["nav2 cpu (기록)"] = (None, [(r["tag"], r["mode"], (r.get("cpu_lap") or {}).get("nav2_container_mean"))
                                    for r in runs])
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("tag")
    r.add_argument("mode", choices=("off", "on"))
    r.add_argument("--tape-bias-mm", type=float, required=True)
    r.add_argument("--contact", type=int, required=True, help="사용자 눈으로 본 접촉 수(STOP으로 막은 것 포함)")
    j = sub.add_parser("judge")
    j.add_argument("summary", nargs="?", default=str(BASE / "runs" / "summary.jsonl"))
    a = ap.parse_args(argv)
    if a.cmd == "run":
        res = analyze(a.tag, a.mode, a.tape_bias_mm, a.contact)
        line = json.dumps(res, ensure_ascii=False)
        print(line)
        with open(BASE / "runs" / "summary.jsonl", "a", encoding="utf-8") as f:
            f.write(line + "\n")
        return 0
    runs = [json.loads(ln) for ln in open(a.summary, encoding="utf-8") if ln.strip()]
    for name, (ok, why) in judge(runs).items():
        print(f"{name}: {'기록만' if ok is None else ('채움' if ok else '못 채움')}  {why}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
