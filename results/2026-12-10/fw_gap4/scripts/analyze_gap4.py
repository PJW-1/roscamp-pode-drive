"""12-10 FollowWall 목표 틈 비교 Gazebo 판의 셈과 판정(계획서 docs/follow_wall_gap4_plan_2026-12-10.md 5절).

  python3 analyze_gap4.py run <판 폴더>...        판마다 한 줄 JSON(판 폴더 이름 끝이 _O 또는 _N)
  python3 analyze_gap4.py judge <analysis.jsonl>  5절 판정
  python3 analyze_gap4.py stop <analysis.jsonl>   5.4절 일찍 멈춤: 'all', 'O' 또는 빈 줄을 찍는다
  python3 analyze_gap4.py disposition '<한 줄 JSON>'  'keep' 또는 'retry'(실시간 비 재시도)

빌드한 작업공간(rosbag2_py, pode_follow_wall 메시지)을 source한 뒤 돈다. 판정 값은 반올림하지 않는다.
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import math
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]

# ---- 기준 값: 커밋한 기준 파일 criteria_gap4.json(계획서 5절)에서만 읽는다 ----
# 한 번 읽은 바이트로 해시와 값을 같이 만든다. 명령 줄 실행은 이 바이트가 HEAD의 커밋 내용과 같을 때만 한다
_CRIT_PATH = HERE / "criteria_gap4.json"
_CRIT_BYTES = _CRIT_PATH.read_bytes()
CRITERIA_SHA256 = hashlib.sha256(_CRIT_BYTES).hexdigest()
CRIT = json.loads(_CRIT_BYTES.decode("utf-8"))
# 칸: 띠(참 자세), 라이다 띠(보수적 셈), 표본 고르기(몸 중심–벽), 관제 틈 = FollowWall target_gap
CELLS = {k: {"band": tuple(v["band"]), "lidar_band": tuple(v["lidar_band"]), "pick_m": v["pick_m"], "gap_m": v["gap_m"]}
         for k, v in CRIT["cells"].items()}
PICK_DEG = CRIT["pick_deg"]
GAP_RATIO = CRIT["gap_ratio"]
SEEN_MIN = CRIT["seen_min"]
FAR_SHIFT_MAX = CRIT["far_shift_max"]
SPIN_MAX_S = CRIT["spin_max_s"]
STUCK_RUN_MAX = CRIT["stuck_run_max"]
EDGE_LEGS = CRIT["edge_legs"]
NEAR_READ_MIN = CRIT["near_read_min"]  # 필터를 켜면 /pode3/scan에 range_min 이상 이 값 미만인 값이 없어야 한다
RTF_MIN = CRIT["rtf_min"]
N_RUNS = CRIT["n_runs"]  # N 칸 유효 판 수(모자라면 못 채움)
AMCL_UPDATE_MIN_D = CRIT["amcl_update_min_d"]  # 두 칸 모두 amcl 후보
NS = "pode3"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _old():
    """12-01 판 셈(참 자세 몸 발자국, 접촉, 제자리 돌기)."""
    return _load("fix_analyze", REPO / "results" / "2026-12-01" / "cleaner_fix_gz" / "analyze.py")


# ---- 순수 셈(시험 대상) ----
def protrusion(line_start, line_end, footprint):
    """맞춘 벽 직선(몸 틀) 쪽으로 몸 발자국이 중심에서 나온 길이(m). 실물 summarize.py와 같은 셈."""
    dx, dy = line_end[0] - line_start[0], line_end[1] - line_start[1]
    n = math.hypot(dx, dy)
    if n < 1e-9:
        return None
    nx, ny = -dy / n, dx / n
    if nx * line_start[0] + ny * line_start[1] < 0:
        nx, ny = -nx, -ny
    return max(px * nx + py * ny for px, py in footprint)


def param_value(txt: str, key: str):
    """params_live.txt(줄마다 '<키> <ros2 param get 출력>')에서 실수 값. 없거나 못 읽었으면 None."""
    m = re.search(rf"^{re.escape(key)} Double value is: ([-0-9.eE]+)", txt, re.M)
    return float(m.group(1)) if m else None


def ratio_in(values, lo, hi):
    return sum(lo <= v <= hi for v in values) / len(values) if values else None


def cell_of(run_name: str) -> str:
    m = re.search(r"_([ON])$", run_name)
    if not m:
        raise ValueError(f"run folder must end with _O or _N: {run_name}")
    return m.group(1)


def near_reads(ranges, range_min: float) -> int:
    """range_min 이상 NEAR_READ_MIN 미만인 유한 값 수(필터가 켜졌으면 0)."""
    return sum(1 for r in ranges if math.isfinite(r) and range_min <= r < NEAR_READ_MIN)


def rtf_of(pairs):
    """[(기록 시각, header 시각)] -> 실시간 비. 잴 수 없으면 None."""
    if len(pairs) < 2 or pairs[-1][0] <= pairs[0][0]:
        return None
    return (pairs[-1][1] - pairs[0][1]) / (pairs[-1][0] - pairs[0][0])


def spins_by_leg(rows):
    """[(다리 이름, 돌기 s 또는 None)] -> 다리마다 합(같은 다리를 다시 보냈으면 더함). 한 번이라도 None이면 None."""
    out: dict[str, float | None] = {}
    for name, s in rows:
        prev = out.get(name, 0.0)
        out[name] = None if prev is None or s is None else prev + s
    return out


def spin_max(spins):
    """다리 최대. 다리가 없거나 잴 수 없는 다리가 있으면 None."""
    if not spins or any(v is None for v in spins.values()):
        return None
    return max(spins.values())


def disposition(row):
    """판을 남길지(keep) 버리고 다시 돌지(retry). 접촉 · 메모리 멈춤 · 감시 멈춤 판은 실시간 비와 상관없이 남긴다."""
    if row.get("contact") is not False or row.get("memstop") or row.get("watchstop"):
        return "keep"
    rtf = row.get("rtf")
    return "keep" if rtf is not None and rtf >= RTF_MIN else "retry"


# ---- 판 하나 ----
def analyze(run: Path) -> dict:
    A = _old()
    from fleet_core.coverage import FOOTPRINT
    cell = cell_of(run.name)
    c = CELLS[cell]
    res = {"run": run.name, "cell": cell}
    meta = (run / "run_meta.txt").read_text(encoding="utf-8") if (run / "run_meta.txt").exists() else ""
    res["memstop"] = (run / "MEMSTOP").exists()
    res["watchstop"] = (run / "WATCHSTOP").exists()
    res["criteria_sha256"] = CRITERIA_SHA256
    res["timeout_s_in_meta"] = "launch exit 124" in meta
    summ = run / "summary.json"
    res["monitor_pass"] = json.loads(summ.read_text(encoding="utf-8")).get("pass") if summ.exists() else None
    # 설정이 그 칸의 것인가: 판 도중 ros2 param get으로 읽은 값(시뮬 nav2 로그엔 INFO가 안 남는다), 관제 설정 사본
    live = (run / "params_live.txt").read_text(encoding="utf-8") if (run / "params_live.txt").exists() else ""
    tg, um = param_value(live, "target_gap"), param_value(live, "update_min_d")
    res["target_gap_live"], res["amcl_update_min_d_live"] = tg, um
    params = (run / "fleet_params.yaml").read_text(encoding="utf-8") if (run / "fleet_params.yaml").exists() else ""
    m = re.search(r"^clean_edge_gap_m:\s*([0-9.]+)", params, re.M)
    res["fleet_edge_gap_m"] = float(m.group(1)) if m else None
    res["setting_ok"] = (tg is not None and math.isclose(tg, c["gap_m"]) and um is not None
                         and math.isclose(um, AMCL_UPDATE_MIN_D) and res["fleet_edge_gap_m"] == c["gap_m"]
                         and "lidar_near_filter:=true" in meta)

    topics = ["/central/events", f"/{NS}/FollowWall/state", f"/{NS}/cmd_vel", f"/{NS}/sim/truth",
              f"/{NS}/scan", f"/{NS}/scan_gz"]
    bag = A.read_bag(run / "bag", topics)
    res["bag_counts"] = {t: len(v) for t, v in bag.items()}
    scans = bag[f"/{NS}/scan"]
    res["near_reads"] = sum(near_reads(m.ranges, m.range_min) for _, m in scans)
    res["filter_ok"] = bool(scans) and bool(bag[f"/{NS}/scan_gz"]) and res["near_reads"] == 0

    # 관제 기록: 갇힘, 바퀴 끝, 가장자리 끝
    rec = []
    with open(run / "fleet_record.jsonl", encoding="utf-8") as f:
        for line in f:
            try:
                rec.append(json.loads(line))
            except ValueError:
                pass
    ev = [r for r in rec if r.get("out") == "EventOut"]
    res["clean_stuck"] = sum(r["code"] == "CLEAN_STUCK" for r in ev)
    lap = next((r["detail"] for r in ev if r["code"] == "CLEAN_LAP_DONE"), "")
    edge = next((r["detail"] for r in ev if r["code"] == "CLEAN_EDGE_DONE"), "")
    res["lap_done"], res["edge_done"] = lap, edge
    res["lap_skipped_none"] = "skipped []" in lap
    res["edge_skipped_none"] = edge.endswith("skipped []")

    truth = [(t, mm.pose.pose.position.x, mm.pose.pose.position.y, A.yaw_of(mm.pose.pose.orientation))
             for t, mm in bag[f"/{NS}/sim/truth"]]
    # 실시간 비: 참 자세 header 시각 차 / 기록 시각 차(c2c4 rtf.py와 같은 셈)
    raw = bag[f"/{NS}/sim/truth"]
    res["rtf"] = rtf_of([(t, mm.header.stamp.sec + mm.header.stamp.nanosec * 1e-9) for t, mm in raw])
    # 접촉: 12-01 판 셈 그대로(바깥 벽, sim_shelves, 둘레 1 mm, 꼭짓점이 몸 안)
    import numpy as np
    wmin = smin = math.inf
    for _, x, y, yaw in truth:
        pts = np.array(A.body_pts(x, y, yaw))
        wmin = min(wmin, float(min((pts[:, 1] - A.Y0).min(), (A.Y1 - pts[:, 1]).min(),
                                   (pts[:, 0] - A.X0).min(), (A.X1 - pts[:, 0]).min())))
        co, si = math.cos(yaw), math.sin(yaw)
        poly = [(x + co * px - si * py, y + si * px + co * py) for px, py in FOOTPRINT]
        for r in A.SHELVES:
            if math.dist((x, y), ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2)) > 0.6:
                continue
            smin = min(smin, A.rect_gap(pts, r))
            if A.corner_inside(poly, r):
                smin = min(smin, 0.0)
    res["min_gap_outer_wall_m"] = wmin if truth else None
    res["min_gap_shelf_m"] = smin if truth and A.SHELVES else None
    res["contact"] = (not truth) or wmin <= 0.0 or smin <= 0.0

    clean = [(t, mm) for t, mm in bag["/central/events"] if mm.code.startswith("CLEAN")]
    legs = []
    for i, (t, mm) in enumerate(clean):
        if mm.code != "CLEAN_SENT":
            continue
        end = next((t2 for t2, m2 in clean[i + 1:] if m2.code in A.LEG_ENDS), t + 600)
        words = mm.detail.split(" ")
        legs.append((words[0], " ".join(words[:2]), t, end))
    res["edge_legs_sent"] = sorted({name for kind, name, *_ in legs if kind == "edge"})
    tt = np.array([p[0] for p in truth])

    def pose_at(t):
        k = int(np.searchsorted(tt, t)) - 1
        return truth[k] if k >= 0 else None

    def picked(x, y, yaw):
        gap, wall = A.wall_gap(x, y, yaw)
        along = yaw if wall in ("S", "N") else yaw - math.pi / 2
        ok = A.centre_wall(x, y) < c["pick_m"] and abs(math.sin(along)) < math.sin(math.radians(PICK_DEG))
        return ok, gap

    follow, lidar, seen_n, pick_n, spin_rows, far_n, far_nz = [], [], 0, 0, [], 0, 0
    states = bag[f"/{NS}/FollowWall/state"]
    for kind, name, a, b in legs:
        if kind == "edge":
            for _, x, y, yaw in (p for p in truth if a <= p[0] <= b):
                ok, gap = picked(x, y, yaw)
                if ok:
                    follow.append(gap)
            for t, st in A.within(states, a, b):
                p = pose_at(t)
                if p is None or not picked(*p[1:])[0]:
                    continue
                pick_n += 1
                if not st.wall_seen:
                    continue
                pr = protrusion((st.line_start.x, st.line_start.y), (st.line_end.x, st.line_end.y), FOOTPRINT)
                if pr is not None:
                    seen_n += 1
                    lidar.append(st.measured_dist - pr)
            cv = A.within(bag[f"/{NS}/cmd_vel"], a, b)
            # 다리 동안 cmd_vel 기록이 없으면 0 s가 아니라 잴 수 없음
            spin_rows.append((name, A.spin_time(cv, b) if cv else None))
        elif kind == "line":
            for t, st in A.within(states, a, b):
                p = pose_at(t)
                if p is not None and A.centre_wall(p[1], p[2]) > 0.2:
                    far_n += 1
                    far_nz += abs(st.applied_shift) > 1e-6
    lo, hi = c["band"]
    llo, lhi = c["lidar_band"]
    res["edge_truth_n"] = len(follow)
    res["edge_truth_in_band"] = ratio_in(follow, lo, hi)
    res["edge_truth_in_2_4cm"] = ratio_in(follow, 0.020, 0.040)
    res["edge_truth_in_3_5cm"] = ratio_in(follow, 0.030, 0.050)
    res["edge_truth_mm_p0_50_100"] = ([round(float(np.percentile(follow, q)) * 1000, 1) for q in (0, 50, 100)]
                                      if follow else None)
    res["edge_lidar_picked"] = pick_n
    res["edge_lidar_seen_frac"] = seen_n / pick_n if pick_n else None
    res["edge_lidar_in_band"] = ratio_in(lidar, llo, lhi)
    res["edge_lidar_mm_p0_50_100"] = ([round(float(np.percentile(lidar, q)) * 1000, 1) for q in (0, 50, 100)]
                                      if lidar else None)
    spins = spins_by_leg(spin_rows)
    res["edge_spin_s"] = {k: (None if v is None else round(v, 2)) for k, v in spins.items()}
    res["edge_spin_max_s"] = spin_max(spins)
    res["far_line_samples"] = far_n
    res["far_line_shift_nonzero_frac"] = far_nz / far_n if far_n else None
    return res


# ---- 판정 ----
def run_items(r: dict) -> dict:
    """판 하나의 항목별 통과(None은 잴 수 없음 = 못 채움). N 칸 기준, O 칸은 참고로 같은 셈."""
    def at_least(v, need):
        return v is not None and v >= need

    def at_most(v, cap):
        return v is not None and v <= cap

    return {
        "valid": bool(r.get("setting_ok")) and bool(r.get("filter_ok")) and not r.get("memstop")
                 and not r.get("watchstop") and r.get("criteria_sha256") == CRITERIA_SHA256
                 and at_least(r.get("rtf"), RTF_MIN),
        "2a": at_least(r.get("edge_truth_in_band"), GAP_RATIO),
        "2b": at_least(r.get("edge_lidar_seen_frac"), SEEN_MIN) and at_least(r.get("edge_lidar_in_band"), GAP_RATIO),
        "3": at_most(r.get("far_line_shift_nonzero_frac"), FAR_SHIFT_MAX),
        "4": at_most(r.get("edge_spin_max_s"), SPIN_MAX_S),
        "5": r.get("contact") is False,
        "lap": bool(r.get("monitor_pass")) and bool(r.get("lap_skipped_none")) and bool(r.get("edge_skipped_none"))
               and len(r.get("edge_legs_sent") or []) == EDGE_LEGS and at_most(r.get("clean_stuck"), STUCK_RUN_MAX),
    }


def judge(runs: list[dict]) -> dict:
    o = [r for r in runs if r["cell"] == "O"]
    n = [r for r in runs if r["cell"] == "N"]
    items = {k: all(run_items(r)[k] for r in n) if n else False for k in ("2a", "2b", "3", "4", "lap")}
    # 판 수: N 칸 5판, O 칸 1판 이상(O 칸은 5.4로 일찍 멈출 수 있다)
    # 같은 판이 두 번 들어가면 세지 않는다(서로 다른 판 이름 5개)
    items["runs"] = len(n) == N_RUNS and len({r["run"] for r in n}) == N_RUNS and bool(o)
    # 판이 맞는가 · 5: 모든 판(두 칸)
    items["valid"] = bool(runs) and all(run_items(r)["valid"] for r in runs)
    items["5"] = bool(runs) and all(run_items(r)["5"] for r in runs)
    # 1: 갇힘 판당 평균 N ≤ O(O 판이 없으면 못 채움)
    mean = lambda rs: sum(r["clean_stuck"] for r in rs) / len(rs)  # noqa: E731
    items["1"] = bool(o) and bool(n) and mean(n) <= mean(o)
    return {"n_runs": len(n), "o_runs": len(o), "items": items, "pass": all(items.values()),
            "criteria_sha256": CRITERIA_SHA256,
            "per_run": {r["run"]: run_items(r) for r in runs}}


def stop_after(runs: list[dict]) -> str:
    """5.4: 접촉이 한 판이라도 나면 'all'. 감시가 죽은 판(WATCHSTOP)이 한 판이라도 있어도 'all'.
    N 칸에서 같은 항목이 두 판 못 채우면 'all'. O 칸에서 같은 항목이 두 판 못 채우면 'O'(O 칸만 멈춤). 아니면 ''."""
    if any(r.get("contact") is not False or r.get("watchstop") for r in runs):
        return "all"
    for cell, out in (("N", "all"), ("O", "O")):
        fails: dict[str, int] = {}
        for r in runs:
            if r["cell"] != cell:
                continue
            for k, ok in run_items(r).items():
                if not ok:
                    fails[k] = fails.get(k, 0) + 1
        if any(v >= 2 for v in fails.values()):
            return out
    return ""


def _rows(path: Path) -> list[dict]:
    return [json.loads(ln) for ln in path.read_text(encoding="utf-8").splitlines() if ln.strip()]


def criteria_committed(data: bytes | None = None) -> bool:
    """기준 바이트(기본: 읽어 둔 것)가 HEAD에 커밋된 criteria_gap4.json과 같으면 True."""
    data = _CRIT_BYTES if data is None else data
    try:
        rel = subprocess.run(["git", "-C", str(HERE), "ls-files", "--full-name", "--error-unmatch", _CRIT_PATH.name],
                             capture_output=True, text=True, check=True).stdout.strip()
        head = subprocess.run(["git", "-C", str(HERE), "show", f"HEAD:{rel}"],
                              capture_output=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return False
    return head == data


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if not argv:
        print(__doc__)
        return 2
    # 기준은 커밋한 파일 값만: 다르면 셈도 판정도 하지 않는다
    if not criteria_committed():
        print(f"refusing: {_CRIT_PATH} differs from the committed file (HEAD)", file=sys.stderr)
        return 2
    cmd, rest = argv[0], argv[1:]
    if cmd == "run":
        for p in rest:
            print(json.dumps(analyze(Path(p)), ensure_ascii=False))
        return 0
    if cmd == "judge":
        print(json.dumps(judge(_rows(Path(rest[0]))), ensure_ascii=False, indent=1))
        return 0
    if cmd == "disposition":
        print(disposition(json.loads(rest[0])))
        return 0
    if cmd == "stop":
        print(stop_after(_rows(Path(rest[0]))))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main())
