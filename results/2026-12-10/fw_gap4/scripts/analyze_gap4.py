"""12-10 FollowWall 목표 틈 비교 Gazebo 판의 셈과 판정(계획서 docs/follow_wall_gap4_plan_2026-12-10.md 5절).

  python3 analyze_gap4.py [--corner] run <판 폴더>...        판마다 한 줄 JSON(판 폴더 이름 끝이 _<칸>)
  python3 analyze_gap4.py [--corner] judge <analysis.jsonl>  5절 판정
  python3 analyze_gap4.py [--corner] stop <analysis.jsonl>   5.4절 일찍 멈춤: 'all', 'O' 또는 빈 줄을 찍는다
  python3 analyze_gap4.py [--corner] disposition '<한 줄 JSON>'  'keep' 또는 'retry'(실시간 비 재시도)

--corner: 8절 모서리 원호 판(칸 O · N2, 기준 criteria_gap4_corner.json).
없으면 12-10 판(칸 O · N, criteria_gap4.json).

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

# ---- 기준 값: 커밋한 기준 파일(5절 criteria_gap4.json, 8.4절 criteria_gap4_corner.json)에서만 읽는다 ----
# 한 번 읽은 바이트로 해시와 값을 같이 만든다. 명령 줄 실행은 이 바이트가 HEAD의 커밋 내용과 같을 때만 한다
CRITERIA_FILES = {"gap4": "criteria_gap4.json", "corner": "criteria_gap4_corner.json"}


def use_criteria(name: str) -> None:
    """기준 파일을 고른다(모듈 값을 모두 그 파일 값으로). 고를 수 있는 것은 CRITERIA_FILES의 둘뿐."""
    global _CRIT_PATH, _CRIT_BYTES, CRITERIA_SHA256, CRIT, CELLS, JUDGED, PICK_DEG, GAP_RATIO, SEEN_MIN
    global FAR_SHIFT_MAX, SPIN_MAX_S, STUCK_RUN_MAX, EDGE_LEGS, NEAR_READ_MIN, RTF_MIN, N_RUNS
    global AMCL_UPDATE_MIN_D
    _CRIT_PATH = HERE / CRITERIA_FILES[name]
    _CRIT_BYTES = _CRIT_PATH.read_bytes()
    CRITERIA_SHA256 = hashlib.sha256(_CRIT_BYTES).hexdigest()
    CRIT = json.loads(_CRIT_BYTES.decode("utf-8"))
    # 칸: 띠(참 자세), 라이다 띠(보수적 셈), 표본 고르기(몸 중심–벽), 관제 틈 = FollowWall target_gap,
    # 모서리 원호 반지름(corner_m, 8.4절 파일에만 있음)
    CELLS = {k: {"band": tuple(v["band"]), "lidar_band": tuple(v["lidar_band"]), "pick_m": v["pick_m"],
                 "gap_m": v["gap_m"], **({"corner_m": v["corner_m"]} if "corner_m" in v else {})}
             for k, v in CRIT["cells"].items()}
    # 판정하는 칸: O(견줄 값)가 아닌 칸 하나(12-10 N, 8절 N2)
    others = [k for k in CELLS if k != "O"]
    if "O" not in CELLS or len(others) != 1:
        raise ValueError(f"{_CRIT_PATH.name}: cells must be O and one judged cell, got {list(CELLS)}")
    JUDGED = others[0]
    PICK_DEG = CRIT["pick_deg"]
    GAP_RATIO = CRIT["gap_ratio"]
    SEEN_MIN = CRIT["seen_min"]
    FAR_SHIFT_MAX = CRIT["far_shift_max"]
    SPIN_MAX_S = CRIT["spin_max_s"]
    STUCK_RUN_MAX = CRIT["stuck_run_max"]
    EDGE_LEGS = CRIT["edge_legs"]
    NEAR_READ_MIN = CRIT["near_read_min"]  # 필터를 켜면 /pode3/scan에 range_min 이상 이 값 미만인 값이 없어야 한다
    RTF_MIN = CRIT["rtf_min"]
    N_RUNS = CRIT["n_runs"]  # 판정 칸 유효 판 수(모자라면 못 채움)
    AMCL_UPDATE_MIN_D = CRIT["amcl_update_min_d"]  # 두 칸 모두 amcl 후보


use_criteria("gap4")
NS = "pode3"
LEG2 = "edge 2"  # 벽-벽 안쪽 모서리(남동쪽)를 지나는 가장자리 다리(8.1절)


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
    m = re.search(r"_([A-Z][0-9]?)$", run_name)
    if not m or m.group(1) not in CELLS:
        raise ValueError(f"run folder must end with _<cell> of {sorted(CELLS)}: {run_name}")
    return m.group(1)


def fleet_setting(params_text: str):
    """판 폴더 관제 설정 사본에서 (clean_edge_gap_m, clean_edge_corner_radius_m).
    틈이 없으면 None, 모서리 키가 없으면 0(키 없는 옛 파일은 0으로 읽힌다).
    관제처럼 YAML로 읽는다('+0.12'도 0.12). 키가 있는데 숫자가 아니거나 파일을 못 읽으면 None이다."""
    import yaml  # 관제(fleet_core)와 같은 읽기
    try:
        data = yaml.safe_load(params_text)
    except yaml.YAMLError:
        return (None, None)
    data = {} if data is None else data
    if not isinstance(data, dict):
        return (None, None)

    def number(key: str, missing):
        if key not in data:
            return missing
        v = data[key]
        return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None

    return (number("clean_edge_gap_m", None), number("clean_edge_corner_radius_m", 0.0))


def setting_matches(c: dict, target_gap, update_min_d, fleet_gap, fleet_corner, meta: str) -> bool:
    """판이 그 칸의 설정으로 돌았나: 판 도중 읽은 FollowWall 목표 틈 · AMCL update_min_d, 관제 설정 사본의 틈,
    필터 켬. 칸에 corner_m이 있으면(8.4절) 관제 설정 사본의 모서리 반지름도 같아야 한다."""
    ok = (target_gap is not None and math.isclose(target_gap, c["gap_m"]) and update_min_d is not None
          and math.isclose(update_min_d, AMCL_UPDATE_MIN_D) and fleet_gap == c["gap_m"]
          and "lidar_near_filter:=true" in meta)
    if "corner_m" in c:
        ok = ok and fleet_corner is not None and math.isclose(fleet_corner, c["corner_m"], abs_tol=1e-9)
    return ok


def leg2_east(samples, band, lidar_band) -> dict:
    """적기만 하는 값(8.4절): 2번 다리 동쪽 벽 2b 표본의 수, 띠 안 비율(참 · 라이다), 참 틈 최솟값.
    samples: [(다리 이름, 벽, 참 틈, 라이다 틈)]"""
    east = [(tg, lg) for leg, wall, tg, lg in samples if leg == LEG2 and wall == "E"]
    return {"n": len(east), "truth_in_band": ratio_in([tg for tg, _ in east], *band),
            "lidar_in_band": ratio_in([lg for _, lg in east], *lidar_band),
            "truth_min_m": min((tg for tg, _ in east), default=None)}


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
    res["fleet_edge_gap_m"], res["fleet_edge_corner_m"] = fleet_setting(params)
    res["setting_ok"] = setting_matches(c, tg, um, res["fleet_edge_gap_m"], res["fleet_edge_corner_m"], meta)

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
    lidar_samples = []  # (다리, 벽, 참 틈, 라이다 틈): 적기만 하는 2번 다리 동쪽 벽 값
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
                    tgap, wall = A.wall_gap(*p[1:])
                    lidar_samples.append((name, wall, tgap, st.measured_dist - pr))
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
    res["leg2_east"] = leg2_east(lidar_samples, c["band"], c["lidar_band"])
    res["far_line_samples"] = far_n
    res["far_line_shift_nonzero_frac"] = far_nz / far_n if far_n else None
    return res


# ---- 판정 ----
def run_items(r: dict) -> dict:
    """판 하나의 항목별 통과(None은 잴 수 없음 = 못 채움). 판정 칸 기준, O 칸은 참고로 같은 셈."""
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
    n = [r for r in runs if r["cell"] == JUDGED]
    items = {k: all(run_items(r)[k] for r in n) if n else False for k in ("2a", "2b", "3", "4", "lap")}
    # 판 수: 판정 칸(N · N2) 5판, O 칸 1판 이상(O 칸은 5.4로 일찍 멈출 수 있다)
    # 같은 판이 두 번 들어가면 세지 않는다(서로 다른 판 이름 5개)
    items["runs"] = len(n) == N_RUNS and len({r["run"] for r in n}) == N_RUNS and bool(o)
    # 판이 맞는가 · 5: 모든 판(두 칸)
    items["valid"] = bool(runs) and all(run_items(r)["valid"] for r in runs)
    items["5"] = bool(runs) and all(run_items(r)["5"] for r in runs)
    # 1: 갇힘 판당 평균 N ≤ O(O 판이 없으면 못 채움)
    mean = lambda rs: sum(r["clean_stuck"] for r in rs) / len(rs)  # noqa: E731
    items["1"] = bool(o) and bool(n) and mean(n) <= mean(o)
    return {"n_runs": len(n), "o_runs": len(o), "items": items, "pass": all(items.values()),
            "judged_cell": JUDGED, "criteria_sha256": CRITERIA_SHA256,
            "per_run": {r["run"]: run_items(r) for r in runs}}


def stop_after(runs: list[dict]) -> str:
    """5.4: 접촉이 한 판이라도 나면 'all'. 감시가 죽은 판(WATCHSTOP)이 한 판이라도 있어도 'all'.
    N 칸에서 같은 항목이 두 판 못 채우면 'all'. O 칸에서 같은 항목이 두 판 못 채우면 'O'(O 칸만 멈춤). 아니면 ''."""
    if any(r.get("contact") is not False or r.get("watchstop") for r in runs):
        return "all"
    for cell, out in ((JUDGED, "all"), ("O", "O")):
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


def git_cmd(worktree: Path, mnt: str = "/mnt") -> list[str]:
    """작업 트리의 git 명령 앞부분. 윈도에서 만든 작업 트리(.git 파일의 gitdir가 X:/...)를 WSL에서 읽을 때는
    /mnt/x/... 로 바꾼 --git-dir와 --work-tree를 준다(env_gap4.sh의 rgit과 같은 규칙)."""
    dot = worktree / ".git"
    if dot.is_file():
        m = re.match(r"gitdir: ([A-Za-z]):[/\\](.*)", dot.read_text(encoding="utf-8").strip())
        if m and Path(mnt, m.group(1).lower()).is_dir():
            gitdir = f"{mnt}/{m.group(1).lower()}/" + m.group(2).replace("\\", "/")
            return ["git", f"--git-dir={gitdir}", f"--work-tree={worktree}", "-C", str(worktree)]
    return ["git", "-C", str(worktree)]


def criteria_committed(data: bytes | None = None) -> bool:
    """기준 바이트(기본: 읽어 둔 것)가 HEAD에 커밋된 기준 파일과 같으면 True."""
    data = _CRIT_BYTES if data is None else data
    git = git_cmd(REPO)
    try:
        rel = subprocess.run([*git, "ls-files", "--full-name", "--error-unmatch", str(_CRIT_PATH)],
                             capture_output=True, text=True, check=True).stdout.strip()
        head = subprocess.run([*git, "show", f"HEAD:{rel}"], capture_output=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return False
    return head == data


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "--corner":
        use_criteria("corner")
        argv = argv[1:]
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
