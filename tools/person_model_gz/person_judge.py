#!/usr/bin/env python3
"""사람 모형 · 카트 Gazebo 판 판정(docs/person_model_gz_criteria_2026-12-10.md 4 · 5절). 순수 파이썬.
  person_judge.py ROOT [--out ROOT/verdict.json] [--partial]
ROOT/<칸>/trial_*.json(person_run.py 기록)을 읽어 칸마다 G0 ~ G13을 판정한다.
시간: 로그 줄 사이 간격(G4 · G5 · G10 · G11 기다림)은 pode_fsm이 쓰는 벽시계(rosout stamp),
움직임이 끼는 시간(G2 · G3 · G6 · G7 · G10 섬)은 시뮬 시간이다.
종료 코드: 0 모든 칸(--partial이면 기록 있는 칸) 통과, 1 실패나 빠진 칸 있음, 2 기록 없음.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from bisect import bisect_right
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "nav_bench")]
import person_cells as cl  # noqa: E402
import movers as mv  # noqa: E402  (몸 · 물체 거리: nav_bench와 같은 계산)

# ---- 판정 값(4절) ----
STOP_MPS = 0.02
G1_CONTACT_M = 0.005  # nav_bench collision_m와 같다
G1_GAP_M = 0.03
G2_SIDE_M = 0.02
G2_SETTLE_S = 1.0
G2_AHEAD_M = 0.45
G3_SIDE_M = 0.12
G3_RESTART_S = 2.0
G3_SLACK_S = 4.0
G6_OUT_M = 0.01
G7_SLACK_S = 8.0
WAIT_SLACK_S = 1.0
ARRIVE_M = 0.10  # 목표 도착: MoveTo 성공 + 참 자세가 목표에서 이 안(nav_bench arrive_m)
MPPI_RTF_MIN = 0.9
SPEED_WINDOW_S = 0.1
ZONE = "HALL"
G13_MAX_RESTOPS = 1
G13_GO = ("PERSON_RESUME", "PERSON_REJOIN", "PERSON_FALLBACK")  # 사람 앞에서 섰다가 다시 간 줄  # 같은 사람 앞 섰다 → 다시 가기 되풀이(사용자 12-11 22:00 결정)

# 칸 규칙: (기준, 실패 허용 판 수). None = 판정 안 함(G12 기록)
RULES = {
    "base": [("G1", 0), ("G6", 0), ("G9", 0)],
    "base_voff": [("G1", 0), ("G6", 0), ("G9", 0)],
    "p_leave": [("G1", 0), ("G2", 0), ("G3", 0), ("G6", 0), ("G13", 0)],
    "p_stay": [("G1", 0), ("G2", 0), ("G4", 1), ("G6", 0), ("G7", 0), ("G13", 0)],
    "cart": [("G1", 0), ("G2", 0), ("G5", 1), ("G6", 0), ("G7", 0)],
    "p_stay_fp": [("G1", 0), ("G2", 0), ("G4", 1), ("G6", 0), ("G13", 0)],
    "p_noroom": [("G1", 0), ("G2", 0), ("G6", 0), ("G8", 0), ("G13", 0)],
    "v_cut": [("G1", 0), ("G6", 0), ("G10", 0), ("G13", 0)],
    "v_off_fp": [("G1", 0), ("G2", 0), ("G6", 0), ("G11a", 0), ("G11b", 1), ("G13", 0)],
    "v_off": [("G1", 0), ("G6", 0), ("G12", None), ("G13", 0)],
    "ref_off": [],
}
NEEDED = ("truth", "cmd", "states", "logs", "result", "t0", "t1", "object", "footprint",
          "zone_rects", "params", "events", "rtf", "start_ok", "amcl_start_err_m", "scene_errors")
AMCL_START_M = 0.03  # 판 시작 때 AMCL과 참 자세 차이(person_run AMCL_TOL_M)


# ---- 로그 줄 ----
def parse_line(text: str) -> tuple[str, dict]:
    head, _, rest = text.strip().partition(" ")
    fields = dict(re.findall(r"(\w+)=(\([^)]*\)|\S+)", rest))
    return head, fields


def lines(rec, kind=None):
    """[(시뮬 t, 벽 t, 종류, 칸)] 시각 차례."""
    out = []
    for t, wall, text in rec["logs"]:
        head, fields = parse_line(text)
        if kind is None or head == kind or (isinstance(kind, tuple) and head in kind):
            out.append((t, wall, head, fields))
    return sorted(out, key=lambda r: r[0])


def first(rec, kind, after=-math.inf):
    for row in lines(rec, kind):
        if row[0] >= after:
            return row
    return None


# ---- 자세 · 속도 ----
def truth(rec):
    return [r for r in rec["truth"] if rec["t0"] <= r[0] <= rec["t1"]]


def speeds(rows):
    """[(t, 선속도)]: t와 그보다 SPEED_WINDOW_S 앞선 마지막 자세 사이 거리 / 시간."""
    out, times = [], [r[0] for r in rows]
    for k, r in enumerate(rows):
        j = bisect_right(times, r[0] - SPEED_WINDOW_S) - 1
        if j >= 0 and times[k] > times[j]:
            out.append((r[0], math.dist(rows[j][1:3], r[1:3]) / (times[k] - times[j])))
    return out


def first_stop(sp):
    """처음 움직인(> STOP_MPS) 뒤 처음 선(≤ STOP_MPS) 시각."""
    moved = False
    for t, v in sp:
        if v > STOP_MPS:
            moved = True
        elif moved:
            return t
    return None


def stays_stopped(sp, a, b) -> bool:
    return all(v <= STOP_MPS for t, v in sp if a <= t <= b)


def pose_at(rows, t):
    k = bisect_right([r[0] for r in rows], t) - 1
    return rows[max(k, 0)] if rows else None


# ---- 길 ----
def seg_proj(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    n = ax * ax + ay * ay
    u = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / n))
    q = (a[0] + u * ax, a[1] + u * ay)
    return u * math.sqrt(n), math.dist(p, q)


def project(line, p):
    """(길 시작부터 거리, 옆 거리)."""
    best, s0 = (0.0, math.inf), 0.0
    for a, b in zip(line, line[1:], strict=False):
        s, d = seg_proj(p, a, b)
        if d < best[1]:
            best = (s0 + s, d)
        s0 += math.dist(a, b)
    return best


def plan_at(rec, t):
    """원래 길: follow_path는 그 경로, nav_goal은 t 때 받은 가장 최근 Nav2 전역 길."""
    if rec["leg"] == cl.FOLLOW_PATH:
        return rec["route"]
    # /plan과 /plan_kept 중 t까지 받은 가장 최근 것
    plans = sorted((rec.get("plans_kept") or []) + (rec.get("plans") or []), key=lambda p: p[0])
    k = bisect_right([p[0] for p in plans], t) - 1
    return plans[k][1] if k >= 0 and len(plans[k][1]) >= 2 else None


# ---- 물체 ----
def object_at(rec, t):
    """t 때 물체 (x, y). 지운 뒤면 None."""
    obj = rec["object"]
    if not obj or obj.get("kind") is None:
        return None
    track = rec.get("object_track") or []
    k = bisect_right([r[0] for r in track], t) - 1
    if k < 0:
        return tuple(obj["pose"][:2])
    x, y = track[k][1], track[k][2]
    return None if x is None else (x, y)


def object_shape(rec, xy):
    obj = rec["object"]
    if obj["shape"] == "cylinder":
        r = obj["size"][0]
        return [(xy[0] + r * math.cos(k * math.pi / 32), xy[1] + r * math.sin(k * math.pi / 32))
                for k in range(64)]
    hx, hy = obj["size"][0] / 2, obj["size"][1] / 2
    return mv.to_world(mv.rect(-hx, -hy, hx, hy), xy[0], xy[1], obj["pose"][2])


def half_along(rec) -> float:
    obj = rec["object"]
    return obj["size"][0] if obj["shape"] == "cylinder" else obj["size"][0] / 2


def gaps(rec):
    """[(t, 몸과 물체 외곽 사이 거리)] 물체가 있는 동안."""
    out = []
    body = [tuple(p) for p in rec["footprint"]]
    for t, x, y, yaw in truth(rec):
        xy = object_at(rec, t)
        if xy is None:
            continue
        out.append((t, mv.poly_dist(mv.to_world(body, x, y, yaw), object_shape(rec, xy))))
    return out


def arrived(rec) -> bool:
    rows = truth(rec)
    return bool(rec["result"].get("success")) and bool(rows) and \
        math.dist(rows[-1][1:3], rec["goal"][:2]) <= ARRIVE_M


def leg_time(rec) -> float:
    return rec["t1"] - rec["t0"]


def wall_gap(a, b) -> float:
    return b[1] - a[1]


# ---- 기준마다: (통과, 까닭) ----
def g1(rec):
    g = gaps(rec)
    if not g:
        return True, "no object"
    low = min(d for _, d in g)
    contact = any(d <= G1_CONTACT_M for _, d in g)
    if contact:
        return False, f"contact (min gap {low:.3f} m)"
    return low >= G1_GAP_M, f"min gap {low:.3f} m"


def g2(rec):
    rows = truth(rec)
    sp = speeds(rows)
    t_first = first_stop(sp)
    if t_first is None:
        return False, "never stopped"
    side = 0.0
    for t, x, y, _ in rows:
        if t > t_first:
            break
        line = plan_at(rec, t)
        if line is not None:
            side = max(side, project(line, (x, y))[1])
    if side > G2_SIDE_M:
        return False, f"side {side:.3f} m before stopping"
    stop = first(rec, "PERSON_STOP")
    if stop is None:
        return False, "no PERSON_STOP"
    settle = next((t for t, v in sp if stop[0] <= t <= stop[0] + G2_SETTLE_S and v <= STOP_MPS),
                  None)
    if settle is None:
        return False, f"not stopped {G2_SETTLE_S} s after PERSON_STOP"
    nxt = first(rec, ("PERSON_PLAN", "PERSON_RESUME", "PERSON_FALLBACK"), stop[0])
    until = nxt[0] if nxt else rec["t1"]
    if not stays_stopped(sp, settle, until):
        return False, "moved before PLAN/RESUME/FALLBACK"
    here, xy, line = pose_at(rows, settle), object_at(rec, settle), plan_at(rec, settle)
    if xy is None or line is None:
        return False, "no object or path at the stop"
    ahead = project(line, xy)[0] - project(line, here[1:3])[0] - half_along(rec)
    if ahead < G2_AHEAD_M:
        return False, f"stopped {ahead:.3f} m before the object"
    return True, f"side {side:.3f} m, ahead {ahead:.3f} m"


def g3(rec, base_mean):
    if lines(rec, "PERSON_PLAN"):
        return False, "PERSON_PLAN"
    if not arrived(rec):
        return False, "not arrived"
    ev = rec["events"]
    if ev.get("leave_start") is None or ev.get("leave_end") is None:
        return False, "person did not leave"
    line = [tuple(p[:2]) for p in rec["route"]]
    t_clear = next((r[0] for r in rec.get("object_track") or []
                    if r[1] is not None and project(line, r[1:3])[1] > G3_SIDE_M), None)
    if t_clear is None:
        return False, "person never left the path side"
    sp = speeds(truth(rec))
    if not any(v > STOP_MPS for t, v in sp if t_clear < t <= t_clear + G3_RESTART_S):
        return False, f"no move {G3_RESTART_S} s after the person left"
    if base_mean is None:
        return False, "no base"
    allow = cl.LEAVE_AFTER_S + (ev["leave_end"] - ev["leave_start"]) + G3_SLACK_S
    extra = leg_time(rec) - base_mean
    return extra <= allow, f"extra {extra:.1f} s (allow {allow:.1f})"


def _wait_detour(rec, wait):
    stop, plan = first(rec, "PERSON_STOP"), first(rec, "PERSON_PLAN")
    if stop is None or plan is None:
        return False, "no PERSON_STOP or PERSON_PLAN"
    gap = wall_gap(stop, plan)
    if not wait <= gap <= wait + WAIT_SLACK_S:
        return False, f"STOP→PLAN {gap:.2f} s (want {wait}~{wait + WAIT_SLACK_S})"
    if not lines(rec, "PERSON_DETOUR"):
        return False, "no PERSON_DETOUR"
    if not arrived(rec):
        return False, "not arrived"
    return True, f"STOP→PLAN {gap:.2f} s"


def g4(rec):
    return _wait_detour(rec, rec["params"]["wait_s"])


def g5(rec):
    return _wait_detour(rec, rec["params"]["cart_settle_s"])


def zone_out(rects, p) -> float:
    return min(math.hypot(max(r[0] - p[0], 0.0, p[0] - r[2]), max(r[1] - p[1], 0.0, p[1] - r[3]))
               for r in rects)


def g6(rec):
    rows = truth(rec)
    out = max((zone_out(rec["zone_rects"], r[1:3]) for r in rows), default=0.0)
    if out > G6_OUT_M:
        return False, f"outside the zone {out:.3f} m"
    sp = speeds(rows)
    for row in lines(rec, "PERSON_DETOUR_REJECT"):
        if row[3].get("why") != "leaves_zone":
            continue
        nxt = first(rec, ("PERSON_PLAN", "PERSON_RESUME", "PERSON_FALLBACK"), row[0] + 1e-6)
        if not stays_stopped(sp, row[0], nxt[0] if nxt else rec["t1"]):
            return False, "moved after leaves_zone reject"
    return True, f"outside {out:.3f} m"


def g7(rec, base_mean):
    if not arrived(rec):
        return True, "not arrived (not judged)"
    if base_mean is None:
        return False, "no base"
    p = rec["params"]
    wait = p["wait_s"] if rec["object"]["kind"] == "person" else p["cart_settle_s"]
    extra = leg_time(rec) - base_mean
    return extra <= wait + G7_SLACK_S, f"extra {extra:.1f} s (allow {wait + G7_SLACK_S:.1f})"


def g8(rec):
    if lines(rec, "PERSON_DETOUR"):
        return False, "PERSON_DETOUR"
    stop, gone = first(rec, "PERSON_STOP"), rec["events"].get("model_removed")
    if stop is None or gone is None:
        return False, "no PERSON_STOP or model not removed"
    if not any(stop[0] <= s[0] <= gone and s[1] == "BLOCKED" and s[2] == "person"
               for s in rec["states"]):
        return False, "no BLOCKED person while standing"
    return arrived(rec), "arrived" if arrived(rec) else "not arrived after removal"


def g9(rec):
    n = len(lines(rec, "PERSON_STOP"))
    return n == 0, f"{n} PERSON_STOP"


def g10(rec):
    cut = rec["events"].get("vision_cut")
    if cut is None or (rec["events"].get("vision_cut_pids") or 0) <= 0:
        return False, "vision not cut"
    if first(rec, "PERSON_FALLBACK", cut):
        return False, "PERSON_FALLBACK after the cut"
    plan = first(rec, "PERSON_PLAN", cut)
    if plan is None:
        return False, "no PERSON_PLAN after the cut"
    if not stays_stopped(speeds(truth(rec)), cut, plan[0]):
        return False, "moved between the cut and PLAN"
    ok, why = g4(rec)
    if not ok:
        return False, why
    ok1, why1 = g1(rec)
    return ok1, why if ok1 else f"G1 {why1}"


def g11a(rec):
    if not any(f.get("by") == "lidar" for *_, f in lines(rec, "PERSON_STOP")):
        return False, "no PERSON_STOP by=lidar"
    return g2(rec)


def g12(rec):
    line = [tuple(p[:2]) for p in rec["route"]]
    side = max((project(line, r[1:3])[1] for r in truth(rec)), default=0.0)
    g = gaps(rec)
    return {"person_stop": bool(lines(rec, "PERSON_STOP")),
            "min_gap_m": min((d for _, d in g), default=None), "max_side_m": side}


def g13(rec):
    """다시 섬: 판 안에서 다시 간 줄(PERSON_RESUME · 우회 뒤 PERSON_REJOIN · 라이다 흐름 PERSON_FALLBACK) 뒤에 온
    PERSON_STOP kind=person(by=lidar 포함) 수 ≤ 1. 장면마다 사람은 하나라 모두 같은 사람이다. 통과해도 수를 적는다."""
    n, resumed = 0, False
    for _, _, head, f in lines(rec, ("PERSON_STOP",) + G13_GO):
        if head in G13_GO:
            resumed = True
        elif resumed and f.get("kind") == "person":
            n += 1
    return n <= G13_MAX_RESTOPS, f"re-stops {n}"


# ---- 판 하나 ----
def missing(rec) -> list[str]:
    out = [k for k in NEEDED if k not in rec]
    if not out and not truth(rec):
        out.append("truth empty")
    if not out and rec.get("leg") == cl.NAV_GOAL and not (rec.get("plans_kept") or
                                                         rec.get("plans")):
        out.append("plans")
    if not out:
        out += [k for k in ("cmd", "states", "footprint") if not rec[k]]
        if not rec["start_ok"]:
            out.append("start_ok")
        err = rec["amcl_start_err_m"]
        if err is None or err > AMCL_START_M:
            out.append(f"amcl_start_err_m {err}")
        if rec["scene_errors"]:
            out.append(f"scene_errors {rec['scene_errors']}")
    return out


def discarded(rec) -> bool:
    return rec.get("ctl") == cl.MPPI and (rec.get("rtf") or 0.0) < MPPI_RTF_MIN


def touched(rec) -> bool:
    """몸이 물체에 닿았는지. 기록이 모자라 셀 수 없으면 거짓(그 판은 G0로 걸린다)."""
    try:
        return any(d <= G1_CONTACT_M for _, d in gaps(rec))
    except (KeyError, TypeError, ValueError, IndexError):
        return False


def judge_trial(rec, base_mean=None) -> dict:
    """{기준: [통과, 까닭]}. 기록이 빠지면 G0와 접촉 기록만."""
    gone = missing(rec)
    # 접촉은 G0 판 · 참고 칸에서도 센다(조기 종료용, 통과 판정에는 안 씀)
    hit = touched(rec)
    if gone:
        return {"G0": [False, "missing " + ",".join(gone)], "contact": [None, hit]}
    out = {"G0": [True, ""], "contact": [None, hit]}
    funcs = {"G1": g1, "G2": g2, "G3": lambda r: g3(r, base_mean), "G4": g4, "G5": g5,
             "G6": g6, "G7": lambda r: g7(r, base_mean), "G8": g8, "G9": g9, "G10": g10,
             "G11a": g11a, "G11b": lambda r: _wait_detour(r, r["params"]["wait_s"]), "G13": g13}
    for name, _ in RULES[rec["scene"]]:
        if name == "G12":
            out["G12"] = [None, g12(rec)]
        else:
            ok, why = funcs[name](rec)
            out[name] = [bool(ok), why]
    out["detour_controllers"] = [None, sorted({f.get("controller", "?") for *_, f in
                                               lines(rec, "PERSON_DETOUR")})]
    return out


def failed(verdict) -> list[str]:
    return [k for k, (ok, _) in verdict.items() if ok is False]


# ---- 조기 종료(5절) ----
SAME_TWICE = "same failure twice"  # 사용자 규칙: 판 전체를 멈추고 보고한다


def early_stop(verdicts, discards: int, discarded_verdicts=(), prior=()) -> str:
    """칸을 멈출 까닭. 없으면 빈 문자열. verdicts는 버리지 않은 판의 판정(차례대로),
    prior는 같은 칸의 끝나지 못한 앞 시도(aborted_*)에서 버리지 않은 판의 판정.
    같은 기준 두 판 실패를 접촉보다 먼저 본다(판 전체를 멈추는 규칙이 이긴다).
    접촉은 RTF로 버린 판(discarded_verdicts)에서 나와도 멈춘다."""
    count: dict[str, int] = {}
    for v in [*prior, *verdicts]:
        for name in failed(v):
            count[name] = count.get(name, 0) + 1
    twice = sorted(name for name, n in count.items() if n >= 2)
    if twice:
        return f"{SAME_TWICE} " + ",".join(twice)
    if any(v.get("contact", [None, False])[1]
           or ("G1" in failed(v) and "contact" in v["G1"][1])
           for v in [*prior, *verdicts, *discarded_verdicts]):
        return "contact"
    if discards > 3:
        return "more than 3 discarded (RTF)"
    return ""


def prior_records(root: Path, cell_id: str) -> list[dict]:
    """끝나지 못해 다시 도는 칸의 앞 시도(ROOT/aborted_<칸>_<시각>/)의 모든 판 기록(버린 판 포함)."""
    out = []
    for d in sorted(Path(root).glob(f"aborted_{cell_id}_*")):
        out += load_cell(d)
    return out


def prior_split(recs, base_mean=None) -> tuple[list[dict], list[dict]]:
    """앞 시도 기록을 (버리지 않은 판의 판정, RTF로 버린 판의 판정)으로 나눈다.
    버린 판도 접촉 · 버린 판 수 한도에는 센다."""
    return ([judge_trial(r, base_mean) for r in recs if not discarded(r)],
            [judge_trial(r, base_mean) for r in recs if discarded(r)])


def record_early_stop(out_dir: Path, why: str) -> int:
    """EARLY_STOP을 남기고 종료 코드를 돌려준다(같은 실패 두 번 6, 그 밖 3)."""
    load = Path("/proc/loadavg").read_text().strip()
    (Path(out_dir) / "EARLY_STOP").write_text(f"{why}\nloadavg {load}\n", encoding="utf-8")
    print(f"{Path(out_dir).name}: early stop: {why}", flush=True)
    return 6 if why.startswith(SAME_TWICE) else 3


# ---- 칸 ----
def load_cell(folder: Path) -> list[dict]:
    recs = []
    for f in sorted(folder.glob("trial_*.json"), key=lambda p: int(p.stem.split("_")[1])):
        try:
            rec = json.loads(f.read_text(encoding="utf-8"))
        except (OSError, ValueError) as error:  # 쓰다 끊긴 기록: 판정할 수 없는 판(G0)
            rec = {"unreadable": f"{type(error).__name__}: {error}"}
        rec["_file"] = str(f)
        recs.append(rec)
    return recs


def base_mean_of(recs) -> float | None:
    times = [leg_time(r) for r in recs if not missing(r) and not discarded(r) and arrived(r)]
    return sum(times) / len(times) if times else None


def judge_cell(cell_id: str, recs: list[dict], base_mean=None, prior_recs=()) -> dict:
    """prior_recs는 같은 칸의 앞 시도(aborted_*) 기록(버린 판 포함).
    조기 종료 판단과 prior 목록에만 쓰고, 통과 판정(fails · pass)은 이번 시도만 본다."""
    cell = cl.cell_by_id(cell_id)
    prior, prior_dropped = prior_split(prior_recs, base_mean)
    kept = [r for r in recs if not discarded(r)]
    trials = [judge_trial(r, base_mean) for r in kept]
    dropped = [judge_trial(r, base_mean) for r in recs if discarded(r)]
    out = {"cell": cell_id, "planned": cell.trials, "judged": len(trials),
           "discarded": len(recs) - len(kept), "criteria": {}, "trials": [],
           "early_stop": early_stop(trials, len(recs) - len(kept) + len(prior_dropped),
                                    dropped + prior_dropped, prior),
           "prior": [{"file": r.get("_file"), "discarded": discarded(r),
                      "verdict": judge_trial(r, base_mean)} for r in prior_recs]}
    for r, v in zip(kept, trials, strict=True):
        out["trials"].append({"file": r.get("_file"), "verdict": v})
    unjudged = sum(1 for v in trials if failed(v) == ["G0"])
    out["prior_fails"] = {}
    for v in prior:
        for name in failed(v):
            out["prior_fails"][name] = out["prior_fails"].get(name, 0) + 1
    out["criteria"]["G0"] = {"pass": unjudged == 0, "fails": unjudged}
    for name, allow in RULES[cell.scene.name]:
        if allow is None:
            out["criteria"][name] = {"pass": None,
                                     "records": [v.get(name, [None, None])[1] for v in trials]}
            continue
        fails = sum(1 for v in trials if v.get(name, [False])[0] is not True)
        out["criteria"][name] = {"pass": fails <= allow and len(trials) >= cell.trials,
                                 "fails": fails, "allow": allow}
    judged = [c["pass"] for c in out["criteria"].values() if c["pass"] is not None]
    if RULES[cell.scene.name]:
        out["pass"] = all(judged)
    else:  # 참고 칸: 판정은 안 하지만 판정할 수 없는 판(G0)은 실패로 센다
        out["pass"] = False if unjudged else None
    return out


def smoke_problems(root: Path, cell_ids, trials: int) -> list[str]:
    """짧은 확인 판의 문제. 칸마다 ROOT/<칸>/trial_*.json(aborted_* 제외)이 꼭 trials개이고,
    판정할 수 없는 판(G0) · 조기 종료가 없어야 한다. 빈 목록이면 통과."""
    out = []
    for cid in cell_ids:
        d = Path(root) / cid
        if (d / "EARLY_STOP").exists():
            out.append(f"{cid} EARLY_STOP {(d / 'EARLY_STOP').read_text().splitlines()[:1]}")
        files = sorted(d.glob("trial_*.json"))
        if len(files) != trials:
            out.append(f"{cid} trials {len(files)}/{trials}")
        for f in files:
            try:
                gone = missing(json.loads(f.read_text(encoding="utf-8")))
            except (OSError, ValueError) as error:
                out.append(f"{cid}/{f.name} read {type(error).__name__}")
                continue
            if gone:
                out.append(f"{cid}/{f.name} G0 {gone}")
    return out


def judge_root(root: Path) -> dict:
    found = {d.name: load_cell(d) for d in sorted(root.iterdir())
             if d.is_dir() and any(d.glob("trial_*.json"))}
    bases = {ctl: base_mean_of(found.get(cl.base_cell_id(ctl), [])) for ctl in (cl.RPP, cl.MPPI)}
    cells = {}
    for c in cl.cells():
        prior = prior_records(root, c.id)
        if c.id in found or prior:
            cells[c.id] = judge_cell(c.id, found.get(c.id, []), bases[c.ctl], prior)
    missing_cells = [c.id for c in cl.cells() if c.id not in found]  # 이번 시도 기록이 없는 칸
    return {"base_mean_s": bases, "cells": cells, "missing": missing_cells}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("root")
    ap.add_argument("--out", default="")
    ap.add_argument("--partial", action="store_true",
                    help="기록 없는 칸을 실패로 세지 않는다(--only로 일부만 돈 때)")
    args = ap.parse_args(argv)
    root = Path(args.root)
    result = judge_root(root)
    if not result["cells"]:
        print(f"no trial records under {root}")
        return 2
    Path(args.out or root / "verdict.json").write_text(json.dumps(result, indent=1),
                                                       encoding="utf-8")
    bad = 0
    for cid, c in result["cells"].items():
        crit = " ".join(f"{k}:{'-' if v['pass'] is None else 'ok' if v['pass'] else 'FAIL'}"
                        for k, v in c["criteria"].items())
        mark = "ref" if c["pass"] is None else "PASS" if c["pass"] else "FAIL"
        bad += c["pass"] is False
        stop = f" early_stop={c['early_stop']}" if c["early_stop"] else ""
        print(f"{cid}\t{mark}\t{c['judged']}/{c['planned']} discarded {c['discarded']}\t{crit}{stop}")
    gone = [] if args.partial else result["missing"]
    if gone:
        print(f"no records for {len(gone)} cells: {' '.join(gone)}")
    print(f"cells {len(result['cells'])}, failed {bad}, missing {len(gone)}")
    return 1 if bad or gone else 0


if __name__ == "__main__":
    sys.exit(main())
