"""TT-74 실물 판 분석: 스택 하나(R1)나 주문 판 스택 하나(R2)의 bag · launch 로그 · 판 기록을 tt74_judge.py가 읽는 JSON으로 바꾼다.
  source /opt/ros/jazzy/setup.bash
  python3 tt74_analyze.py r1 --stack A1 --tag 1208_A1 [--dir results/2026-12-08/tt74_real] [--ns /pode2] --out analysis/1208_A1.json
  python3 tt74_analyze.py r2 --stack A1 --tag 1209_A1 [--dir ...] --out analysis/1209_A1.json
기준: docs/tt74_real_criteria_2026-12-07.md 3절(지표 · 도구), 5절(버릴 구간 근거), 6절(유효 조건). 도구는 저장소의 것을 그대로 쓴다:
- 구간 창 · 고른 controller · 제자리 회전 · 10 s 멈춤 · 주기 놓침: results/2026-12-03/mppi_0b6/real_plan/real_legs.py
- 재개입: results/2026-12-04/mppi_settle/scripts/settle_metrics.py(정착 명령을 회전으로 바꿔 센다, 3.3절)
- 넘김 꼴(Q1 지나침 = class overshoot, Q4 흔들림 = c_wobble): results/2026-12-02/mppi_pi4_real/analysis/handoff_classify.py
- 끊김(Q3 = hes_s + low_v_s): results/2026-12-03/mppi_0b6/sim/hesitation.py
- compute_ms p95: tools/mppi_timing/timing_report.py와 같은 nearest-rank(판정 스크립트가 낸다)
- 요약 줄: results/2026-12-03/mppi_0b6/sim/g_valid.py parse_summary(delay_comp), 같은 꼴로 delay_comp_settle
- 첫 호출(F1, 기록만): results/2026-12-04/g_first_call/first_call.py의 넘겨받음(bursts)
- D1 bag 확인: 그 구간 안에서 amcl_pose가 1 s 안에 0.10 m 넘게 뛰었는데 같은 1 s odom 이동이 0.05 m 미만.
- C2 예측 계산 시간: DelayCompShim 요약 줄 predict_us_mean · predict_over_500us · calls(G 실물 계획 4절 · 3절 표와 같은 셈).
  요약 줄은 controller_server가 deactivate될 때(스택 끝 Nav2 PAUSE) 프로세스 전체 값으로 한 번 찍힌다.
판 폴더: <dir>/robot/<TAG>(bag), <dir>/robot/launch_<TAG>.log, <dir>/robot/cpu_<TAG>.csv,
  <dir>/runs/legs_<TAG>.csv · notes_<TAG>.csv · run_<TAG>.log. R2는 <dir>/runs/orders_<TAG>.csv와 주문마다 robot/<주문 TAG>.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
for sub in ("results/2026-12-02/mppi_pi4_real/analysis", "tools/nav_bench", "results/2026-12-03/mppi_0b6/real_plan",
            "results/2026-12-03/mppi_0b6/sim", "results/2026-12-04/mppi_settle/scripts", "results/2026-12-04/g_first_call"):
    sys.path.insert(0, str(REPO / sub))

G, L1, RPP = "FollowPathMPPI_G", "FollowPathMPPI", "FollowPathGoal"
D1_JUMP_M, D1_ODOM_M, D1_DT = 0.10, 0.05, 1.0
SETTLE_INT = ("handoffs", "settles", "timeouts", "blocked")


# ---- 글 읽기(ROS 없음) ----
def parse_settle(text: str, name: str = G):
    found = None
    for line in text.splitlines():
        m = re.search(r"delay_comp_settle " + re.escape(name) + r": (.*)$", line)
        if m:
            found = m.group(1)
    if found is None:
        return None
    return {k: int(v) if k in SETTLE_INT else float(v) for k, v in re.findall(r"(\w+)=(-?[\d.]+)", found)}


def parse_summary(text: str, name: str = G):
    from g_valid import parse_summary as ps
    return ps(text, name)


def run_flags(runlog: str) -> dict:
    """판 기록(run_<TAG>.log)에서 파라미터 확인 · 멈춤 · D2."""
    param_ok = None
    if "2.2절 파라미터가 다르다" in runlog:
        param_ok = False
    elif "2.2절 파라미터 확인:" in runlog:
        param_ok = True
    d2 = "unknown"
    if "D2: 0.05 m 넘음" in runlog:
        d2 = "bad"
    elif re.search(r"줄자 .* \(0\.05 m 안\)", runlog):
        d2 = "ok"
    return {"param_ok": param_ok, "over_slow_stop": "멈춤: MPPI 호출이 50 ms를 넘었다" in runlog, "d2": d2}


def note_codes(notes: list[dict]) -> dict[str, set]:
    """notes csv 줄 -> 구간 번호(문자열)마다 코드 모음. legs 칸은 '3;4'."""
    out: dict[str, set] = {}
    for r in notes:
        for i in str(r.get("legs", "")).split(";"):
            if i.strip():
                out.setdefault(i.strip(), set()).add(r["code"])
    return out


def board_cpu_mean(rows: list[dict]):
    vals = [float(r["cpu_pct"]) for r in rows if r.get("kind") == "board" and r.get("cpu_pct") not in (None, "")]
    return sum(vals) / len(vals) if vals else None


def d1_jumps(amcl: list[tuple], odom_pose, t0: float, t1: float) -> list[tuple]:
    """amcl [(t, x, y)] 가운데 [t0, t1] 안에서 1 s 안 0.10 m 넘는 뜀, 같은 동안 odom 이동 0.05 m 미만인 (ta, tb, 뜀, odom)."""
    pts = [p for p in amcl if t0 <= p[0] <= t1]
    out = []
    for i, (ta, xa, ya) in enumerate(pts):
        for tb, xb, yb in pts[i + 1:]:
            if tb - ta > D1_DT:
                break
            jump = math.hypot(xb - xa, yb - ya)
            if jump > D1_JUMP_M:
                oa, ob = odom_pose(ta), odom_pose(tb)
                moved = math.hypot(ob[0] - oa[0], ob[1] - oa[1])
                if moved < D1_ODOM_M:
                    out.append((ta, tb, jump, moved))
    return out


# ---- 구간 값 모으기(bag을 읽은 뒤, ROS 없이 시험할 수 있게 나눔) ----
def assemble_r1(stack, tag, legs, handoffs, compute_g, amcl, odom_pose, notes, settle_vals, hes_vals, flags,
                summary, settle_summary, pred_count, cpu_mean, f1):
    """legs: real_legs가 값을 붙인 구간 줄(t0, t1, controller, counted, selection_ok, rot_odom_s, stall_far_s, missed ...).
    handoffs: handoff_classify 줄(t_bag, class, c_wobble, w_odom_h). compute_g: [(t, ms)] G의 compute_ms."""
    codes = note_codes(notes)
    out_legs, bag_handoffs = [], 0
    settle_cmd_n = 0
    for k, x in enumerate(legs):
        t0, t1 = x["t0"], x["t1"]
        hs = [h for h in handoffs if t0 <= h["t_bag"] <= t1]
        if x["controller"] == G:
            bag_handoffs += len(hs)
        c = codes.get(str(x["idx"]), set())
        sv = settle_vals[k] or {}
        settle_cmd_n += sv.get("settle_cmd_n") or 0
        hv = hes_vals[k] or {}
        jumps = d1_jumps(amcl, odom_pose, t0, t1)
        row = {
            "idx": int(x["idx"]), "pair": x.get("pair", ""), "controller": x["controller"], "leg": x.get("leg", ""),
            "status": x["status"], "counted": str(x["counted"]) == "1", "redo_of": x.get("redo_of", "") or "",
            "cli_s": float(x["cli_s"]) if x.get("cli_s") not in (None, "") else None,
            "t0": t0, "t1": t1, "selection_ok": bool(x["selection_ok"]),
            "rot_odom_s": x["rot_odom_s"], "stall_far_s": x["stall_far_s"], "missed": x["missed"],
            "hes_s": hv.get("hes_s"), "low_v_s": hv.get("low_v_s"),
            "q1_overshoot": sum(h["class"] == "overshoot" for h in hs),
            "q4_wobble": sum(int(h["c_wobble"]) for h in hs),
            "n_handoff": len(hs), "w_odom_h": [h["w_odom_h"] for h in hs],
            "overshoot_deg": [h["overshoot_size"] * 57.29577951308232 for h in hs if h["class"] == "overshoot"],
            "reint_s": sv.get("reint_s") if x["controller"] == G else None,
            "settle_s": sv.get("settle_s"), "settle_n": sv.get("settle_n"),
            "compute_ms": [v for t, v in compute_g if t0 <= t <= t1] if x["controller"] == G else [],
            "s2": "S2" in c, "s4": "S4" in c, "d1_note": "D1" in c, "d4_note": "D4" in c, "d6_note": "D6" in c,
            "d1_bag": bool(jumps), "d1_jumps": jumps[:5],
        }
        row["data_ok"] = row["hes_s"] is not None and row["rot_odom_s"] is not None
        out_legs.append(row)
    return {"scene": "R1", "stack": stack, "tag": tag, **flags, "summary": summary, "settle_summary": settle_summary,
            "pred_count": pred_count, "compute_count_g": len(compute_g), "settle_cmd_n": settle_cmd_n,
            "cpu_mean": cpu_mean, "handoff_bag_total": bag_handoffs, "f1": f1, "legs": out_legs}


def first_call_record(compute_g, handoffs, odom_w, windows):
    """F1(3.3절, 기록만): G 넘겨받음마다 1 ~ 4번째 호출과 25 ms 초과 수, |odom w|를 (ㄱ) 첫 MPPI 호출 시각,
    (ㄴ) 첫 v != 0 명령 시각(handoff_classify 넘김의 w_odom_h)으로. windows 안 넘겨받음만."""
    from first_call import bursts
    ct, cv = [t for t, _ in compute_g], [v for _, v in compute_g]
    rows = []
    for i0, i1 in bursts(ct):
        t = ct[i0]
        if not any(a <= t <= b for a, b in windows):
            continue
        first4 = cv[i0:min(i1, i0 + 4)]
        rows.append({"t": t, "calls_1_4": first4, "over25_1_4": sum(v > 25.0 for v in first4),
                     "w_odom_first_call": abs(odom_w(t))})
    hw = [abs(h["w_odom_h"]) for h in handoffs if any(a <= h["t_bag"] <= b for a, b in windows)]

    def stat(vals):
        if not vals:
            return {"n": 0}
        s = sorted(vals)
        return {"n": len(s), "mean": sum(s) / len(s), "median": s[len(s) // 2] if len(s) % 2 else
                (s[len(s) // 2 - 1] + s[len(s) // 2]) / 2, "ge_0_8": sum(v >= 0.8 for v in s) / len(s)}
    return {"takeovers": len(rows), "over25_1_4": sum(r["over25_1_4"] for r in rows),
            "w_first_call": stat([r["w_odom_first_call"] for r in rows]), "w_first_v": stat(hw), "rows": rows}


# ---- bag 읽기 ----
def analyze_r1(a) -> dict:
    import handoff_classify as hc
    import hesitation as hz
    import real_legs as rl
    import settle_metrics as smx
    import shim_metrics as sm
    import numpy as np
    from bagio import Poses, read_path, topics_of

    ns = a.ns.rstrip("/")
    d = a.dir
    bag_path, log_path = d / "robot" / a.tag, d / "robot" / f"launch_{a.tag}.log"
    runs = d / "runs"
    want = {f"{ns}/navigate_to_pose/_action/status", f"{ns}/odom", f"{ns}/cmd_vel", f"{ns}/plan_kept", f"{ns}/tf",
            f"{ns}/amcl_pose", f"{ns}/{G}/delay_comp_pred", *(f"{ns}/{c}/compute_ms" for c in rl.MPPI_CTLS)}
    have = topics_of(bag_path)
    bag = read_path(bag_path, want & have)
    for t in want:
        bag.setdefault(t, [])
    rows = list(csv.DictReader((runs / f"legs_{a.tag}.csv").open(encoding="utf-8")))
    rows, gwins, lost, lost_w = split_link_lost(rows, rl.goal_windows(bag[f"{ns}/navigate_to_pose/_action/status"]))
    legs = attach_legs(rows, gwins)
    if any(x["t1"] is None for x in legs):
        raise SystemExit("a goal in the bag has no end status (bag stopped early?)")
    try:
        poses = Poses(bag, ns)
    except ValueError:  # bag에 odom(또는 map→odom)이 없다: 자세로 재는 값은 None -> 판정 못 함(6절 4번)
        poses = None
    if lost:
        check_lineup(legs, poses.map_pose if poses else None, lost)
    for x in legs:
        if poses:
            x.update(rl.leg_values(x, bag, poses, ns))
        else:  # 고른 controller 확인은 compute_ms로 할 수 있다. 회전 · 멈춤 · 재개입은 모른다
            counts = {c: sum(x["t0"] <= t <= x["t1"] for t, _ in bag[f"{ns}/{c}/compute_ms"]) for c in rl.MPPI_CTLS}
            x.update({"compute_n_l1": counts[rl.MPPI_CTLS[0]], "compute_n_g": counts[rl.MPPI_CTLS[1]],
                      "selection_ok": rl.selection_ok(x["controller"], counts), "rot_odom_s": None,
                      "mid_reint_cmd_s": None, "mid_reint_n": None, "stall_far_s": None})
    text = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
    for x, n in zip(legs, rl.missed_counts(text, [(y["t0"], y["t1"]) for y in legs])):
        x["missed"] = n if text else None
    cmd = [(t, m.linear.x, m.angular.z) for t, m in bag[f"{ns}/cmd_vel"]]
    prep = hz.prepare(cmd)
    hes_vals = [hz.leg_hesitation(cmd, x["t0"], x["t1"], prep=prep) for x in legs]
    compute = [(t, c) for c in rl.MPPI_CTLS for t, _ in bag[f"{ns}/{c}/compute_ms"]]
    odom_t = [t for t, _ in bag[f"{ns}/odom"]]
    kept = [(t, [(p.pose.position.x, p.pose.position.y) for p in m.poses]) for t, m in bag[f"{ns}/plan_kept"] if m.poses]
    settle_vals = []
    for x in legs:
        truth = [(t, *poses.map_pose(t)) for t in odom_t if x["t0"] <= t <= x["t1"]] if poses else []
        rec = {"t_start": x["t0"], "t_end": x["t1"], "goal": {"x": float(x["goal_x"]), "y": float(x["goal_y"])},
               "controller": x["controller"], "compute": compute, "truth": truth, "cmd": cmd, "kept": kept}
        settle_vals.append(smx.leg_settle(rec))
    windows = [(x["t0"], x["t1"]) for x in legs if str(x["counted"]) == "1"]
    # 넘김 분류는 odom 자세가 있어야 한다. 없으면 넘김 0(6절 4번 "넘김 수 2개 미만"으로도 판정 못 함)
    hrows = hc.analyze(bag_path, ns, f"{ns}/cmd_vel", "tf", f"{ns}/tf", f"{ns}/plan_kept", windows)[0] if poses else []
    compute_g = [(t, float(m.data)) for t, m in bag[f"{ns}/{G}/compute_ms"]]
    # D1 bag 확인은 odom 이동이 있어야 한다: 없으면 bag에서 보이지 않음(버리지 않음)
    amcl = [(t, m.pose.pose.position.x, m.pose.pose.position.y) for t, m in bag[f"{ns}/amcl_pose"]] if poses else []
    notes_p = runs / f"notes_{a.tag}.csv"
    notes = list(csv.DictReader(notes_p.open(encoding="utf-8"))) if notes_p.exists() else []
    runlog_p = runs / f"run_{a.tag}.log"
    flags = run_flags(runlog_p.read_text(encoding="utf-8", errors="replace") if runlog_p.exists() else "")
    cpu_p = d / "robot" / f"cpu_{a.tag}.csv"
    cpu = board_cpu_mean(list(csv.DictReader(cpu_p.open(encoding="utf-8")))) if cpu_p.exists() else None
    g_windows = [(x["t0"], x["t1"]) for x in legs if str(x["counted"]) == "1" and x["controller"] == G]
    f1 = first_call_record(compute_g, hrows, lambda t: float(np.interp(t, poses.ot, poses.ow)), g_windows) \
        if poses else None
    res = assemble_r1(a.stack, a.tag, legs, hrows, compute_g, amcl, poses.odom_pose if poses else None, notes,
                      settle_vals, hes_vals,
                      flags, parse_summary(text), parse_settle(text), len(bag[f"{ns}/{G}/delay_comp_pred"]), cpu, f1)
    for r, w in zip(lost, lost_w):
        stall = None
        if w is not None:  # 끊긴 goal의 창(끝이 없으면 bag 끝까지)에서 그 goal 기준 10 s 멈춤
            t1 = w[1] if w[1] is not None else (odom_t[-1] if odom_t else w[0])
            truth = [(t, *poses.map_pose(t)) for t in odom_t if w[0] <= t <= t1] if poses else []
            if truth:
                stall = sm.stall_far(truth, (float(r["goal_x"]), float(r["goal_y"])), rl.STALL_WINDOW_S,
                                     rl.STALL_MOVE_M)[1]
        res["legs"].append(link_lost_row(r, w, stall, note_codes(notes).get(str(r["idx"]), set())))
    return res


def window_stall(truth):
    """goal 창 하나의 가장 긴 10 s 멈춤(s). goal 좌표가 판 기록에 없어 창 끝 자세를 goal로 둔다(성공 구간이면
    goal 5 cm 안). 창에 odom이 없으면 None(자료 없음, 6절 4번)."""
    if not truth:
        return None
    import real_legs as rl
    import shim_metrics as sm
    return sm.stall_far(truth, truth[-1][1:3], rl.STALL_WINDOW_S, rl.STALL_MOVE_M)[1]


def split_link_lost(rows: list[dict], windows: list) -> tuple[list[dict], list, list[dict], list]:
    """연결이 끊겨 끝을 모르는 구간(status LINK_LOST, 판 스크립트가 마지막에 남김)을 떼어 낸다. 그 goal이 로봇에 닿아
    bag에 창이 하나 더 있으면 그 창도 뗀다(끊긴 구간마다 그 창, 없으면 None). 앞 구간은 그대로 맞물린다."""
    lost = [r for r in rows if r.get("status") == "LINK_LOST"]
    main = [r for r in rows if r.get("status") != "LINK_LOST"]
    lost_w = [None] * len(lost)
    if lost and len(windows) == len(main) + len(lost):
        windows, lost_w = windows[:len(main)], windows[len(main):]
    return main, windows, lost, lost_w


def attach_legs(rows: list[dict], windows: list) -> list[dict]:
    import real_legs as rl
    return rl.attach(rows, windows)


def check_lineup(legs: list[dict], end_xy, lost: list[dict] = ()) -> None:
    """끊긴 구간이 있으면 창 수만으로는 짝이 맞는지 모른다: 앞 구간 하나의 status가 bag에서 빠지고 끊긴 goal의 창이
    남으면 수가 같아져 한 칸씩 밀린다. 끊기기 전 구간은 모두 SUCCEEDED로 끝났으니(tt74_r1.sh는 실패에 멈춘다)
    창 끝 상태가 SUCCEEDED이고, 창 끝 자세(end_xy(t1))가 이웃 구간 goal보다 이 구간 goal에 가까워야 한다. 이웃은
    앞 구간(이 구간의 출발점)이고, 첫 구간은 다음 구간(끊긴 구간 포함, A↔B가 번갈아 이웃 goal이 같다)이다.
    하나라도 어긋나면 멈춘다(밀린 짝으로 판정하지 않는다). end_xy가 None(odom 없음)이면 상태만 본다."""
    seq = list(legs) + list(lost)
    bad = []
    for k, x in enumerate(legs):
        if x.get("status") != "SUCCEEDED" or x.get("goal_status") != 4 or x.get("t1") is None:
            bad.append(f"구간 {x['idx']}: 기록 {x.get('status')}, bag 끝 상태 {x.get('goal_status')}")
            continue
        ref = seq[k - 1] if k > 0 else (seq[1] if len(seq) > 1 else None)
        if end_xy is None or ref is None:
            continue
        ex, ey = end_xy(x["t1"])[:2]
        to_goal = math.hypot(ex - float(x["goal_x"]), ey - float(x["goal_y"]))
        to_ref = math.hypot(ex - float(ref["goal_x"]), ey - float(ref["goal_y"]))
        if to_goal >= to_ref:
            bad.append(f"구간 {x['idx']}: 창 끝 자세 ({ex:.2f}, {ey:.2f})가 goal보다 이웃 구간 goal에 가깝다")
    if bad:
        raise SystemExit("legs and bag goals do not line up around the LINK_LOST leg (a goal status missing from "
                         "the bag?): " + "; ".join(bad))


END_STATUS = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}


def link_lost_row(r: dict, win=None, stall=None, codes=frozenset()) -> dict:
    """끊긴 구간. bag에 그 goal 창이 있으면(win = (t0, t1, 끝 상태)) 끝 상태와 창 안 10 s 멈춤(stall)을 넘긴다:
    CANCELED · ABORTED이거나 10 s 멈춤이 있으면 판정이 실패로 센다(5절 "버리지 않는 것", D5와 겹쳐도). 그 구간의
    운영자 메모(codes)도 넘긴다: S2 접촉 · S4 개입이 있으면 실패다(실패가 판정 못 함을 이긴다). 근거가 없으면
    status LINK_LOST로 두어 판정이 D5로 버리고 판정 못 함(6절 4번)으로 보낸다."""
    end = END_STATUS.get(win[2]) if win else None
    return {"idx": int(r["idx"]), "pair": r.get("pair", ""), "controller": r["controller"], "leg": r.get("leg", ""),
            "status": end if end in ("CANCELED", "ABORTED") else "LINK_LOST", "bag_status": end,
            "counted": str(r.get("counted")) == "1", "redo_of": r.get("redo_of", "") or "",
            "cli_s": None, "t0": win[0] if win else None, "t1": win[1] if win else None, "selection_ok": None,
            "rot_odom_s": None, "stall_far_s": stall,
            "missed": None, "hes_s": None, "low_v_s": None, "q1_overshoot": None, "q4_wobble": None,
            "n_handoff": None, "w_odom_h": [], "overshoot_deg": [], "reint_s": None, "settle_s": None,
            "settle_n": None, "compute_ms": [], "s2": "S2" in codes, "s4": "S4" in codes, "d1_note": "D1" in codes,
            "d4_note": "D4" in codes, "d6_note": "D6" in codes, "d1_bag": False, "d1_jumps": [], "link_lost": True, "data_ok": False}


# order_g.sh가 PC의 옛 launch 로그를 지우지 못하고 주문을 멈출 때 판 기록에 남기는 글
STALE_LOG = "옛 launch 로그를 지우지 못했다"


def order_launch_log(robot_dir: Path, otag: str) -> Path:
    """주문 하나의 launch 로그. order_g.sh가 가져온 뒤 robot/launch_<주문 TAG>.log로도 둔다."""
    return robot_dir / f"launch_{otag}.log"


def order_record(o: dict, d: Path, notes: list[dict], status: list[str], stall: list, comp: list[float],
                 pred_n: int, comp_n: int, no_bag: bool = False) -> dict:
    """orders_<TAG>.csv 줄 하나와 그 bag에서 잰 값(goal 구간 상태 · 10 s 멈춤 · 창 안 compute_ms · 예측 · 호출 수)을
    판정 스크립트가 읽는 주문 줄로. launch 로그(요약 줄)와 판 기록(2.2절 확인 · 멈춤)은 여기서 읽는다."""
    ctl = G if o["controller"] == "G" else RPP
    otag = o["order_tag"]
    lp = order_launch_log(d / "robot", otag)
    runlog_p = d / "runs" / f"run_{otag}.log"
    runlog = runlog_p.read_text(encoding="utf-8", errors="replace") if runlog_p.is_file() else ""
    flags = run_flags(runlog)
    # 파일일 때만 읽는다. 옛 로그 자리에 폴더가 남아도(가드가 띄우기 전에 멈춤) 분석을 멈추지 않고 로그 없음으로 본다.
    # order_g.sh가 PC의 옛 launch 로그를 지우지 못했으면 남은 launch_<TAG>.log는 옛 것일 수 있어 읽지 않는다.
    # 판 기록에 그 줄을 쓰지 못했어도 끝 코드 3(orders csv)이면 같게 본다(다른 까닭의 3이면 요약 줄 모름으로 판정 못 함)
    stale = STALE_LOG in runlog or o.get("rc") == "3"
    text = lp.read_text(encoding="utf-8", errors="replace") if lp.is_file() and not stale else ""
    codes = {r["code"] for r in notes if r.get("legs") == otag}
    return {"controller": ctl, "order_tag": otag, "shipped_at_p1": o["shipped_at_p1"] == "y",
            "board_empty": o["board_empty"] == "y", "goal_status": status, "stall_far_s": stall,
            "s2": "S2" in codes, "s4": "S4" in codes, "param_ok": flags["param_ok"],
            # stopped(tt74_order.sh)는 50 ms 초과만이 아니라 모든 멈춤이다. bag 없는 주문은 판정 못 함(결정 ③)이라
            # 멈춤을 50 ms 초과로 읽지 않는다(판 기록의 50 ms 초과 줄은 그대로 센다). bag 있는 주문은 그대로 둔다
            "over_slow_stop": flags["over_slow_stop"] or (o.get("stopped") == "1" and not no_bag),
            "compute_ms": comp if ctl == G else [],
            "summary": parse_summary(text) if ctl == G and text else None,
            "settle_summary": parse_settle(text) if ctl == G and text else None,
            "pred_count": pred_n, "compute_count_g": comp_n, "launch_log": lp.name if text else None}


def analyze_r2(a) -> dict:
    """주문 판: orders_<TAG>.csv의 주문마다 그 bag의 Nav2 goal 창에서 S1(상태) · S3 · C1, 그 launch 로그의 C2."""
    import real_legs as rl
    import shim_metrics as sm
    from bagio import Poses, read_path, topics_of

    ns = a.ns.rstrip("/")
    d = a.dir
    runs = d / "runs"
    orders = list(csv.DictReader((runs / f"orders_{a.tag}.csv").open(encoding="utf-8")))
    notes_p = runs / f"notes_{a.tag}.csv"
    notes = list(csv.DictReader(notes_p.open(encoding="utf-8"))) if notes_p.exists() else []
    out = []
    for o in orders:
        ctl = G if o["controller"] == "G" else RPP
        otag = o["order_tag"]
        bag_path = d / "robot" / otag
        if not bag_path.is_dir():  # 띄우기 전에 멈춘 주문 등: bag이 없다. 읽지 않고 표시해 판정 못 함(6.4)으로 보낸다
            out.append({**order_record(o, d, notes, [], [], [], 0, 0, no_bag=True), "no_bag": True})
            continue
        want = {f"{ns}/navigate_to_pose/_action/status", f"{ns}/odom", f"{ns}/tf", f"{ns}/{G}/compute_ms",
                f"{ns}/{G}/delay_comp_pred"}
        bag = read_path(bag_path, want & topics_of(bag_path))
        for t in want:
            bag.setdefault(t, [])
        wins = rl.goal_windows(bag[f"{ns}/navigate_to_pose/_action/status"])
        try:
            poses = Poses(bag, ns)
        except ValueError:  # bag에 odom(또는 map→odom)이 없다: 창마다 멈춤 None -> 판정 못 함(6절 4번)
            poses = None
        odom_t = [t for t, _ in bag[f"{ns}/odom"]]
        stall, status = [], []
        for t0, t1, st in wins:
            t1 = t1 if t1 is not None else (odom_t[-1] if odom_t else t0)
            truth = [(t, *poses.map_pose(t)) for t in odom_t if t0 <= t <= t1] if poses else []
            stall.append(window_stall(truth))
            status.append({4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(st, "NO_RESULT"))
        comp = [(t, float(m.data)) for t, m in bag[f"{ns}/{G}/compute_ms"]]
        in_win = [v for t, v in comp if any(a0 <= t <= (a1 or t) for a0, a1, _ in wins)]
        out.append(order_record(o, d, notes, status, stall, in_win, len(bag[f"{ns}/{G}/delay_comp_pred"]),
                                len(comp)))
    return {"scene": "R2", "stack": a.stack, "tag": a.tag, "orders": out}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scene", choices=["r1", "r2"])
    ap.add_argument("--stack", required=True, choices=["A1", "B1", "B2", "A2"])
    ap.add_argument("--tag", required=True)
    ap.add_argument("--dir", type=Path, default=HERE.parent)
    ap.add_argument("--ns", default="/pode2")
    ap.add_argument("--out", required=True, type=Path)
    a = ap.parse_args(argv)
    res = analyze_r1(a) if a.scene == "r1" else analyze_r2(a)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(res, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    print(f"{a.out}: {a.scene} {a.stack} {a.tag}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
