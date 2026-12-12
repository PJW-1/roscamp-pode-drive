#!/usr/bin/env python3
"""A3g + NavFn / Smac 2D Gazebo 판정(criteria.md 4 · 5 · 6절). 칸 폴더는 바꾸지 않는다.
  python3 judge.py --root ~/gz_runs/a3g_smac2d_2026-12-12/sim --out <결과 폴더>   # summary.md · summary.json
  python3 judge.py --root <같음> --cell me_q2__smac2d                            # 한 칸의 판 행만 출력
끝 코드: 0 후보, 1 후보 아님, 2 판정 불가(6절). --cell은 0.
- 칸: <root>/<장면>__navfn, <root>/<장면>__smac2d, 다시 돈 판은 <칸>_r1(4절). 장면 파일은 ../scenes/<장면>.yaml.
- 유효 판(4절, 9절 판 전 고침): 기록이 있고 실시간 비(a4_analyze.rtf)가 있으며 ≥ 0.9이고 참 자세가 구간을 덮음
  (gz_summary.truth_covered). 무효 판과 기록이 없는 판(가드 멈춤 등, 5판에 모자란 수)은 다시 돌 판이다.
  앞 칸의 유효 판에 <칸>_r1의 유효 판을 번호 순으로 채워 5판을 만든다. merge_cell은 실시간 비가 없는 판을 남기고
  기록이 없는 판을 채우지 않아 쓰지 않는다(같은 load_legs · rtf를 쓴다).
- 조기 종료 칸(EARLY_STOP)도 같은 규칙으로 가른다. Smac 2D: 유효 판에 실패가 있으면 1번 실패(다시 돌지 않음).
  NavFn: 유효 판에 실패가 있으면 판정 불가(다시 돌지 않음). 실패가 없으면 둘 다 모자란 판을 다시 돈다.
- 판 지표(5절): leg_metrics(성공 ok, 몸 최소 거리 body_min_m, 10 s 멈춤 blocked, 시간 time_s, 5 mm 사건 collisions,
  제자리 회전 시간 turn_s), tb_judge.in_drive_turns · long_stops, gz_summary.cart_min · corner_min,
  collision ahead 덩어리(gz_summary.warn_times · episodes · run_warns + "collision ahead"가 든 모든 launch 로그 줄),
  장애물 10 ~ 15 cm 옆 전진 명령 속도(clearance_speed의 구간 · 문턱. 시뮬 판 기록에는 옆 구역 값이 없어
  판 기록의 라이다 전 방향 최솟값 scan_min을 거리로 쓴다).
- 접촉은 body_min_m ≤ 0이다(5 mm 사건이 아님).
"""
from __future__ import annotations

import argparse
import json
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
for sub in ("results/2026-12-12/turn_band/scripts", "results/2026-12-10/smac2d/gz",
            "results/2026-12-11/mppi_a3h/scripts"):
    sys.path.insert(0, str(REPO / sub))
import clearance_speed as cs  # noqa: E402
import gz_summary as gz  # noqa: E402
import tb_judge as tb  # noqa: E402

a4, mt, mv = tb.a4, tb.mt, tb.mv

SCENES = ("e3q2_cart_aisle", "me_q2", "e3q2_cart_side", "oo_oi", "oi_me", "tb_drop")
NAVFN, SMAC = "navfn", "smac2d"
SETTINGS = (NAVFN, SMAC)
LABEL = {NAVFN: "A3g + NavFn", SMAC: "A3g + Smac 2D"}
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
SCENE_DIR = HERE.parent / "scenes"
REPS = 5
TOL_M = 0.005  # 몸 최소 거리: Smac 2D ≥ NavFn − 이 값
CODE = {"후보": 0, "후보 아님": 1, "판정 불가": 2}
AHEAD = re.compile(r"\[(\d+\.\d+)\]")  # "collision ahead" 줄의 첫 [벽시계 초]


def cell_name(scene, setting):
    return f"{scene}__{setting}"


def cell_state(root: Path, cell: str) -> str:
    d = root / cell
    if not d.is_dir():
        return "missing"
    if (d / "EARLY_STOP").exists():
        return "early"
    return "done" if (d / "DONE").exists() else "unfinished"


def ahead_times(cell_dir: Path, scene: str) -> list[float]:
    """gz_summary.warn_times(RPP 줄)와, 그 밖에 "collision ahead"(대소문자 무시)가 든 launch 로그 줄의 벽시계 시각."""
    out = set(gz.warn_times(cell_dir, scene))
    for f in sorted((cell_dir / scene).glob("launch_*.out*")):
        for line in gz.read_text(f).splitlines():
            if "collision ahead" in line.lower() and (m := AHEAD.search(line)):
                out.add(float(m.group(1)))
    return sorted(out)


def clear_speed(rec):
    """라이다 최솟값이 10 ~ 15 cm일 때 전진 명령 vx(> 0.01)의 평균과 표본 수(clearance_speed 정의). 없으면 (None, 0)."""
    t0, t1 = rec["t_start"], rec["t_end"]
    scan = [s for s in mt.within(rec.get("scan_min", []), t0, t1)]
    st = [s[0] for s in scan]
    samples = []
    for t, v, _ in mt.within(rec["cmd"], t0, t1):
        s = cs.latest(st, scan, t)
        if v > cs.MOVING and s is not None:
            samples.append((s[1], v))
    m = cs.bin_means(samples).get(cs.REASON_BIN)
    return m if m else (None, 0)


def leg_row(rec, cfg, body, statics, corners, warns):
    """판 하나의 5절 지표."""
    m = mt.leg_metrics(rec, cfg, body, statics)
    m["turns_in_drive"] = tb.in_drive_turns(rec)
    m["stops_over_0p5"] = tb.long_stops(rec, cfg["turn_wz"], cfg["arrive_m"])
    m["cart_min_m"] = gz.cart_min(rec, cfg, body)
    m["corner_min_m"], _ = gz.corner_min(rec, body, corners)
    m["ahead_n"] = gz.episodes(gz.run_warns(rec, warns))
    m["contact"] = None if m["body_min_m"] is None else m["body_min_m"] <= 0.0
    m["clear_v"], m["clear_n"] = clear_speed(rec)
    return m


def cart_covered(rec) -> bool:
    """카트 위치 기록이 잰 구간 전체를 덮는가(gz_summary.truth_covered와 같은 빈틈 문턱). 구간 밖 표본은
    metrics.body_clearance가 가장 가까운 자리로 끌어다 쓰므로, 덮지 못하면 카트 거리 · 접촉을 모른다."""
    t0, t1 = rec["t_start"], rec["t_end"]
    ts = [m[0] for m in rec.get("movers") or [] if t0 <= m[0] <= t1]
    if not ts:
        return False
    gaps = [ts[0] - t0, t1 - ts[-1], *(b - a for a, b in zip(ts, ts[1:], strict=False))]
    return max(gaps) <= gz.TRUTH_GAP_S


def valid_leg(rec) -> bool:
    """4절 유효 판: 실시간 비가 있고 ≥ 0.9이며 참 자세가 잰 구간 전체를 덮는다."""
    x = a4.rtf(rec)
    return x is not None and x >= a4.RTF_MIN and gz.truth_covered(rec)


def merged_legs(root: Path, cell: str):
    """앞 칸의 유효 판(번호 순)에 <칸>_r1의 유효 판을 번호 순으로 채워 REPS판까지. [(기록, 출처)]와 보충 기록."""
    main = sorted((r for r in a4.load_legs(root / cell) if r["controller"] == A3G), key=lambda r: r["repeat"])
    top_dir = root / f"{cell}_r1"
    top = sorted((r for r in a4.load_legs(top_dir) if r["controller"] == A3G), key=lambda r: r["repeat"])
    used = [(r, cell) for r in main if valid_leg(r)]
    info = {"legs": len(main), "invalid": [r["repeat"] for r in main if not valid_leg(r)],
            "missing": max(0, REPS - len(main)), "r1": top_dir.is_dir(), "r1_state": cell_state(root, top_dir.name)}
    if top_dir.is_dir():
        info["r1_invalid"] = [r["repeat"] for r in top if not valid_leg(r)]
        add = [r for r in top if valid_leg(r)][:max(0, REPS - len(used))]
        info["r1_used"] = [r["repeat"] for r in add]
        used += [(r, top_dir.name) for r in add]
    return used, info


def cell_rows(root: Path, scene: str, setting: str, scene_dir: Path = SCENE_DIR):
    """한 칸의 유효 판 행(앞 칸 번호 순, 그 뒤 _r1)과 보충 기록."""
    cell = cell_name(scene, setting)
    state = cell_state(root, cell)
    info = {"state": state}
    if state == "missing":
        return [], info
    cfg = {**mv.load(scene_dir / f"{scene}.yaml"), "cmd_period_s": 0.05}
    body, statics, corners = mt.footprint(), mt.arena_rects(), gz.shelf_corners()
    has_cart = bool(cfg["scenarios"][scene])
    used, merge = merged_legs(root, cell)
    info.update(merge)
    warns = {s: ahead_times(root / s, scene) for s in {s for _, s in used}}
    rows = []
    for rec, src in used:
        m = leg_row(rec, cfg, body, statics, corners, warns[src])
        m["cart_missing"] = has_cart and (m["cart_min_m"] is None or not cart_covered(rec))
        if m["cart_missing"]:  # 카트 궤적을 모르면 카트 거리와 몸 거리(접촉)도 모른다
            m["cart_min_m"] = m["contact"] = m["body_min_m"] = None
        m.update(source=src, scene=scene, setting=setting)
        rows.append(m)
    return rows, info


def collect(root: Path, scene_dir: Path = SCENE_DIR) -> dict:
    cells = {}
    for scene in SCENES:
        for setting in SETTINGS:
            rows, info = cell_rows(root, scene, setting, scene_dir)
            cells[(scene, setting)] = {"rows": rows, "info": info, "state": info["state"]}
    return cells


def _min(rows, key):
    vals = [r[key] for r in rows if r[key] is not None]
    return min(vals) if vals else None


def cell_stats(c) -> dict:
    rows = c["rows"]
    good = [r["time_s"] for r in rows if r["ok"]]
    turns = [r["turns_in_drive"] for r in rows]
    cv = [(r["clear_v"], r["clear_n"]) for r in rows if r.get("clear_v") is not None]
    cn = sum(n for _, n in cv)
    return {
        "state": c["state"], "n": len(rows), "ok": sum(bool(r["ok"]) for r in rows),
        "contact": sum(r["contact"] is True for r in rows),
        "contact_unknown": sum(r["contact"] is None for r in rows),
        "cart_missing": sum(bool(r.get("cart_missing")) for r in rows),
        "blocked": sum(r["blocked"] for r in rows),
        "cart_min": _min(rows, "cart_min_m"), "corner_min": _min(rows, "corner_min_m"),
        "turns": sum(t for t in turns if t is not None), "turns_missing": turns.count(None),
        "time_mean": statistics.fmean(good) if good else None,
        # 기록만
        "stops": sum(r.get("stops_over_0p5", 0) for r in rows),
        "collisions": sum(r.get("collisions", 0) for r in rows),
        "ahead": sum(r.get("ahead_n", 0) for r in rows),
        "turn_s": sum(r.get("turn_s") or 0.0 for r in rows),
        "clear_v": sum(v * n for v, n in cv) / cn if cn else None, "clear_n": cn,
    }


def safety(s: dict, n: dict):
    """1번(장면 하나): Smac 2D 칸 s, NavFn 칸 n. (참 · 거짓 · None, 어긴 것, 모르는 것)."""
    fails, unknown = [], []
    if s["n"] < REPS:
        unknown.append(f"Smac 2D 유효 {s['n']}/{REPS}판")
    if s["ok"] < s["n"]:
        fails.append(f"실패 {s['n'] - s['ok']}판")
    if s["contact"]:
        fails.append(f"접촉 {s['contact']}판")
    if s["cart_missing"]:
        unknown.append(f"카트 궤적 없는 판 {s['cart_missing']}")
    if s["contact_unknown"]:
        unknown.append(f"몸 거리 없는 판 {s['contact_unknown']}")
    if s["blocked"]:
        fails.append(f"10 s 멈춤 {s['blocked']}번")
    for key, name in (("cart_min", "카트"), ("corner_min", "모서리")):
        a, b = s[key], n[key]
        if key == "cart_min" and (s["cart_missing"] or n["cart_missing"]):
            # 궤적이 없는 판의 카트 거리는 모르므로, 남은 판의 최솟값으로 미달을 확정하지 않는다
            unknown.append(f"카트 궤적 없는 판(Smac 2D {s['cart_missing']}, NavFn {n['cart_missing']})")
            continue
        if a is None and b is None:
            continue  # 카트가 없는 장면
        if a is None or b is None:
            unknown.append(f"{name} 거리 없음(Smac 2D {a}, NavFn {b})")
        elif a < b - TOL_M:
            # NavFn 판이 더 있으면 NavFn 최솟값이 내려갈 수 있어, NavFn 5판일 때만 확정
            (fails if n["n"] >= REPS else unknown).append(f"{name} Smac 2D {a:.3f} < NavFn {b:.3f} − 0.005")
    return (False if fails else (None if unknown else True)), fails, unknown


def judge(cells: dict) -> dict:
    """6절. cells[(장면, 설정)] = {"rows", "state"}."""
    st = {k: cell_stats(c) for k, c in cells.items()}
    undecidable = []
    for (scene, setting), s in st.items():
        cell = cell_name(scene, setting)
        if s["n"] < REPS:
            undecidable.append(f"{cell} 유효 {s['n']}/{REPS}판" + (" (조기 종료)" if s["state"] == "early" else ""))
        if setting == NAVFN and s["state"] == "early" and s["ok"] < s["n"]:
            undecidable.append(f"{cell} 조기 종료, 유효 판 실패 {s['n'] - s['ok']}")
        if s["cart_missing"]:
            undecidable.append(f"{cell} 카트 궤적 없는 유효 판 {s['cart_missing']}")
    # 1. 안전
    per_scene = {}
    for scene in SCENES:
        per_scene[scene] = safety(st[(scene, SMAC)], st[(scene, NAVFN)])
    vals = [v for v, _, _ in per_scene.values()]
    c1 = False if False in vals else (None if None in vals else True)
    complete = all(s["n"] == REPS for s in st.values())
    # 2. 멈칫
    turns = {k: sum(st[(sc, k)]["turns"] for sc in SCENES) for k in SETTINGS}
    missing = {k: sum(st[(sc, k)]["turns_missing"] for sc in SCENES) for k in SETTINGS}
    if any(missing.values()):
        undecidable.append(f"compute_ms 없는 판 NavFn {missing[NAVFN]} · Smac 2D {missing[SMAC]}")
    c2 = turns[SMAC] < turns[NAVFN] if complete and not any(missing.values()) else None
    # 3. 시간
    times, no_ok = {k: 0.0 for k in SETTINGS}, []
    for scene in SCENES:
        for k in SETTINGS:
            m = st[(scene, k)]["time_mean"]
            if m is None:
                no_ok.append(cell_name(scene, k))
            else:
                times[k] += m
    for c in no_ok:
        if c.endswith(NAVFN):
            undecidable.append(f"{c} 성공 판 없음(3번)")
    c3 = times[SMAC] <= times[NAVFN] if complete and not no_ok else None
    items = [c1, c2, c3]
    # 확정된 미달이 먼저(6절 "1번이 하나라도 안 되면 ... 후보 아님"), 그다음 판정 불가 까닭
    verdict = "후보 아님" if False in items else ("판정 불가" if None in items or undecidable else "후보")
    return {"verdict": verdict, "code": CODE[verdict], "c1": c1, "c2": c2, "c3": c3,
            "safety": {sc: {"ok": v, "fails": f, "unknown": u} for sc, (v, f, u) in per_scene.items()},
            "turns": turns, "turns_missing": missing, "times": times, "no_success": no_ok,
            "complete": complete, "undecidable": undecidable, "stats": st}


def reruns(cells: dict) -> list[dict]:
    """유효 판이 모자란 칸과 다시 돌 수(4절). run이 None이면 계획 줄을 만들지 않는다(까닭은 note)."""
    out = []
    for (scene, setting), c in cells.items():
        cell, n, info, rows = cell_name(scene, setting), len(c["rows"]), c["info"], c["rows"]
        if c["state"] == "missing":
            out.append({"cell": cell, "run": cell, "n": REPS, "note": "칸이 없음(칸 전체)"})
            continue
        if n >= REPS:
            continue
        if c["state"] == "early" and any(not r["ok"] for r in rows):
            why = "1번 실패" if setting == SMAC else "판정 불가"
            out.append({"cell": cell, "run": None, "n": REPS - n, "note": f"조기 종료, 유효 판 실패: {why}(다시 돌지 않음)"})
            continue
        note = [f"무효 판 {info['invalid']}"] if info.get("invalid") else []
        if info.get("missing"):
            note.append(f"기록 없는 판 {info['missing']}")
        if c["state"] == "early":
            note.append("조기 종료(유효 판 실패 없음)")
        if info.get("r1"):
            note.append(f"_r1이 이미 있음(무효 {info.get('r1_invalid')}, 쓴 판 {info.get('r1_used')}), 4절 밖")
            out.append({"cell": cell, "run": None, "n": REPS - n, "note": "; ".join(note)})
        else:
            out.append({"cell": cell, "run": f"{cell}_r1", "n": REPS - n, "note": "; ".join(note)})
    return out


def rerun_line(x) -> str:
    head = f"{x['run']} needs {x['n']} legs" if x["run"] else f"{x['cell']}: 계획 줄 없음, 모자람 {x['n']}판"
    return head + (f" ({x['note']})" if x["note"] else "")


def contact_txt(s) -> str:
    """접촉 판 수. 접촉을 모르는 판(카트 궤적 없음 등)이 있으면 함께 적는다."""
    return f"{s['contact']}" + (f" (모름 {s['contact_unknown']})" if s["contact_unknown"] else "")


def cart_txt(s) -> str:
    """카트 거리 최솟값(궤적이 있는 판만). 궤적 없는 판이 있으면 함께 적는다."""
    return f3(s["cart_min"]) + (f" (궤적 없는 판 {s['cart_missing']})" if s["cart_missing"] else "")


def mark(v):
    return {True: "채움", False: "**못 채움**", None: "판정 불가"}[v]


def f3(x, d=3):
    return "-" if x is None else f"{x:.{d}f}"


KEEP = ("scene", "setting", "repeat", "source", "status", "ok", "time_s", "turns_in_drive", "turn_s",
        "stops_over_0p5", "collisions", "contact", "blocked", "body_min_m", "cart_min_m", "corner_min_m",
        "ahead_n", "clear_v", "clear_n", "rtf")


def leg_table(rows) -> list[str]:
    L = ["| 장면 | 설정 | 판 | 출처 | 결과 | 시간 s | 가던 중 회전 | 회전 시간 s | 0.5 s 멈춤 | 5 mm 사건 | 접촉 "
         "| 10 s 멈춤 | 몸 최소 m | 카트 m | 모서리 m | collision ahead | 10~15 cm 속도 | 실시간 비 |",
         "|" + "---|" * 18]
    for r in rows:
        L.append(f"| {r['scene']} | {r['setting']} | {r['repeat']} | {r['source']} | {r['status']} | "
                 f"{f3(r['time_s'], 2)} | {r['turns_in_drive']} | {f3(r['turn_s'], 2)} | {r['stops_over_0p5']} | "
                 f"{r['collisions']} | {r['contact']} | {r['blocked']} | {f3(r['body_min_m'])} | "
                 f"{f3(r['cart_min_m'])} | {f3(r['corner_min_m'])} | {r['ahead_n']} | "
                 f"{f3(r['clear_v'])} ({r['clear_n']}) | {f3(r['rtf'])} |")
    return L


def report(cells: dict, res: dict) -> str:
    st = res["stats"]
    L = ["# A3g + NavFn / Smac 2D Gazebo 판정 (criteria.md 6절)", "",
         f"전체 판정: **{res['verdict']}** (끝 코드 {res['code']})", "",
         "| 기준 | 판정 | Smac 2D | NavFn |", "|---|---|---|---|"]
    bad = [f"{sc}: {' · '.join(v['fails'] + v['unknown'])}" for sc, v in res["safety"].items()
           if v["fails"] or v["unknown"]]
    L.append(f"| 1. 안전(장면 여섯 Smac 2D 칸) | {mark(res['c1'])} | {'; '.join(bad) or '모두 채움'} | - |")
    tm = res["turns_missing"]
    L.append(f"| 2. 가던 중 제자리 회전 합 Smac 2D < NavFn | {mark(res['c2'])} | {res['turns'][SMAC]}"
             f"{f' (compute_ms 없는 판 {tm[SMAC]})' if tm[SMAC] else ''} | {res['turns'][NAVFN]}"
             f"{f' (compute_ms 없는 판 {tm[NAVFN]})' if tm[NAVFN] else ''} |")
    miss = f" (성공 판 없는 칸 {', '.join(res['no_success'])}: 합에서 빠짐)" if res["no_success"] else ""
    L.append(f"| 3. 장면별 평균 구간 시간 합 Smac 2D ≤ NavFn | {mark(res['c3'])} | {res['times'][SMAC]:.2f} s{miss} | "
             f"{res['times'][NAVFN]:.2f} s |")
    if res["undecidable"]:
        L += ["", "판정 불가 까닭: " + "; ".join(res["undecidable"])]
    L += ["", "## 1번: 장면별 안전 (Smac 2D 칸, 거리는 5판 최솟값. 카트 궤적 없는 판은 최솟값에서 빠지고 그 수를 괄호에 적음)", "",
          "| 장면 | 판정 | 유효 판 | 성공 | 접촉 판 | 10 s 멈춤 | 카트 Smac 2D / NavFn m | 모서리 Smac 2D / NavFn m | 어긴 것 · 모르는 것 |",
          "|" + "---|" * 9]
    for sc in SCENES:
        s, n, v = st[(sc, SMAC)], st[(sc, NAVFN)], res["safety"][sc]
        L.append(f"| {sc} | {mark(v['ok'])} | {s['n']} | {s['ok']} | {contact_txt(s)} | {s['blocked']} | "
                 f"{cart_txt(s)} / {cart_txt(n)} | {f3(s['corner_min'])} / {f3(n['corner_min'])} | "
                 f"{' · '.join(v['fails'] + v['unknown']) or '-'} |")
    L += ["", "## 칸별 (시간 평균은 성공한 유효 판, 0.5 s 멈춤 · 5 mm 사건 · collision ahead · 회전 시간 · "
          "10~15 cm 속도는 기록만)", "",
          "| 장면 | 설정 | 칸 상태 | 유효 판 | 성공 | 접촉 판 | 10 s 멈춤 | 카트 m | 모서리 m | 가던 중 회전 합 "
          "| 평균 시간 s | 0.5 s 멈춤 | 5 mm 사건 | collision ahead | 회전 시간 합 s | 10~15 cm 속도 m/s (표본) |",
          "|" + "---|" * 16]
    state_ko = {"done": "끝남", "early": "조기 종료", "unfinished": "끝나지 않음", "missing": "없음"}
    for sc in SCENES:
        for k in SETTINGS:
            s = st[(sc, k)]
            turns = f"{s['turns']}" + (f" (없음 {s['turns_missing']}판)" if s["turns_missing"] else "")
            L.append(f"| {sc} | {LABEL[k]} | {state_ko[s['state']]} | {s['n']} | {s['ok']} | {contact_txt(s)} | "
                     f"{s['blocked']} | {cart_txt(s)} | {f3(s['corner_min'])} | {turns} | "
                     f"{f3(s['time_mean'], 2)} | {s['stops']} | {s['collisions']} | {s['ahead']} | "
                     f"{s['turn_s']:.2f} | {f3(s['clear_v'])} ({s['clear_n']}) |")
    rows = [r for sc in SCENES for k in SETTINGS for r in cells[(sc, k)]["rows"]]
    L += ["", "10~15 cm 속도: 거리는 판 기록의 라이다 전 방향 최솟값(scan_min, 옆 구역 값은 시뮬 기록에 없음), "
          "속도는 전진 명령 vx > 0.01(clearance_speed의 구간 · 문턱). 기록만."]
    L += ["", "## 판별 (유효 판만)", ""] + leg_table(rows)
    rr = reruns(cells)
    L += ["", f"## 다시 돌 판 ({len(rr)}칸)", ""] + ([f"- {rerun_line(x)}" for x in rr] or ["- 없음"])
    L += ["", "## 보충 · 뺀 판", ""]
    L += [f"- {cell_name(*k)}: {c['info']}" for k, c in cells.items()]
    return "\n".join(L) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--cell", help="<장면>__<설정>: 그 칸의 판 행만 출력")
    a = ap.parse_args(argv)
    if a.cell:
        scene, _, setting = a.cell.partition("__")
        if scene not in SCENES or setting not in SETTINGS:
            ap.error(f"bad --cell {a.cell}")
        rows, info = cell_rows(a.root, scene, setting)
        s = cell_stats({"rows": rows, "state": info["state"]})
        print("\n".join(leg_table(rows)))
        for x in reruns({(scene, setting): {"rows": rows, "info": info, "state": info["state"]}}):
            print(rerun_line(x))
        print(f"\n{a.cell}: 상태 {info['state']}, 유효 {s['n']}판, 성공 {s['ok']}, 접촉 {contact_txt(s)}판, "
              f"카트 {cart_txt(s)} m, "
              f"10 s 멈춤 {s['blocked']}, 가던 중 회전 {s['turns']}(compute_ms 없음 {s['turns_missing']}), "
              f"평균 시간 {f3(s['time_mean'], 2)} s, 보충 {info}")
        return 0
    if a.out is None:
        ap.error("--out is required without --cell")
    cells = collect(a.root)
    res = judge(cells)
    a.out.mkdir(parents=True, exist_ok=True)
    text = report(cells, res)
    (a.out / "summary.md").write_text(text, encoding="utf-8")
    legs = [{k: r.get(k) for k in KEEP} for sc in SCENES for k2 in SETTINGS for r in cells[(sc, k2)]["rows"]]
    js = {k: v for k, v in res.items() if k != "stats"}
    js["cells"] = {cell_name(*k): s for k, s in res["stats"].items()}
    js["merge"] = {cell_name(*k): {x: str(y) for x, y in c["info"].items()} for k, c in cells.items()}
    js["reruns"], js["legs"] = reruns(cells), legs
    (a.out / "summary.json").write_text(json.dumps(js, ensure_ascii=False, indent=1), encoding="utf-8")
    print(text)
    for x in js["reruns"]:  # 다시 돌 계획을 만드는 쪽이 읽는 줄
        if x["run"]:
            print(f"RERUN {x['run']} {x['n']}")
    return res["code"]


if __name__ == "__main__":
    sys.exit(main())
