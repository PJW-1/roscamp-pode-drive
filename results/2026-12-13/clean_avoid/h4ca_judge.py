#!/usr/bin/env python3
"""H4 판 하나 판정(clean_avoid 값, 2026-12-13). 12-11 h4_judge.py를 고치지 않고 부르고 항목을 더한다.

    python3 h4ca_judge.py <판 폴더 .../<번호>_on> [--json out.json]
    끝 코드: 0 합격, 4 불합격, 5 무효 · 도구 오류 · 판정 못 함(까닭을 JSON "why"에)

ROS(rosbag2_py)와 설치본을 source하고 돌린다. 항목(모두 지켜야 합격):
- h4_judge.py(narrow_gap_costmap/scripts/h4) 한 판 기능 여덟: contact_0_in_meetings, meeting_gap_over_0.034, orders_8_of_8,
  clean_stuck_sum_0, wall_shelf_gap_over_0, whole_run_touch_0, all_robots_idle, pode_fsm_deaths_0.
  시간 항목 cleaner_o_in_sum_le_274.5는 적기만 한다.
- 도크 D1 ~ D3: team_dev_sync/g4/dock_check.py(events.csv).
- 막힘: 청소 로봇 O_IN 앞 초(h4_judge의 cleaner_o_in_s, o_in_wait.py가 시뮬 245 s까지 셈)가 191.6 s 이하.
  h4_judge.py 자체에는 이 항목이 없다(세 판 합 274.5 s 항목뿐). team_dev_sync g4_judge.run_h4와 같은 값 · 같은 비교.
- 청소 로봇 a: pode3 참 자세 발자국과 벽 · 진열대 최소 틈 > 0, 판 전체(이 판에는 놓는 물체가 없다). CLEAN_LAP_START(없으면 첫
  사건)부터 판 끝까지 참 자세 간격(첫 표본 앞 틈 포함)이 0.5 s를 넘으면 판정 못 함.
- 청소 로봇 e: CLEAN_LAPS_END가 있다. g: CLEAN_STUCK 0(h4 clean_stuck_sum_0과 같은 셈을 bag 사건으로 한 번 더).
- 청소 로봇 i(12-13 14:45 지시로 더함): 몸이 금지 구역에 들어간 일 0. ca_judge.keepout_facts와 같다(참 자세 발자국과
  keepout_rects(v7, 0.0), 중심이 P-1 ~ E-1 선분에서 0.08 m 안일 때 주차 칸 사이에만 든 것은 기록만). CLEAN_LAP_START(없으면 첫 사건)부터 판 끝까지,
  그 사이 참 자세 간격이 0.5 s를 넘으면 판정 못 함.
- 청소 로봇 f(H4 판): CLEAN_LAP_START ~ CLEAN_LAPS_END에서 사건 없이 10 s 넘게 선 구간 가운데, 그 구간 시작(+0.5 s) 전 마지막
  pode3 사건이 알린 기다림(ANNOUNCED_WAIT: CLEAN_LINE_WAIT · CLEAN_LINE_DEFERRED · CLEAN_AT_HOME · CLEAN_YIELD)이 아닌 것이 0.
  청소 장면의 f(사건 없이 10 s 넘게 선 일 0)를 그대로 쓰면 운반 로봇을 기다리는 설계된 기다림에도 걸린다(12-12 s1212h4b 3_on,
  합격 판에서 5번: 줄 기다림 20 s 세 번 · 집 기다림 · 비켜 서서 멈춤 14.5 s). 그 그대로의 개수는 record에 적기만 한다.
- 가장자리 틈 고침 판(사용자 12-14, 판정 모드 edge: --mode edge 또는 환경 CA_JUDGE_MODE=edge): 청소 로봇 h(가장자리 다리 모두,
  건너뛴 다리 없음)와 j(줄 모두, 건너뛴 줄 없음)를 더한다(ca_judge.edge_items). 12-13 A3 H4 판은 14/14 lines · edge 4/4였다.
무효(h4_judge.py --check: fleet_record 없음 · MEMSTOP · 실시간 비 < 0.9 또는 없음 · 가드 멈춤)면 끝 코드 5.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
H4_JUDGE = REPO / "results" / "2026-12-11" / "narrow_gap_costmap" / "scripts" / "h4" / "h4_judge.py"
DOCK = REPO / "results" / "2026-12-11" / "team_dev_sync" / "g4"
sys.path[:0] = [str(HERE), str(DOCK)]
import ca_judge as cj  # noqa: E402 - 경로 · fleet_core 대비와 gz_common
import ca_scenes as cs  # noqa: E402

gc = cj.gc
O_IN_BLOCKED_S = 191.6  # team_dev_sync g4_judge.H4_O_IN_BLOCKED(= 95.8 x 2)
H4_TIME_ITEMS = ("cleaner_o_in_sum_le_274.5",)
ANNOUNCED_WAIT = ("CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED", "CLEAN_AT_HOME", "CLEAN_YIELD")
EVENT_LEAD_S = 0.5  # 섬 판정(속도 창)이 사건보다 조금 늦게 시작할 수 있다


def silent_stands(seq, t0, t1, mine):
    """[t0, t1]에서 사건 없이 STAND_MAX_S 넘게 선 구간마다 시작 · 끝 · 초 · 자리 · 그 전 마지막 사건 코드 · 알린 기다림인가."""
    out = []
    ev = sorted((t, c) for t, c, _, _ in mine)
    for s, e, _, w in cj.stands(seq, t0, t1, [t for t, _ in ev]):
        cuts = [s, *sorted(t for t, _ in ev if s < t < e), e]
        for a, b in zip(cuts, cuts[1:]):
            if b - a <= cj.STAND_MAX_S:
                continue
            last = next((c for t, c in reversed(ev) if t <= a + EVENT_LEAD_S), None)
            out.append({"from": round(a, 2), "to": round(b, 2), "silent_s": round(b - a, 1), "at": w,
                        "last_event": last, "announced": last in ANNOUNCED_WAIT})
    return out


def combine(h4_total: dict, h4_row: dict, dock_items: dict | None, cleaner: dict, edge: bool = False) -> dict:
    """h4_judge 한 판 종합 줄 · 판 줄, dock_check 항목, 청소 로봇 사실 -> 항목과 판정."""
    items = {f"h4:{k}": v for k, v in (h4_total.get("items") or {}).items() if k not in H4_TIME_ITEMS}
    record = {f"h4:{k}": v for k, v in (h4_total.get("items") or {}).items() if k in H4_TIME_ITEMS}
    if dock_items is None:
        items["dock:D1-D3"] = None
    else:
        for k, v in dock_items.items():
            items["dock:" + k.split(" ")[0]] = bool(v)
    t = h4_row.get("cleaner_o_in_s")
    items[f"cleaner_o_in_le_{O_IN_BLOCKED_S}"] = None if not isinstance(t, (int, float)) else t <= O_IN_BLOCKED_S
    solid, gap = cleaner.get("solid_min_gap"), cleaner.get("truth_max_gap")
    items["cleaner:a_wall_shelf_gap_over_0"] = (False if solid is not None and solid <= 0 else
                                                None if solid is None or gap is None or gap > cj.TRUTH_GAP_S else True)
    items["cleaner:e_laps_end"] = cleaner.get("laps_end") is not None
    items["cleaner:g_clean_stuck_0"] = cleaner.get("clean_stuck") == 0
    kg, ktg = cleaner.get("keepout_min_gap"), cleaner.get("keepout_truth_max_gap")
    items["cleaner:i_keepout_body_0"] = (False if cleaner.get("keepout_inside_samples") else
                                         None if kg is None or ktg is None or ktg > cj.TRUTH_GAP_S else True)
    st = cleaner.get("silent_stands")
    items["cleaner:f_no_unannounced_stand_over_10s"] = (None if st is None else
                                                        not any(not x["announced"] for x in st))
    if st is not None:
        record["cleaner:silent_stands_over_10s"] = len(st)
    if edge:
        items.update({f"cleaner:{k}": v for k, v in cj.edge_items(cleaner).items()})
        record["cleaner:edge_solid_min_gap"] = cleaner.get("edge_solid_min_gap")
    v = cj._all(items.values())
    verdict = {True: "pass", False: "fail", None: "undetermined"}[v]
    return {"verdict": verdict, "items": items, "record": {**record, "cleaner_o_in_s": t},
            "why": [f"{k} not judged" for k, x in items.items() if x is None]}


def cleaner_facts(run: Path) -> dict:
    truth, events, _ = gc.load_bag(run, [cs.CLEANER], cs.CLEANER)
    seq = sorted(truth[cs.CLEANER])
    mine = [e for e in events if e[2] == cs.CLEANER]
    solid = gc.solid_gap_fn()
    lap_start = next((t for t, c, _, _ in mine if c == "CLEAN_LAP_START"), None)
    laps_end = next((t for t, c, _, _ in mine if c == "CLEAN_LAPS_END"), None)
    t_end = max([s[0] for s in seq[-1:]] + [e[0] for e in events[-1:]], default=None)
    # 참 자세 끊김: CLEAN_LAP_START(없으면 첫 사건)부터 판 끝까지, 첫 표본 앞 틈도 센다
    t_from = lap_start if lap_start is not None else (events[0][0] if events else None)
    keep = (cj.keepout_facts(seq, mine, cj.keepout_gaps_fn(), t_from, t_end) if t_from is not None and t_end is not None
            else {"keepout_min_gap": None, "keepout_inside_samples": 0, "keepout_truth_max_gap": None})
    return {**keep, **cj.edge_facts(mine, seq, solid),
            "solid_min_gap": min((solid(x, y, yaw) for _, x, y, yaw in seq), default=None),
            "truth_max_gap": (None if not seq or t_from is None or t_end is None
                              else cj.max_gap([s[0] for s in seq], t_from, t_end)),
            "laps_end": laps_end, "lap_start": lap_start,
            "silent_stands": None if lap_start is None or laps_end is None else
            silent_stands(seq, lap_start, laps_end, mine),
            "clean_stuck": sum(1 for e in mine if e[1] == "CLEAN_STUCK"), "n_truth": len(seq),
            "avoid_counts": {c: sum(1 for e in mine if e[1] == c) for c in
                             ("CLEAN_AVOID_STOP", "CLEAN_AVOID_PLAN", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP",
                              "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED", "CLEAN_LEG_REFUSED")}}


def run_h4_judge(run: Path) -> tuple[dict, dict]:
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "h4.jsonl"
        p = subprocess.run([sys.executable, str(H4_JUDGE), str(run), "--json", str(out)], capture_output=True,
                           text=True)
        if not out.exists():
            raise RuntimeError(f"h4_judge.py rc={p.returncode}: {p.stderr.strip()[-400:]}")
        lines = [json.loads(x) for x in out.read_text(encoding="utf-8").splitlines() if x.strip()]
    if len(lines) < 2 or not lines[-1].get("summary"):
        raise RuntimeError("h4_judge.py wrote no run line and summary line")
    return lines[0], lines[-1]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--mode", choices=cj.MODES, default=os.environ.get("CA_JUDGE_MODE") or "around",
                    help="edge면 청소 로봇 가장자리 항목 h · j를 더한다. 다른 모드는 항목이 같다")
    a = ap.parse_args(argv)
    out = {"run": a.run.name, "scene": "h4", "mode": a.mode}
    try:
        p = subprocess.run([sys.executable, str(H4_JUDGE), "--check", str(a.run)], capture_output=True, text=True)
        check = json.loads(p.stdout.strip().splitlines()[-1]) if p.stdout.strip() else {}
        if p.returncode == 3:
            out.update(verdict="invalid", why=check.get("invalid") or ["h4_judge --check rc 3"])
        elif p.returncode != 0:
            raise RuntimeError(f"h4_judge.py --check rc={p.returncode}: {p.stderr.strip()[-400:]}")
        else:
            row, total = run_h4_judge(a.run)
            import dock_check  # team_dev_sync/g4
            dock = dock_check.main(a.run)
            cleaner = cleaner_facts(a.run)
            out.update(combine(total, row, dock.get("items") if dock.get("verdict") in ("PASS", "FAIL") else None,
                               cleaner, edge=a.mode == "edge"))
            out["facts"] = {"h4_row": row, "dock": dock.get("record", dock.get("why")), "cleaner": cleaner}
    except Exception as exc:  # 도구 오류는 끝 코드 5로
        out.update(verdict="tool_error", why=[repr(exc)])
    out = cj._clean(out)
    text = json.dumps(out, ensure_ascii=False)
    print(text)
    if a.json:
        a.json.write_text(text + "\n", encoding="utf-8")
    return cj.exit_code(out["verdict"])


if __name__ == "__main__":
    sys.exit(main())
