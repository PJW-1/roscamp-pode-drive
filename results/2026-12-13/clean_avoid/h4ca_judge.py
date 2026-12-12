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
- 청소 로봇 a: pode3 참 자세 발자국과 벽 · 진열대 최소 틈 > 0, 판 전체(이 판에는 놓는 물체가 없다).
- 청소 로봇 e: CLEAN_LAPS_END가 있다. g: CLEAN_STUCK 0(h4 clean_stuck_sum_0과 같은 셈을 bag 사건으로 한 번 더).
무효(h4_judge.py --check: fleet_record 없음 · MEMSTOP · 실시간 비 < 0.9 또는 없음 · 가드 멈춤)면 끝 코드 5.
"""
from __future__ import annotations

import argparse
import json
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


def combine(h4_total: dict, h4_row: dict, dock_items: dict | None, cleaner: dict) -> dict:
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
    v = cj._all(items.values())
    verdict = {True: "pass", False: "fail", None: "undetermined"}[v]
    return {"verdict": verdict, "items": items, "record": {**record, "cleaner_o_in_s": t},
            "why": [f"{k} not judged" for k, x in items.items() if x is None]}


def cleaner_facts(run: Path) -> dict:
    truth, events, _ = gc.load_bag(run, [cs.CLEANER], cs.CLEANER)
    seq = sorted(truth[cs.CLEANER])
    mine = [e for e in events if e[2] == cs.CLEANER]
    solid = gc.solid_gap_fn()
    t_end = max([s[0] for s in seq[-1:]] + [e[0] for e in events[-1:]], default=None)
    return {"solid_min_gap": min((solid(x, y, yaw) for _, x, y, yaw in seq), default=None),
            "truth_max_gap": None if not seq else cj.max_gap([s[0] for s in seq], seq[0][0], t_end),
            "laps_end": next((t for t, c, _, _ in mine if c == "CLEAN_LAPS_END"), None),
            "clean_stuck": sum(1 for e in mine if e[1] == "CLEAN_STUCK"), "n_truth": len(seq),
            "avoid_counts": {c: sum(1 for e in mine if e[1] == c) for c in
                             ("CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY",
                              "CLEAN_SKIPPED", "CLEAN_LEG_REFUSED")}}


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
    a = ap.parse_args(argv)
    out = {"run": a.run.name, "scene": "h4"}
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
                               cleaner))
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
