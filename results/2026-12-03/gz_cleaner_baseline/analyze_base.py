"""main 기준 Gazebo 판 분석: python3 analyze_base.py <판 폴더 루트>   (레포 뿌리에서, ROS와 빌드를 source하고)

기준 문서 docs/gz_cleaner_baseline_criteria_2026-12-03.md 3 · 4절의 항목을 판마다 낸다.
root/summary.json과 root/table.md를 쓴다. run_* = 쓸 판, discard_* · nocheck_* = 버린 판(같이 적는다).
"""
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "pc/fleet_core"))
sys.path.insert(0, str(REPO / "results/2026-12-02/cleaner_v7_stuck/gz"))
sys.path.insert(0, str(HERE))
import analyze_gz as gz  # noqa: E402
import band_lengths as bl  # noqa: E402

LAP = re.compile(r"lap 1 in ([\d.]+) s: (\d+)/(\d+) lines.*covered ([\d.]+) of the clean grid")
BLOCK = {"BLOCKED", "BLOCKED_WAIT", "BLOCK_CONFIRMED", "ZONE_MARKED_BLOCKED"}
BARS = {"cov_each": 0.90, "cov_mean": 0.917, "lap_each": 335.0, "lap_mean": 311.0}


def analyze(run):
    rec = gz.record(run / "fleet_record.jsonl")
    head = rec[0]
    cleaners = set(head.get("cleaners") or ["pode3"])
    ev = [r for r in rec if r.get("out") == "EventOut"]
    meta = (run / "run_meta.txt").read_text(encoding="utf-8")
    ships = sum(r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED" for r in rec)
    lap = next((LAP.search(r["detail"]) for r in ev if r["code"] == "CLEAN_LAP_DONE"
                and r.get("robot") in cleaners), None)
    check = json.loads((run / "fleet_check.json").read_text()) if (run / "fleet_check.json").exists() else {}
    tr = gz.truth(run / "bag") if (run / "bag").exists() else None
    g = gz.gaps(tr) if tr else None
    meet = gz.meetings(tr) if tr else []
    # 운반 로봇 막힘: 같은 로봇의 막힘 사건이 앞 10 s 안에 없던 것을 시작으로 센다
    last, onsets, codes = {}, 0, {}
    for r in ev:
        if r["code"] in BLOCK and r.get("robot") not in cleaners:
            codes[r["code"]] = codes.get(r["code"], 0) + 1
            if r["t"] - last.get(r["robot"], -1e9) > 10.0:
                onsets += 1
            last[r["robot"]] = r["t"]
    bands = bl.measure(run / "fleet_record.jsonl")
    return {
        "run": run.name,
        "rtf": check.get("real_time_factor"),
        "reached_end": "stop: ships" in meta,
        "record_last_t": round(max(r.get("t", 0) for r in rec[1:]), 1),
        "ships": ships,
        "lap_s": float(lap[1]) if lap else None,
        "lines": f"{lap[2]}/{lap[3]}" if lap else None,
        "covered": float(lap[4]) if lap else None,
        "gaps": g,
        "touch_samples": sum(m["touch_n"] for m in meet),
        "clean_home": [(round(r["t"], 1), r["detail"]) for r in ev
                       if r["code"] == "CLEAN_HOME" and r.get("robot") in cleaners],
        "clean_stuck": [(round(r["t"], 1), r["detail"]) for r in ev
                        if r["code"] == "CLEAN_STUCK" and r.get("robot") in cleaners],
        "clean_yield": sum(r["code"] == "CLEAN_YIELD" for r in ev),
        "bands": bands,
        "transport_block_onsets": onsets,
        "transport_block_codes": codes,
        "warn_error": sum(r["level"] in ("WARN", "ERROR") for r in ev),
        "move_plans": sum(r.get("in") == "on_move_plan" for r in rec),
    }


def contact_ok(row):
    g = row["gaps"]
    return (g is not None and all(g[k]["gap_m"] is not None and g[k]["gap_m"] > 0
                                  for k in ("robots", "wall", "shelf")) and row["touch_samples"] == 0)


def main(root):
    root = Path(root)
    runs = sorted(root.glob("run_*"), key=lambda p: int(p.name.split("_")[1]))
    dropped = sorted([*root.glob("discard_*"), *root.glob("nocheck_*")], key=lambda p: int(p.name.split("_")[1]))
    rows = [analyze(r) for r in runs]
    drop_rows = [analyze(r) for r in dropped]
    lines = ["| 판 | 실시간 비 | 판 끝 도달 | 출고 | 한 바퀴 s | 줄 | 덮은 비율 | 최소 틈 로봇 · 벽 · 진열대 m | 엇갈린 표본 "
             "| CLEAN_HOME · STUCK | 운반 막힘 시작 | CLEAN_YIELD | 받은 경로 메시지 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows + drop_rows:
        g = r["gaps"] or {}
        gap = " · ".join(str((g.get(k) or {}).get("gap_m")) for k in ("robots", "wall", "shelf"))
        lines.append(f"| {r['run']} | {r['rtf']} | {'예' if r['reached_end'] else '아니오'} | {r['ships']} | {r['lap_s']} "
                     f"| {r['lines']} | {r['covered']} | {gap} | {r['touch_samples']} "
                     f"| {len(r['clean_home'])} · {len(r['clean_stuck'])} | {r['transport_block_onsets']} "
                     f"| {r['clean_yield']} | {r['move_plans']} |")
    laps = [r["lap_s"] for r in rows if r["lap_s"] is not None]
    covs = [r["covered"] for r in rows if r["covered"] is not None]
    verdict = {
        "runs": len(rows), "dropped": [(r["run"], r["rtf"]) for r in drop_rows],
        "deadlock_runs": [r["run"] for r in rows if not r["reached_end"]],
        "contact_runs": [r["run"] for r in rows if not contact_ok(r)],
        "ship_short_runs": [r["run"] for r in rows if r["ships"] < 8],
        "cov_low_runs": [r["run"] for r in rows if r["covered"] is None or r["covered"] < BARS["cov_each"]],
        "lap_long_runs": [r["run"] for r in rows if r["lap_s"] is None or r["lap_s"] > BARS["lap_each"]],
        "cov_mean": round(sum(covs) / len(covs), 4) if covs else None,
        "lap_mean": round(sum(laps) / len(laps), 1) if laps else None,
    }
    verdict["pass"] = bool(rows) and not any(verdict[k] for k in (
        "deadlock_runs", "contact_runs", "ship_short_runs", "cov_low_runs", "lap_long_runs")) \
        and verdict["cov_mean"] is not None and verdict["cov_mean"] >= BARS["cov_mean"] \
        and verdict["lap_mean"] is not None and verdict["lap_mean"] <= BARS["lap_mean"]
    lines += ["", "판정: " + json.dumps(verdict, ensure_ascii=False)]
    lines += ["", "CLEAN_HOME · CLEAN_STUCK 순간 띠 길이(이름 붙은 운반 로봇): 시각, 사건, 로봇, 실제 경로 띠 m, 곧은 선 띠 m, "
              "받은 경로 m, 경로 씀"]
    for r in rows + drop_rows:
        b = r["bands"]
        if not b["same_as_recorded"]:
            lines.append(f"- {r['run']}: 재생 다름(길이 안 냄)")
            continue
        for e in b["events"]:
            x = e["transports"].get(e["named"], {})
            lines.append(f"- {r['run']} {e['t']:.1f} {e['code']} {e['named']}: {x.get('plan')} · {x.get('straight')} · "
                         f"{x.get('received_len')} · {x.get('plan_used')}")
    (root / "table.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (root / "summary.json").write_text(json.dumps({"verdict": verdict, "runs": rows, "dropped": drop_rows},
                                                  ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main(sys.argv[1])
