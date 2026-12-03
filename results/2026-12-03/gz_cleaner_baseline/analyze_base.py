"""main 기준 Gazebo 판 분석: python3 analyze_base.py <판 폴더 루트>   (레포 뿌리에서, ROS와 빌드를 source하고)

기준 문서 docs/gz_cleaner_baseline_criteria_2026-12-03.md 3 · 4절의 항목을 판마다 낸다.
root/summary.json과 root/table.md를 쓴다. run_* = 쓸 판, discard_* · nocheck_* · aborted_* = 버린 판(같이 적는다).
값이 없거나 검사를 못 하면 합격으로 치지 않는다.
"""
import json
import math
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
TRUTH_GAP_S = 1.0  # 참 자세 표본 사이가 이보다 벌면 그 판은 접촉 검사를 못 한 것으로 친다
TRUTH_EDGE_S = 5.0  # 참 자세가 기록 시작 · 끝에서 이보다 멀면 마찬가지


def truth_cover(tr, t_end):
    """로봇마다 참 자세가 판 전체를 빈틈 없이 덮는가. (덮음, 까닭 목록)."""
    why = []
    for n in gz.ROBOTS:
        seq = tr.get(n) or []
        if not seq:
            why.append(f"{n}: no truth")
            continue
        ts = [s[0] for s in seq]
        hole = max((b - a for a, b in zip(ts, ts[1:])), default=0.0)
        if ts[0] > TRUTH_EDGE_S or ts[-1] < t_end - TRUTH_EDGE_S or hole > TRUTH_GAP_S:
            why.append(f"{n}: truth {ts[0]:.1f}~{ts[-1]:.1f} s, largest hole {hole:.2f} s, record ends {t_end:.1f} s")
    return not why, why


def full_gaps(tr):
    """표본을 거르지 않은 최소 틈(m): 로봇마다 모든 표본의 벽 · 진열대 틈, 로봇 쌍은 앞 로봇 표본마다 뒤 로봇의 바로 앞 표본."""
    x0, y0, x1, y1 = gz.SITE.bounds()
    shelves = [(gz.rect(r), r) for r in gz.SITE.shelves]
    best = {"robots": (math.inf, None, None), "wall": (math.inf, None, None), "shelf": (math.inf, None, None)}
    for n in gz.ROBOTS:
        for t, x, y, yaw in tr.get(n) or []:
            poly = gz.body(x, y, yaw)
            wall = min(min(px - x0, x1 - px, py - y0, y1 - py) for px, py in poly)
            if wall < best["wall"][0]:
                best["wall"] = (wall, round(t, 2), n)
            for sh, r in shelves:
                if r[0] - 0.15 <= x <= r[2] + 0.15 and r[1] - 0.15 <= y <= r[3] + 0.15:
                    g = gz.poly_gap(poly, sh)
                    if g < best["shelf"][0]:
                        best["shelf"] = (g, round(t, 2), n)
    # 로봇 쌍은 양쪽 표본 시각 모두에서 잰다(한쪽 시각에서만 재면 다른 쪽 표본 사이를 놓친다)
    for a in gz.ROBOTS:
        for b in gz.ROBOTS:
            if a == b:
                continue
            seq, j = tr.get(b) or [], 0
            if not seq:
                continue
            for t, x, y, yaw in tr.get(a) or []:
                while j + 1 < len(seq) and seq[j + 1][0] <= t:
                    j += 1
                if math.dist((x, y), seq[j][1:3]) < 0.30:
                    g = gz.poly_gap(gz.body(x, y, yaw), gz.body(*seq[j][1:]))
                    if g < best["robots"][0]:
                        best["robots"] = (g, round(t, 2), "-".join(sorted((a, b))))
    return {k: {"gap_m": None if v[0] == math.inf else round(v[0], 4), "raw": v[0], "t": v[1], "who": v[2]}
            for k, v in best.items()}


def analyze(run):
    row = {"run": run.name, "problems": []}
    meta_path = run / "run_meta.txt"
    meta = meta_path.read_text(encoding="utf-8") if meta_path.exists() else ""
    row["reached_end"] = "reached: ships" in meta or "stop: ships" in meta
    check = json.loads((run / "fleet_check.json").read_text()) if (run / "fleet_check.json").exists() else {}
    row["rtf"] = check.get("real_time_factor")
    rec_path = run / "fleet_record.jsonl"
    if not rec_path.exists():
        row["problems"].append("no fleet_record.jsonl")
        return row
    rec = gz.record(rec_path)
    if len(rec) < 2:
        row["problems"].append(f"fleet_record.jsonl has {len(rec)} lines")
        return row
    cleaners = set(rec[0].get("cleaners") or ["pode3"])
    ev = [r for r in rec if r.get("out") == "EventOut"]
    t_end = max(r.get("t", 0) for r in rec[1:])
    lap = next((LAP.search(r["detail"]) for r in ev if r["code"] == "CLEAN_LAP_DONE"
                and r.get("robot") in cleaners), None)
    last, onsets, codes = {}, 0, {}
    for r in ev:
        if r["code"] in BLOCK and r.get("robot") not in cleaners:
            codes[r["code"]] = codes.get(r["code"], 0) + 1
            if r["t"] - last.get(r["robot"], -1e9) > 10.0:
                onsets += 1
            last[r["robot"]] = r["t"]
    row.update({
        "clean_band_from_plan": rec[0].get("params", {}).get("clean_band_from_plan"),
        "record_last_t": round(t_end, 1),
        "ships": sum(r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED" for r in rec),
        "lap_s": float(lap[1]) if lap else None,
        "lines": f"{lap[2]}/{lap[3]}" if lap else None,
        "covered": float(lap[4]) if lap else None,
        "clean_home": [(round(r["t"], 1), r["detail"]) for r in ev
                       if r["code"] == "CLEAN_HOME" and r.get("robot") in cleaners],
        "clean_stuck": [(round(r["t"], 1), r["detail"]) for r in ev
                        if r["code"] == "CLEAN_STUCK" and r.get("robot") in cleaners],
        "clean_yield": sum(r["code"] == "CLEAN_YIELD" for r in ev),
        "transport_block_onsets": onsets, "transport_block_codes": codes,
        "warn_error": sum(r["level"] in ("WARN", "ERROR") for r in ev),
        "move_plans": sum(r.get("in") == "on_move_plan" for r in rec),
    })
    try:
        row["bands"] = bl.measure(rec_path)
    except Exception as error:  # 재생 못 함도 판 결과로 남긴다
        row["bands"] = {"same_as_recorded": False, "events": [], "error": str(error)}
    if not (run / "bag").exists():
        row["problems"].append("no bag")
        return row
    try:
        tr = gz.truth(run / "bag")
    except Exception as error:
        row["problems"].append(f"bag unreadable: {error}")
        return row
    covered, why = truth_cover(tr, t_end)
    row["truth_covered"], row["truth_problems"] = covered, why
    g = full_gaps(tr)
    row["gaps"] = {k: {kk: vv for kk, vv in v.items() if kk != "raw"} for k, v in g.items()}
    row["gaps_raw"] = {k: v["raw"] for k, v in g.items()}
    row["touch_samples"] = sum(m["touch_n"] for m in gz.meetings(tr))
    return row


def contact_ok(row):
    raw = row.get("gaps_raw")
    return (bool(row.get("truth_covered")) and raw is not None
            and math.isfinite(raw["wall"]) and raw["wall"] > 0
            # 진열대 · 로봇 쌍은 가까이 간 적이 없으면 무한대(접촉 없음)
            and raw["shelf"] > 0 and raw["robots"] > 0
            and row.get("touch_samples") == 0)


def main(root):
    root = Path(root)
    num = lambda p: int(p.name.rsplit("_", 1)[1])  # noqa: E731
    runs = sorted((p for p in root.glob("run_*") if p.is_dir()), key=num)
    dropped = sorted((p for pat in ("discard_*", "nocheck_*", "aborted_*") for p in root.glob(pat) if p.is_dir()),
                     key=num)
    rows = [analyze(r) for r in runs]
    drop_rows = [analyze(r) for r in dropped]
    lines = ["| 판 | 실시간 비 | 판 끝 도달 | 출고 | 한 바퀴 s | 줄 | 덮은 비율 | 최소 틈 로봇 · 벽 · 진열대 m | 엇갈린 표본 "
             "| 참 자세 덮음 | CLEAN_HOME · STUCK | 운반 막힘 시작 | CLEAN_YIELD | 받은 경로 메시지 | 문제 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows + drop_rows:
        g = r.get("gaps") or {}
        gap = " · ".join(str((g.get(k) or {}).get("gap_m")) for k in ("robots", "wall", "shelf"))
        lines.append(f"| {r['run']} | {r.get('rtf')} | {'예' if r['reached_end'] else '아니오'} | {r.get('ships')} "
                     f"| {r.get('lap_s')} | {r.get('lines')} | {r.get('covered')} | {gap} | {r.get('touch_samples')} "
                     f"| {r.get('truth_covered')} | {len(r.get('clean_home', []))} · {len(r.get('clean_stuck', []))} "
                     f"| {r.get('transport_block_onsets')} | {r.get('clean_yield')} | {r.get('move_plans')} "
                     f"| {'; '.join(r['problems'] + r.get('truth_problems', [])) or '-'} |")
    laps = [r["lap_s"] for r in rows if r.get("lap_s") is not None]
    covs = [r["covered"] for r in rows if r.get("covered") is not None]
    cov_mean = sum(covs) / len(covs) if covs and len(covs) == len(rows) else None
    lap_mean = sum(laps) / len(laps) if laps and len(laps) == len(rows) else None
    verdict = {
        "runs": len(rows), "dropped": [(r["run"], r.get("rtf")) for r in drop_rows],
        "deadlock_runs": [r["run"] for r in rows if not r["reached_end"]],
        "contact_runs": [r["run"] for r in rows if not contact_ok(r)],
        "ship_short_runs": [r["run"] for r in rows if (r.get("ships") or 0) < 8],
        "cov_low_runs": [r["run"] for r in rows if r.get("covered") is None or r["covered"] < BARS["cov_each"]],
        "lap_long_runs": [r["run"] for r in rows if r.get("lap_s") is None or r["lap_s"] > BARS["lap_each"]],
        "cov_mean": cov_mean, "lap_mean": lap_mean,
    }
    verdict["pass"] = (bool(rows) and not any(verdict[k] for k in (
        "deadlock_runs", "contact_runs", "ship_short_runs", "cov_low_runs", "lap_long_runs"))
        and cov_mean is not None and cov_mean >= BARS["cov_mean"]
        and lap_mean is not None and lap_mean <= BARS["lap_mean"])
    lines += ["", "판정: " + json.dumps(verdict, ensure_ascii=False)]
    lines += ["", "CLEAN_HOME · CLEAN_STUCK 순간 운반 로봇 띠 길이(* = 사건에 이름 붙은 로봇): 판, 시각, 사건, 로봇, "
              "실제 경로 띠 m, 곧은 선 띠 m, 받은 경로 m, 그 순간 받은 경로를 씀"]
    for r in rows + drop_rows:
        b = r.get("bands")
        if b is None:
            continue
        if not b["same_as_recorded"]:
            lines.append(f"- {r['run']}: 재생 다름(길이 안 냄) {b.get('error', '')}")
            continue
        for e in b["events"]:
            for n, x in e["transports"].items():
                mark = "*" if n == e["named"] else ""
                lines.append(f"- {r['run']} {e['t']:.1f} {e['code']} {mark}{n}: {x.get('plan')} · {x.get('straight')} · "
                             f"{x.get('received_len')} · {x.get('plan_used')}")
    (root / "table.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (root / "summary.json").write_text(json.dumps({"verdict": verdict, "runs": rows, "dropped": drop_rows},
                                                  ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main(sys.argv[1])
