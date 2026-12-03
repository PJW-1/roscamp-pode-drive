"""청소 로봇이 O_IN 앞에 선 총 초와 운반 로봇이 O_IN을 기다린 초를 판마다 낸다 (기준 문서 2절의 바꾼 O_IN 항목).

쓰는 법: python3 o_in_wait.py <판 폴더 루트> [...]
- 청소 로봇이 선 초: 관제가 받은 청소 로봇 상태에서 이어진 보고 사이 이동이 0.005 m 미만이고 O_IN까지 NEAR_M 안인 구간 가운데
  MIN_S보다 긴 구간의 길이 합. 시뮬 UNTIL_S까지 시작한 구간만 센다(UNTIL_S에서 자른다).
- 운반 로봇이 기다린 초: 운반 로봇의 ZONE_WAIT 사건 가운데 O_IN을 기다린 것부터 그 로봇의 다음 ZONE_GRANTED까지.
"""
import json
import math
import sys
from pathlib import Path

O_IN = (0.49, 0.625)
NEAR_M, MIN_S, UNTIL_S, STILL_M = 0.40, 3.0, 245.0, 0.005


def cleaner_wait_s(rec, cleaners, until=UNTIL_S):
    total, parts = 0.0, []
    for name in cleaners:
        seq = [(r["t"], r["args"][1], r["args"][2]) for r in rec
               if r.get("in") == "on_robot_state" and r["args"][0] == name and r["t"] <= until]
        start = None
        for (t, x, y), nxt in zip(seq, seq[1:] + [None]):
            still = (nxt is not None and math.hypot(nxt[1] - x, nxt[2] - y) < STILL_M
                     and math.hypot(x - O_IN[0], y - O_IN[1]) < NEAR_M)
            if still:
                start = t if start is None else start
                continue
            if start is not None and t - start > MIN_S:
                total += t - start
                parts.append((round(start, 1), round(t - start, 1)))
            start = None
    return round(total, 1), parts


def transport_wait_s(rec, cleaners, until=UNTIL_S):
    waiting, total = {}, 0.0
    for r in rec:
        if r.get("out") != "EventOut" or r.get("robot") in cleaners or not r.get("robot"):
            continue
        if r["t"] > until:
            break
        if r["code"] == "ZONE_WAIT" and "O_IN" in r.get("detail", ""):
            waiting.setdefault(r["robot"], r["t"])
        elif r["code"] == "ZONE_GRANTED" and r["robot"] in waiting:
            total += r["t"] - waiting.pop(r["robot"])
    return round(total + sum(until - t for t in waiting.values()), 1)


def one(run):
    rec = [json.loads(line) for line in open(run / "fleet_record.jsonl") if line.startswith("{")]
    cleaners = set(rec[0].get("cleaners") or ["pode3"])
    rec = [r for r in rec if "t" in r]
    wait, parts = cleaner_wait_s(rec, cleaners)
    return {"run": run.name, "last_t": round(rec[-1]["t"], 1), "cleaner_at_o_in_s": wait, "parts": parts,
            "transport_waits_o_in_s": transport_wait_s(rec, cleaners)}


if __name__ == "__main__":
    for root in map(Path, sys.argv[1:]):
        runs = sorted((p for p in root.iterdir() if p.is_dir() and (p / "fleet_record.jsonl").exists()),
                      key=lambda p: int(p.name.split("_")[0]))
        out = [one(run) for run in runs]
        print(f"== {root.name}")
        for o in out:
            print(f"{o['run']:10s} 끝 {o['last_t']:6.1f} s  청소 로봇 O_IN 앞 {o['cleaner_at_o_in_s']:5.1f} s "
                  f"{o['parts']}  운반 대기 {o['transport_waits_o_in_s']} s")
        (Path(__file__).resolve().parent / f"o_in_wait_{root.name}.json").write_text(
            json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
