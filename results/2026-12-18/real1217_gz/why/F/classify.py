#!/usr/bin/env python3
"""헛걸음(waste.py)을 "보내기 전에 알 수 있었나"로 가른다: python classify.py <out 폴더> [판...]
먼저 detours.py(관제 다시 넣기)와 bagcheck.py(bag 전역 비용 지도)를 돌려 이 파일 곁에 bag_<판>.json이 있어야 한다.
가르는 규칙(앞에서부터 처음 맞는 것):
  K1a 관제 기록: 보낼 때 job.avoid_seen(앞서 줄 앞에서 멈출 때 모은 물체 칸)이 복귀점에서 줄 앞 look 안 몸 자리에 걸림
  K1b 관제 비용 지도: 보낼 때 on_costmap으로 같은 줄 앞 검사(_avoid_ahead, look 0.20 m)를 복귀점에서 돌리면 걸림
  K3  로봇 비용 지도로만: 위 둘은 아니고 bag 지도(상자 자리 치명 칸)로만 걸림
  K2  줄 앞 막힘은 아니지만 보낼 때 앎: 복귀점에서 줄 끝까지 남은 길이 SMALL_M 이하
  K4  알 수 없었음, 움직이는 로봇: 다리가 비키기 · 집으로(CLEAN_YIELD · CLEAN_HOME)로 끊김
  K5  알 수 없었음, 그 밖(보낼 때 지도 · 기록에 없던 면, 가는 길에서 BLOCKED)
H: 보냈다 세웠다(1.5 s 안에 'CLEAN_YIELD stops for'로 끊긴 것)는 표시만 따로 한다."""
import json
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
SMALL_M = 0.11
NAMES = {"K1a": "관제 기록(avoid_seen)", "K1b": "관제 비용 지도만", "K3": "로봇 비용 지도로만",
         "K2": "조각 작음(보낼 때 앎)", "K4": "움직이는 로봇", "K5": "그 밖(알 수 없음)"}


def kind(h, d):
    if d.get("seen_hit"):
        return "K1a"
    if d.get("pre_hit"):
        return "K1b"
    if d.get("bag_c100") and d["bag_c100"][0] <= 0.20:
        return "K3"
    if d.get("line_left_m") is not None and d["line_left_m"] <= SMALL_M:
        return "K2"
    if h["why"].startswith(("CLEAN_YIELD", "CLEAN_HOME")):
        return "K4"
    return "K5"


def main():
    out, runs = Path(sys.argv[1]), sys.argv[2:] or ["run1", "box3_1", "box3_2", "box3_3"]
    total = defaultdict(lambda: [0, 0.0])
    for run in runs:
        ds = json.loads((HERE / f"bag_{run}.json").read_text(encoding="utf-8"))
        rows = json.loads((out / run / "waste.json").read_text(encoding="utf-8"))["cleaner"]
        per = defaultdict(lambda: [0, 0.0])
        print(f"== {run}")
        for h in (r for r in rows if r["kind"] == "헛걸음"):
            d = min(ds, key=lambda d: abs(d["t"] - h["t0"]))
            k = kind(h, d)
            both = "+b" if k == "K1a" and d.get("pre_hit") else ""
            mark = " H" if h["why"].startswith("CLEAN_YIELD stops for") and h["s"] < 1.5 else ""
            print(f"  {h['t0']:6.1f} {h['s']:5.1f} s  줄 {d['line']:2d} {'다시 시도' if d['retry'] else '첫 바퀴  '}"
                  f"  남은 줄 {d.get('line_left_m')} m  {k}{both}{mark}  seen={d.get('seen_hit')} pre={d.get('pre_hit')}"
                  f" bag={d.get('bag_c100')}  | {h['why'][:70]}")
            for key in (run, "all"):
                (per if key == run else total)[k][0] += 1
                (per if key == run else total)[k][1] += h["s"]
        print("   ", ", ".join(f"{NAMES[k]} {n}번 {s:.1f} s" for k, (n, s) in sorted(per.items())))
    print("== 모두:", ", ".join(f"{NAMES[k]} {n}번 {s:.1f} s" for k, (n, s) in sorted(total.items())))


main()
