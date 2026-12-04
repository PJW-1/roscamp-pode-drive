"""V8b 끼임 다시 셈(주 세션 손 확인, 보고서 4절 10번 ①): 창 시작을 구간 안 0.01 s 격자 전체로 넓혀 본다.
판정 도구(analyze.py)는 바꾸지 않는다. 사용: python3 v8b_recheck.py <판 폴더...>"""
import sys, math
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz/results/2026-12-05/cleaner_static_v2_gz/scripts")
import analyze as A

orig = A.stuck_onset
seen = {}

def fine(speed, odom, t0):
    odom = sorted(odom)
    o = orig(speed, odom, t0)
    best = None
    spans = A.still_spans(speed, t0)
    info = []
    for start, end in spans:
        vs = [v for t, v in odom if start <= t <= end]
        info.append((round(start, 2), round(end, 2), round(end - start, 1), len(vs),
                     round(max(vs), 3) if vs else None, round(sum(vs) / len(vs), 3) if vs else None))
        s = start
        while s + A.STOP_S <= end + 1e-9 and best is None:
            if A.wedge_window(odom, s):
                best = s
            s += 0.01
    seen["orig"], seen["fine"], seen["spans"] = o, best, info
    return o

A.stuck_onset = fine
_bo = A.scenes.board_of
A.scenes.board_of = lambda n: _bo(n.split('.discard_')[0])
for d in sys.argv[1:]:
    seen.clear()
    f = A.load(Path(d))
    print(Path(d).name, "orig_onset", seen.get("orig"), "fine_onset", seen.get("fine"))
    print("  still spans after placement (start, end, len s, odom n, odom max, odom mean):")
    for row in seen.get("spans", [])[:20]:
        print("   ", row)
