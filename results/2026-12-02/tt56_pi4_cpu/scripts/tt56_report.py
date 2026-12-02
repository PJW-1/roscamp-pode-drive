#!/usr/bin/env python3
"""TT-56 판마다 정지 · 주행 창의 CPU를 낸다(TT56_prereg.md의 창 정의).
    python3 tt56_report.py TAG [TAG ...]
창: 정지 = 판 로그 "정지 시작" + 5 s ~ "정지 끝", 주행 = legs 첫 구간 시작 ~ 마지막 구간 끝(PC 시각).
로봇 기록은 로봇 시각이라 robot/clock_<TAG>.txt(줄마다 "pc_epoch robot_epoch")의 차이 중앙값으로 맞춘다.
- pidstat(-u -h 1, 줄마다 epoch): 프로세스별 %CPU(한 코어 기준). pode_fsm_node, component_conta, ros2(녹화기) 등
- cpu_log CSV: 보드 CPU · 온도 · 쓰로틀. t_s 0은 robot/cpu_<TAG>.start(로봇 epoch)
"""
import csv
import os
import datetime as dt
import re
import statistics as st
import sys
from collections import defaultdict
from pathlib import Path

# 판 로그 · 구간 기록 폴더(TT56_RUNS)와 로봇 기록 폴더(TT56_ROBOT). 기본은 측정 폴더 배치
HERE = Path(os.environ.get("TT56_RUNS", Path(__file__).resolve().parent))
ROBOT = Path(os.environ.get("TT56_ROBOT", HERE / "robot"))
DAY = None  # 측정한 날: 구간 기록 첫 줄의 날짜


def hms(s):
    return dt.datetime.combine(DAY, dt.time.fromisoformat(s)).timestamp()


def windows(tag):
    log = (HERE / f"run_{tag}.log").read_text().splitlines()
    legs = (HERE / f"legs_{tag}.txt").read_text().splitlines()
    global DAY
    DAY = dt.date.fromisoformat(legs[0][:10])
    still0 = next(hms(x[:8]) for x in log if x[9:].startswith("정지 시작"))
    still1 = next(hms(x[:8]) for x in log if x[9:].startswith("정지 끝"))
    leg = [x for x in legs if re.search(r" (A|B) -> ", x)]
    # 구간 줄 시각은 끝 시각(초 단위). 걸린 초를 빼서 구간 시작을 얻는다
    # FROM_LEG=1이면 첫 구간(판마다 출발점이 다를 수 있음)을 빼고 둘째 구간부터 잰다
    k = int(os.environ.get("FROM_LEG", "0"))
    secs = float(re.search(r"\) ([\d.]+) s ", leg[k]).group(1))
    return (still0 + 5, still1), (hms(leg[k][:8]) - secs, hms(leg[-1][:8])), leg


def offset(tag):
    pairs = [line.split() for line in (ROBOT / f"clock_{tag}.txt").read_text().split("\n") if line.strip()]
    return st.median(float(r) - float(p) for p, r in pairs)


def pidstat(tag):
    rows = []
    day = DAY
    for line in (ROBOT / f"pidstat_{tag}.txt").read_text().splitlines():
        f = line.split()
        if len(f) == 11 and f[1] in ("AM", "PM") and f[3].isdigit():
            # 12시간 표기(로봇 로캘): "12:13:24 PM UID PID %usr %system %guest %wait %CPU CPU Command"
            t = dt.datetime.strptime(f"{day} {f[0]} {f[1]}", "%Y-%m-%d %I:%M:%S %p").timestamp()
            rows.append((t, f[10], float(f[8])))
        elif len(f) == 10 and f[0].replace(".", "").isdigit() and f[2].isdigit():
            rows.append((float(f[0]), f[9], float(f[7])))  # epoch 표기
    return rows


def mean_p50(v):
    return f"{st.mean(v):.1f} / {st.median(v):.1f}" if v else "-"


def main():
    for tag in sys.argv[1:]:
        (s0, s1), (d0, d1), leg = windows(tag)
        off = offset(tag)
        ps = pidstat(tag)
        cpu = list(csv.DictReader(open(ROBOT / f"cpu_{tag}.csv")))
        c0 = float((ROBOT / f"cpu_{tag}.start").read_text())
        ok = sum("SUCCEEDED" in x for x in leg)
        print(f"== {tag}: 구간 {ok}/{len(leg)} 성공, 로봇 시계 − PC {off:+.2f} s")
        print("   창 | pode_fsm 평균/p50 | Nav2 컨테이너 | 녹화기(ros2) | 보드 | 온도 · 쓰로틀  (%, 한 코어 기준, 보드는 4코어 평균)")
        for name, (a, b) in (("정지", (s0, s1)), ("주행", (d0, d1))):
            ra, rb = a + off, b + off
            per = defaultdict(lambda: defaultdict(float))  # 초마다 명령 이름별 합
            for t, cmd, pct in ps:
                if ra <= t <= rb:
                    per[cmd][int(t)] += pct
            secs = int(rb) - int(ra)

            def series(prefix):
                keys = [k for k in per if k.startswith(prefix)]
                return [sum(per[k].get(s, 0.0) for k in keys) for s in range(int(ra) + 1, int(rb))]
            board = [float(r["cpu_pct"]) for r in cpu
                     if r["kind"] == "board" and ra <= c0 + float(r["t_s"]) <= rb]
            temps = [float(r["temp_c"]) for r in cpu
                     if r["kind"] == "board" and r["temp_c"] and ra <= c0 + float(r["t_s"]) <= rb]
            thr = sorted({r["throttled"] for r in cpu
                          if r["kind"] == "board" and ra <= c0 + float(r["t_s"]) <= rb})
            print(f"   {name} {secs} s | {mean_p50(series('pode_fsm'))} | {mean_p50(series('component_c'))}"
                  f" | {mean_p50(series('ros2'))} | {mean_p50(board)}"
                  f" | {min(temps, default=0):.1f}~{max(temps, default=0):.1f} °C {thr}")
        top = defaultdict(float)
        for t, cmd, pct in ps:
            if d0 + off <= t <= d1 + off:
                top[cmd] += pct
        n = max(int(d1 - d0), 1)
        print("   주행 중 상위:", ", ".join(f"{k} {v / n:.1f}" for k, v in sorted(top.items(), key=lambda kv: -kv[1])[:8]))


if __name__ == "__main__":
    main()
