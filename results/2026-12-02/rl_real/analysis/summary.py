"""RL 실물 판의 상태 전이, RL 호출 시간, CPU를 낸다.
  source /opt/ros/jazzy/setup.bash && source <fleet_interfaces가 있는 install>/setup.bash
  zstd -d ../robot/pode2/*/*.mcap.zst  (처음 한 번)
  python3 summary.py 1202_rl_a:launch_182319.log 1202_rl_b:launch_183117.log > summary.txt
CPU 기록에는 벽시계가 없다. bag 시작 2 s 뒤에 CPU 기록이 켜졌다고 보고 맞춘다(오차 2 s쯤, 추측).
주행 창은 첫 cmd_vel 움직임부터 마지막까지에서 30 s 넘는 빈 틈을 뺀 것이다.
"""
from __future__ import annotations

import collections
import csv
import io
import re
import subprocess
import sys
import time
from pathlib import Path

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
BAGS = HERE.parent / "robot" / "pode2"


def hms(t: float) -> str:
    return time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 10) % 10}"


def read(path: Path, want: set[str]) -> dict[str, list]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    out: dict[str, list] = {k: [] for k in want}
    while r.has_next():
        topic, data, stamp = r.read_next()
        if topic in want:
            out[topic].append((stamp * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return out


def zread(path: Path) -> str:
    """파일이 없으면 옆의 .zst를 풀어 읽는다."""
    if path.exists():
        return path.read_text(errors="replace")
    return subprocess.run(["zstd", "-dc", f"{path}.zst"], capture_output=True, check=True).stdout.decode(errors="replace")


def mean(v):
    return sum(v) / len(v) if v else float("nan")


def one(tag: str, launch: str) -> None:
    print(f"== {tag}")
    bag = read(BAGS / tag, {"/pode2/cmd_vel", "/pode2/state"})
    cmd = [(t, m.linear.x, m.angular.z) for t, m in bag["/pode2/cmd_vel"]]
    moving = [t for t, v, w in cmd if abs(v) > 0.005 or abs(w) > 0.05]
    gaps = [(a, b) for a, b in zip(moving, moving[1:]) if b - a > 30.0]
    t0, t1 = moving[0], moving[-1]
    print(f"주행 창 {hms(t0)} ~ {hms(t1)}, 뺀 틈 {[(hms(a), hms(b)) for a, b in gaps]}")
    back = [(t, v) for t, v, _ in cmd if v < -0.005]
    if back:
        print(f"후진 cmd_vel {len(back)}표본: {hms(back[0][0])} ~ {hms(back[-1][0])}, 최소 {min(v for _, v in back):.3f} m/s")
    # 상태 전이
    last = None
    for t, m in bag["/pode2/state"]:
        s = getattr(m, "state", None)
        d = getattr(m, "detail", "")
        if (s, d) != last:
            print(f"  state {hms(t)} {s} {d}")
            last = (s, d)
    # RL 호출 줄
    pat = re.compile(r"\[(\d+\.\d+)\] \[pode2\.controller_server\]: FollowPathRL: (\d+) calls, infer mean (\d+) max (\d+) us, "
                     r"call mean (\d+) max (\d+) us.*scan age ([0-9.]+) s")
    rl = []
    miss = 0
    other = []
    for line in zread(BAGS / "logs" / launch).splitlines():
        m = pat.search(line)
        if m:
            rl.append(tuple(float(x) for x in m.groups()))
        elif "Control loop missed" in line:
            miss += 1
        elif re.search(r"\[(WARN|ERROR)\]", line) and "onnxruntime" not in line:
            other.append(line)
    groups = []
    for r in rl:
        if groups and r[0] - groups[-1][-1][0] < 3.0:
            groups[-1].append(r)
        else:
            groups.append([r])
    for g in groups:
        steady = [r for r in g if r[1] > 1] or g
        print(f"  RL {hms(g[0][0])} ~ {hms(g[-1][0])}: {len(g)}줄, infer 평균 {mean([r[2] for r in steady]):.0f} us "
              f"(줄 최대 {max(r[3] for r in g):.0f}), call 평균 {mean([r[4] for r in steady]):.0f} us "
              f"(줄 최대 {max(r[5] for r in g):.0f}), scan age 최대 {max(r[6] for r in g):.2f} s")
    steady = [r for r in rl if r[1] > 1]
    if steady:
        n = sum(r[1] for r in steady)
        print(f"  RL 전체(첫 호출 줄 제외): 호출 {n:.0f}번, infer 평균 {sum(r[1] * r[2] for r in steady) / n:.0f} us, "
              f"최대 {max(r[3] for r in steady):.0f} us, call 평균 {sum(r[1] * r[4] for r in steady) / n:.0f} us, "
              f"최대 {max(r[5] for r in steady):.0f} us")
        first = [r for r in rl if r[1] == 1]
        if first:
            print(f"  goal 첫 호출 줄 {len(first)}개: infer {[int(r[3]) for r in first]} us, call {[int(r[5]) for r in first]} us")
    print(f"  주기 놓침 경고 {miss}번, 그 밖 WARN/ERROR {len(other)}줄")
    kinds = collections.Counter(re.sub(r"\[\d+\.\d+\]|\d+(\.\d+)?", "#", ln.split("]: ", 1)[-1])[:90] for ln in other)
    for k, n in kinds.most_common(8):
        print(f"    {n}x {k}")
    # CPU
    meta = yaml.safe_load((BAGS / tag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    c0 = meta["starting_time"]["nanoseconds_since_epoch"] * 1e-9 + 2.0
    rows = list(csv.DictReader(io.StringIO(zread(BAGS / "logs" / f"cpu_{tag}.csv"))))

    def inwin(ts: float) -> bool:
        t = c0 + ts
        return t0 <= t <= t1 and not any(a < t < b for a, b in gaps)

    for label, keep in (("주행 창", inwin), ("기록 전체", lambda ts: True)):
        board = [float(r["cpu_pct"]) for r in rows if r["kind"] == "board" and keep(float(r["t_s"]))]
        temp = [float(r["temp_c"]) for r in rows if r["kind"] == "board" and r["temp_c"] and keep(float(r["t_s"]))]
        thr = {r["throttled"] for r in rows if r["kind"] == "board" and keep(float(r["t_s"]))}
        proc = collections.defaultdict(list)
        for r in rows:
            if r["kind"] == "proc" and keep(float(r["t_s"])):
                proc[r["name"]].append(float(r["cpu_pct"]))
        print(f"  CPU {label}: 보드 평균 {mean(board):.0f} % (최대 {max(board):.0f}), "
              + ", ".join(f"{k} 평균 {mean(v) / 100:.2f} 코어 (최대 {max(v) / 100:.2f})" for k, v in sorted(proc.items()))
              + f", 온도 {min(temp):.1f}~{max(temp):.1f} C, throttled {sorted(thr)}")


for a in sys.argv[1:]:
    one(*a.split(":"))
