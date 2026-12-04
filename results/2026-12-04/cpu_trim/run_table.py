#!/usr/bin/env python3
"""12-04 CPU 판 하나의 표 줄을 낸다(읽기만). 셈 방법은 판을 돌리기 전에 정했다(README 2절).

    source /opt/ros/jazzy/setup.bash
    python3 run_table.py --tag 1204_mux1 --launch robot/launch_HHMMSS.log [--bag robot/1204_mux1] [--ctl G]

- compute_ms: 로봇 bag이 있으면 그것, 없으면 runs/pcbag_<TAG>. timing_report.py와 같은 요약(nearest-rank).
- 주기 놓침 (가): launch 로그 전체의 "Control loop missed its desired rate" 줄 수.
- 주기 놓침 (나): 그 가운데 Nav2 goal 구간 창 안의 줄 수. 창은 로봇 bag의 /<ns>/plan 수신 시각을
  GAP_S 넘게 벌어지면 끊어 묶고 양 끝에 PAD_S를 더한 것이다. G 판과 RPP 판에 같은 방법을 쓴다.
- 보드 CPU: top_avg.py와 같다. 창은 run 로그의 "관제 시작" ~ Ctrl+C 1초 앞.
- 몰림 초: 같은 창에서 top 한 칸의 polkitd %CPU 합이 BURST_PCT 이상인 초. 3초 넘게 떨어지면 다른 몰림이다.
"""
import argparse
import re
import sys
from datetime import datetime, timedelta
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[2] / "tools" / "mppi_timing"))
import top_avg  # noqa: E402

GAP_S = 3.0
PAD_S = 1.0
BURST_PCT = 5.0
MISS_RE = re.compile(r"\[(\d{9,}\.\d+)\].*Control loop missed its desired rate")
THR_RE = re.compile(r"throttled=(0x[0-9a-fA-F]+) temp=([\d.]+)")


def missed_times(lines):
    return [float(m.group(1)) for m in map(MISS_RE.search, lines) if m]


def missed_all(lines):
    return sum(1 for line in lines if "Control loop missed its desired rate" in line)


def compute_row(vals):
    """compute_ms 요약과 기준 판정(p95 25 ms 이하, 50 ms 초과 0). 판정은 반올림하지 않은 값으로 한다."""
    import timing_report as tr
    s = tr.summarize_samples("G", vals, 50.0)
    if not s:
        return {"n": 0}
    return {"n": s.n, "p50": round(s.p50, 3), "p95": round(s.p95, 3), "max": round(s.max, 3),
            "over50": s.over_slow, "p95_ok": s.p95 <= 25.0, "over_ok": s.over_slow == 0}


def windows(stamps, gap=GAP_S, pad=PAD_S):
    out, start, last = [], None, None
    for t in sorted(stamps):
        if start is None:
            start = t
        elif t - last > gap:
            out.append((start - pad, last + pad))
            start = t
        last = t
    if start is not None:
        out.append((start - pad, last + pad))
    return out


def count_in(times, wins):
    return sum(1 for t in times if any(a <= t <= b for a, b in wins))


def _sec(hms):
    return datetime.strptime(hms, "%H:%M:%S")


def bursts(frames, t_from, t_to, pct=BURST_PCT):
    def use(fr, name):
        return sum(v for (_, n), v in fr["procs"].items() if n == name)
    sel = [f for f in frames[1:] if t_from <= f["t"] <= t_to]
    hot = [f for f in sel if use(f, "polkitd") >= pct]
    groups = []
    for f in hot:
        if not groups or (_sec(f["t"]) - _sec(prev)).total_seconds() > 3:
            groups.append(f["t"])
        prev = f["t"]
    gaps = [int((_sec(b) - _sec(a)).total_seconds()) for a, b in zip(groups, groups[1:])]
    return {"seconds": len(hot), "groups": groups, "gaps_s": gaps,
            "sshd_seconds": sum(1 for f in hot if use(f, "sshd") > 0)}


def run_log(lines):
    out = {"from": None, "to": None, "throttle_start": None, "throttle_end": None}
    for line in lines:
        t = line[:8]
        if "== 관제 시작" in line:
            out["from"] = t
        elif line[9:].startswith("Ctrl+C") and out["to"] is None:
            out["to"] = (_sec(t) - timedelta(seconds=1)).strftime("%H:%M:%S")
        m = THR_RE.search(line)
        if m:
            out["throttle_start" if "throttle 시작" in line else "throttle_end"] = f"{m.group(1)} {m.group(2)}"
    return out


def plan_stamps(bag, ns):
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""), rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[f"/{ns}/plan"]))
    out = []
    while reader.has_next():
        out.append(reader.read_next()[2] / 1e9)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--launch", required=True, type=Path)
    ap.add_argument("--bag", type=Path, help="로봇 bag 폴더(없으면 주기 놓침 (나)는 '창 없음')")
    ap.add_argument("--pc-bag", type=Path, help="PC bag 폴더(기본 runs/pcbag_<TAG>)")
    ap.add_argument("--ctl", default="G", choices=["G", "RPP"])
    ap.add_argument("--ns", default="pode2")
    ap.add_argument("--dir", type=Path, default=HERE, help="robot/ · runs/가 있는 폴더")
    a = ap.parse_args(argv)
    rl = run_log((a.dir / "runs" / f"run_{a.tag}.log").read_text(errors="replace").splitlines())
    lines = a.launch.read_text(errors="replace").splitlines()
    miss = missed_times(lines)
    row = {"tag": a.tag, "ctl": a.ctl, "miss_all": missed_all(lines)}
    if a.bag:
        wins = windows(plan_stamps(a.bag, a.ns))
        row["miss_legs"] = count_in(miss, wins)
        row["legs"] = " ".join(f"{datetime.fromtimestamp(x):%H:%M:%S}~{datetime.fromtimestamp(y):%H:%M:%S}" for x, y in wins)
    else:
        row["miss_legs"] = "창 없음"
    if a.ctl == "G":
        import timing_report as tr
        src = a.bag or a.pc_bag or (a.dir / "runs" / f"pcbag_{a.tag}")
        vals = tr.read_bag_samples(src).get(f"/{a.ns}/FollowPathMPPI_G/compute_ms", [])
        row.update(compute_row(vals))
        summ = [l for l in lines if "delay_comp FollowPathMPPI_G:" in l]
        row["pred"] = summ[-1].split("delay_comp FollowPathMPPI_G:")[1].strip() if summ else "요약 줄 없음"
    top = a.dir / "robot" / f"top_{a.tag}.txt"
    if top.exists() and rl["from"] and rl["to"]:
        fr = top_avg.frames(top.read_text(errors="replace").splitlines())
        s = top_avg.summarize(fr, rl["from"], rl["to"])
        if s:
            row.update(busy_mean=round(s["busy_mean"], 1), busy_p95=round(s["busy_p95"], 1), top_n=s["n"])
        row["burst"] = bursts(fr, rl["from"], rl["to"])
    row.update(window=f'{rl["from"]}~{rl["to"]}', throttle_start=rl["throttle_start"], throttle_end=rl["throttle_end"])
    for k, v in row.items():
        print(f"{k}: {v}")


if __name__ == "__main__":
    main()
