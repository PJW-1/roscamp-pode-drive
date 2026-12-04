"""G 호출을 초 칸으로 묶어 로봇 top(1초 기록)의 그 초 idle · 프로세스 CPU와 나란히 놓는다(12-04 판).
  python3 top_join.py out > out/top_join.txt
- 호출 시각은 bag 수신 시각, top 칸은 top 머리줄의 시:분:초(로봇 시계, 같은 시간대).
- 넘겨받음 표(out/takeover_<판>.csv)의 start · mid 넘겨받음이 든 초를 따로 적는다.
"""
import csv
import datetime
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CPU = HERE.parent / "cpu_trim"
sys.path.insert(0, str(CPU))
sys.path.insert(0, str(HERE.parents[1] / "2026-12-02" / "mppi_pi4_real" / "analysis"))
import top_avg  # noqa: E402
from handoff_classify import spearman  # noqa: E402

RUNS = ["1204_mux1", "1204_mux2b", "1204_mux2c", "1204_trim1b", "1204_trim2b"]
BAGS = Path("/home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags")


def hms(t: float) -> str:
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S")


def main(out_dir: str) -> None:
    from bagio import read_path
    allsec = []
    for run in RUNS:
        fr = {f["t"]: f for f in top_avg.frames((CPU / "robot" / f"top_{run}.txt").read_text(errors="replace").splitlines())}
        topic = "/pode2/FollowPathMPPI_G/compute_ms"
        calls = [(t, float(m.data)) for t, m in read_path(BAGS / run, {topic})[topic]]
        take = list(csv.DictReader(open(f"{out_dir}/takeover_{run}.csv")))
        tk = {hms(float(r["t_bag"])): r for r in take}
        sec = {}
        for t, v in calls:
            sec.setdefault(hms(t), []).append(v)
        print(f"## {run}: G 호출이 든 초 {len(sec)}개")
        for s in sorted(sec):
            f = fr.get(s)
            if not f:
                continue
            agg = {}
            for (_, n), v in f["procs"].items():
                agg[n] = agg.get(n, 0) + v
            cc = sum(v for n, v in agg.items() if n.startswith("component_conta"))
            vals = sec[s]
            row = {"run": run, "sec": s, "idle": f["idle"], "container": cc, "n": len(vals),
                   "mean": statistics.fmean(vals), "max": max(vals), "take": tk.get(s)}
            allsec.append(row)
            if row["take"] or row["max"] > 35:
                r = row["take"]
                mark = "" if not r else f" <- 넘겨받음 {r['n']}({r['kind']}, 첫 1 s 최대 {float(r['max_1s']):.1f})"
                top3 = " ".join(f"{n[:14]}:{v:.0f}" for n, v in sorted(agg.items(), key=lambda x: -x[1])[:6])
                print(f"  {s} idle {f['idle']:5.1f} | 호출 {len(vals):2d} 평균 {row['mean']:5.1f} 최대 {row['max']:5.1f} | {top3}{mark}")
    idle = [r["idle"] for r in allsec]
    print(f"\n# 묶음(다섯 판, G 호출이 든 초 {len(allsec)}개)")
    print(f"  idle p50 {statistics.median(idle):.1f} · 넘겨받음이 든 초의 idle p50 "
          f"{statistics.median(r['idle'] for r in allsec if r['take']):.1f} (n {sum(1 for r in allsec if r['take'])})")
    full = [r for r in allsec if r["n"] >= 10]
    print(f"  호출 10개 이상인 초 {len(full)}개: Spearman(idle, 그 초 평균 compute_ms) {spearman([r['idle'] for r in full], [r['mean'] for r in full]):.2f}"
          f" · Spearman(idle, 그 초 최대) {spearman([r['idle'] for r in full], [r['max'] for r in full]):.2f}"
          f" · Spearman(container CPU, 평균) {spearman([r['container'] for r in full], [r['mean'] for r in full]):.2f}")
    for lo, hi in [(0, 10), (10, 20), (20, 30), (30, 101)]:
        b = [r for r in full if lo <= r["idle"] < hi]
        if b:
            print(f"  idle {lo:>2}~{hi:<3}: 초 {len(b):3d} | 평균 compute p50 {statistics.median(r['mean'] for r in b):5.1f} | 최대의 p50 {statistics.median(r['max'] for r in b):5.1f}"
                  f" | 25 ms 넘은 호출이 있는 초 {sum(r['max'] > 25 for r in b)}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else str(HERE / "out"))
