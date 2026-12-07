"""fleet8_stage1_2 pode2-pode3 접촉 원인 확인용 bag 읽기(판 도구 함수 그대로 씀)."""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3] / "2026-12-06/cleaner_yield_gz/scripts"))
import yield_metrics as ym  # noqa: E402

R = Path("/home/ane/gz_runs/a1207pm/g9b")
run = sys.argv[1] if len(sys.argv) > 1 else "fleet8_stage1_2"
a, b = (sys.argv[2] if len(sys.argv) > 2 else "pode2-pode3").split("-")
topics = [f"/{r}/sim/truth" for r in ym.ROBOTS]
bag = ym.read_bag(R / run / "bag", topics)
tr = {r: ym.Track([(ym._stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                    ym._yaw(m.pose.pose.orientation)) for _, m in bag[f"/{r}/sim/truth"]]) for r in ym.ROBOTS}
gaps = ym.pair_gaps(tr[b], tr[a])
t, g = min(gaps, key=lambda x: x[1])
print(f"{run} min {a}-{b} t {t:.2f} gap {g * 1000:.1f} mm")
below = [x for x in gaps if x[1] < ym.CONTACT_M]
if below:
    print(f"  below contact {ym.CONTACT_M * 1000:.0f} mm: t {below[0][0]:.2f} .. {below[-1][0]:.2f} ({len(below)} samples)")
for tt in [t - 6 + i for i in range(13)]:
    p, q = tr[a].at(tt), tr[b].at(tt)
    gg = min(gaps, key=lambda x: abs(x[0] - tt))[1]
    print(f"  t {tt:.1f} {a} ({p[1]:.3f},{p[2]:.3f},{math.degrees(p[3]):.0f}) "
          f"{b} ({q[1]:.3f},{q[2]:.3f},{math.degrees(q[3]):.0f}) gap {gg * 1000:.1f}")
print("events:")
for line in open(R / run / "end_watch.jsonl"):
    e = json.loads(line)
    if e.get("ev") == "event" and t - 25 <= e["t"] <= t + 8:
        print(f"  {e['t']:.2f} {e.get('source', '')} {e.get('code')} {e.get('detail', '')[:200]}")
