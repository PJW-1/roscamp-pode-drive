"""판 하나의 실시간 비. python3 rtf.py <판 폴더>  ->  "sim <초> wall <초> rtf <값>"
bag의 /pode3/sim/truth에서 (끝 header 시각 - 첫 header 시각) / (끝 기록 시각 - 첫 기록 시각)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "2026-12-01" / "cleaner_fix_gz"))
import analyze as A  # noqa: E402

truth = A.read_bag(Path(sys.argv[1]) / "bag", ["/pode3/sim/truth"])["/pode3/sim/truth"]
if len(truth) < 2:
    print("sim 0 wall 0 rtf 0")
    sys.exit(0)
stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9  # noqa: E731
sim = stamp(truth[-1][1]) - stamp(truth[0][1])
wall = truth[-1][0] - truth[0][0]
print(f"sim {sim:.2f} wall {wall:.2f} rtf {sim / wall:.3f}" if wall > 0 else "sim 0 wall 0 rtf 0")
