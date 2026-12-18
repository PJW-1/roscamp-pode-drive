"""참고용(판정 아님): 옆 기준만 바꿔 같은 기록 재생을 돌린다. sens.py <corridor_m> <판> <out>"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import replay_check as rc  # noqa: E402
from pode_fsm.params import FsmParams  # noqa: E402

rc.P = FsmParams(early_yield_corridor_m=float(sys.argv[1]))
out = Path(sys.argv[3])
out.mkdir(parents=True, exist_ok=True)
rc.replay(Path.home() / "gz_runs/real1217_1218" / sys.argv[2], sys.argv[2], out)
