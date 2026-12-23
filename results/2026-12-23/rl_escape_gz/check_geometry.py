"""escape_bench.py의 틈 계산이 Isaac 표에 적힌 시작 틈과 같은지, 시작 자세가 모두 "막힘"인지 본다(Gazebo 없음, ROS 환경에서)."""
import json
from pathlib import Path

from escape_bench import Judge
from fleet_core.fleet_map import load_fleet_map

data = json.loads((Path(__file__).parent / "poses.json").read_text(encoding="utf-8"))
judge = Judge(data["meta"], load_fleet_map("v7"))
worst, free, touch = 0.0, 0, 0
for r in data["rows"]:
    c = judge.clear(r["pose"], r["boxes"])
    worst = max(worst, abs(c - r["clear"]))
    free += judge.escaped(r["pose"], c)
    touch += c < judge.graze
    assert (r["kind"] == "keepout") == bool(judge.in_keepout(*r["pose"][:2])), r["row"]
print(f"{len(data['rows'])} poses, worst gap difference {worst * 1000:.2f} mm, already free {free}, already touching {touch}")
