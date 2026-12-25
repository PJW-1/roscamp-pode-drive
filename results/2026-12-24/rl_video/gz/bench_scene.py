#!/usr/bin/env python3
"""tools/nav_bench/bench_node.py에서 둘만 바꾼다: 상자를 치우지 않고 늘 제자리에 두고, 판마다 로봇을 출발점에 다시 놓는다(몰고 돌아오지 않는다).
다시 놓을 때 AMCL 자세도 출발점으로 준다. 인자는 bench_node.py와 같다"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/nav_bench"))
import bench_node  # noqa: E402
import movers as mv  # noqa: E402


class Scene(bench_node.Bench):
    def _park(self, i):
        return mv.pose_at(self.active[i], 0.0)

    def back(self):
        return self.teleport_to_start()


bench_node.Bench = Scene
if __name__ == "__main__":
    bench_node.main()
