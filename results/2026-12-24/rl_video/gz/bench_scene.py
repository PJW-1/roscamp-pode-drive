#!/usr/bin/env python3
"""tools/nav_bench/bench_node.py에서 둘만 바꾼다: 상자를 치우지 않고 늘 제자리에 두고, 판마다 로봇을 출발점에 다시 놓는다(몰고 돌아오지 않는다).
다시 놓을 때 AMCL 자세도 출발점으로 준다. 인자는 bench_node.py와 같다"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/nav_bench"))
import bench_node  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402


class Scene(bench_node.Bench):
    def _park(self, i):
        return mv.pose_at(self.active[i], 0.0)

    def leg(self, controller, repeat):
        # 달리던 로봇을 바로 옮기면 남은 회전 때문에 방향이 틀어진다. 1 cm · 1도 안에 설 때까지 다시 놓는다
        for _ in range(5):
            if self.teleport_to_start() and not mt.pose_off(self.pose(), self.cfg["start"], 0.01, 1.0):
                break
        return super().leg(controller, repeat)

    def back(self):
        return True  # 다음 판을 시작할 때 놓는다


bench_node.Bench = Scene
if __name__ == "__main__":
    bench_node.main()
