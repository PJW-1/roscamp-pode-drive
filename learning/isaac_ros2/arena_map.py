"""구역 지도(pc/fleet_core의 fleet_map_<배치>.yaml)의 벽과 진열대. Gazebo 월드를 만드는 코드(fleet_gz_sim/arena.py)를 그대로 부른다.

좌표는 지도와 같다: 원점은 벽 안쪽 왼아래 모서리, 단위 m. ROS 없이 돌고 yaml만 있으면 된다.
"""

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LAYOUTS = ("v7",)
BOX_HEIGHT = 0.25  # m, Gazebo 판의 상자와 같음. 라이다 높이 0.125 m보다 높다


def boxes(layout: str) -> dict[str, tuple[float, float, float, float, float]]:
    """이름 -> (x0, y0, x1, y1, 높이). 이름은 wall_*와 shelf_*."""
    for package in ("sim/fleet_gz_sim", "pc/fleet_core"):
        if str(REPO / package) not in sys.path:
            sys.path.insert(0, str(REPO / package))
    from fleet_core.fleet_map import load_fleet_map
    from fleet_gz_sim.arena import obstacles

    return {b.name: (b.x0, b.y0, b.x1, b.y1, b.height_m) for b in obstacles(load_fleet_map(layout))}


def box(text: str) -> tuple[float, float, float, float, float]:
    """막는 상자 하나 "가운데 x,y,크기 x,크기 y"(m) -> (x0, y0, x1, y1, 높이)."""
    x, y, sx, sy = (float(v) for v in text.split(","))
    return x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2, BOX_HEIGHT
