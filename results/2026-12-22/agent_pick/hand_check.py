#!/usr/bin/env python3
"""후보마다 배치 1 ~ 3에서 넣을 수 있는지, 손으로 짠 행동을 관제 검사가 받는지 계산으로 본다(Gazebo 없음, 고르는 결과가 아니다).
  PYTHONUTF8=1 python hand_check.py [후보 ...]
로봇 local costmap은 물체 가장자리가 든 칸(1.25 cm)으로 만든다. 관제가 믿는 자세는 believed만큼 틀리게 둔다."""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "agent_gz"), str(HERE.parents[2] / "pc/fleet_core")]
import faultlib as fl  # noqa: E402
import layout as boxes_of  # noqa: E402
import movers as mv  # noqa: E402
from caselib import CASES, at_layout  # noqa: E402
from fleet_core.agent_recovery import contract as C  # noqa: E402
from fleet_core.agent_recovery.geometry import Scene  # noqa: E402
from fleet_core.agent_recovery.local_map import LocalMap, NearView  # noqa: E402
from fleet_core.agent_recovery.view import Frame, FrozenGateway  # noqa: E402
from fleet_core.fleet_map import load_fleet_map  # noqa: E402
from fleet_core.traffic.zone.clean_avoid import LethalMap  # noqa: E402

RES, SIDE = 0.0125, 160  # 실물 local costmap: 2 m, 1.25 cm


def cells(shapes, ox, oy):
    out = set()
    for poly in shapes:
        for a, b in zip(poly, [*poly[1:], poly[0]], strict=True):
            n = max(1, math.ceil(math.dist(a, b) / 0.003))
            for k in range(n + 1):
                i, j = int((a[0] + (b[0] - a[0]) * k / n - ox) / RES), int((a[1] + (b[1] - a[1]) * k / n - oy) / RES)
                if 0 <= i < SIDE and 0 <= j < SIDE:
                    out.add(j * SIDE + i)
    return frozenset(out)


def odom_in_map(true, believed):
    """odom 틀을 참 자리로 두었을 때, 관제가 believed를 믿게 되는 map -> odom."""
    th = believed[2] - true[2]
    c, s = math.cos(th), math.sin(th)
    return believed[0] - (c * true[0] - s * true[1]), believed[1] - (s * true[0] + c * true[1]), th


def frame(site, true, believed, shapes):
    ox, oy = true[0] - SIDE * RES / 2, true[1] - SIDE * RES / 2
    lmap = LethalMap(RES, ox, oy, SIDE, SIDE, cells(shapes, ox, oy))
    near = NearView(LocalMap(lmap, odom_in_map(true, believed)), believed)  # odom 틀 = 참 자리
    return Frame("pode1", "transport", believed, site.zone_at(*believed[:2]) or "", ("HALL",), site, Scene(site, 0.085), (), C.STILL,
                 goal={"node": "Q2", "x": site.nodes["Q2"].x, "y": site.nodes["Q2"].y, "dest": "W_F"}, near=near)


def main():
    site = load_fleet_map("v7")
    for name in sys.argv[1:] or CASES:
        if "pose" not in CASES[name]:
            continue
        for lay in (1, 2, 3):
            data = boxes_of.pick(lay)
            lx, ly = data["size_m"][:2]
            boxes = {n: mv.rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2) for n, (x, y) in data["boxes"].items()}
            case = at_layout(CASES[name], boxes)
            x, y, deg = case["pose"]
            true = (x, y, math.radians(deg))
            dx, dy, dyaw = [*(case.get("believed") or (0.0, 0.0)), 0.0][:3]
            own = [fl.circle_poly(*o["at"]) if o["kind"] == "person" else fl.rect_at(o["at"][0], o["at"][1], fl.BOX[0], fl.BOX[1], math.radians(o["at"][2]))
                   for o in case.get("objects") or []]
            body = fl.body_at(*true)
            solid = list(boxes.values())
            fit = fl.clear_of(body, {}, boxes=solid, static_m=0.001, box_m=0.005, fixed_m=None) and \
                all(fl.clear_of(p, {"r": true}, boxes=solid, robot_m=0.05, static_m=0.0) for p in own)
            near = sorted(round(100 * fl.gap(body, p), 1) for p in [*fl.STATICS, *solid, *own])[:3]
            f = frame(site, true, (x + dx, y + dy, true[2] + math.radians(dyaw)), [*fl.STATICS, *solid, *own])
            print(f"{name} 배치 {lay}: 넣을 수 {'있음' if fit else '없음'}, 가까운 것 {near} cm")
            for tool, args in case["hand"]:
                gate = FrozenGateway(f)
                res = getattr(gate, tool)("pode1", *args.values())
                print(f"    {tool} {args}: {res.status} {'' if res.ok else res.detail}")
            free = [(round(px, 2), round(py, 2)) for i in range(-10, 11) for j in range(-10, 11)
                    if FrozenGateway(f).move_to("pode1", px := x + dx + i * 0.03, py := y + dy + j * 0.03).ok]
            back = [d / 100 for d in range(3, 16) if FrozenGateway(f).back_up("pode1", d / 100).ok]
            print(f"    받는 이동 점 {len(free)}개 {free[:6]}{' …' if len(free) > 6 else ''} / 받는 후진 {back[:1]} ~ {back[-1:]}")


if __name__ == "__main__":
    main()
