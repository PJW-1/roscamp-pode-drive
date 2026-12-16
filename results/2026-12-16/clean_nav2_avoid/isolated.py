"""진단(판정 아님): 두 판의 seed를 그대로 다시 돌려 격리된 운반 로봇(ROBOT_ISOLATED)을 칸마다 센다."""
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor

import run_scenes as rs


def one(task):
    scene, cell, seed = task
    import fake_robots.world.world as ww
    plain, box = ww.ZoneWorld, []
    ww.ZoneWorld = rs.world_class(rs.SCENES[scene], box)
    try:
        kind, over = rs.CELLS[cell]
        rs.sweep.run_one(cell, "v7", kind, dict(over), seed, None, False, True)
    finally:
        ww.ZoneWorld = plain
    w, out, leg = box[0], [], ""
    for t, e in w.events:
        if e.robot == rs.sweep.CLEANER and e.code == "CLEAN_SENT":
            leg = e.detail.split(",")[0]
        if e.code == "ROBOT_ISOLATED":
            out.append(f"{t:.1f} {e.robot} {e.detail} / 청소 로봇 마지막 다리: {leg or '-'}")
    return scene, cell, seed, out


if __name__ == "__main__":
    tasks = [(s, c, k) for s in ("S1", "S2", "S3") for c in rs.CELLS for k in range(101, 141)]
    count = defaultdict(int)
    with ProcessPoolExecutor(max_workers=int(sys.argv[1]) if len(sys.argv) > 1 else 8) as pool:
        for scene, cell, seed, out in pool.map(one, tasks):
            count[scene, cell] += bool(out)
            for line in out:
                print(scene, cell, seed, line)
    for key, n in count.items():
        print(f"{key[0]} {key[1]}: 격리가 나온 판 {n}/40")
