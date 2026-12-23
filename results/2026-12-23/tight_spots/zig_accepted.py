"""관제 검사까지 통과하면서 한 단계로는 못 나가는 자리가 있는지 센다(README.md 2.2절, 계산만). zig_accepted.py <초> <씨앗>"""
import random
import sys
import time

import find_spots as spots
import way_out as w
from fleet_core.agent_recovery import drive


def main():
    limit, seed = float(sys.argv[1]), int(sys.argv[2])
    rng, site, t0 = random.Random(1000 + seed), w.load_fleet_map("v7"), time.time()
    layouts, made, hard, accepted = {k: w.boxes_of(k) for k in (1, 2, 3)}, 0, 0, 0
    while time.time() - t0 < limit:
        case = spots.make(rng.choice(("between", "zigzag")), rng)
        made += 1
        if not all(spots.fits(case, b) for b in layouts.values()) or not spots.right_kind("zigzag", case, site, layouts[1]):
            continue
        hard += 1
        got = w.search(case, site, layouts[1], True, most=3, cap=1500)
        if got:
            accepted += 1
            print(case, drive.write(got[0]), flush=True)
    print(f"seed {seed}: made {made}, no way out in one step {hard}, a way out the fleet check accepts {accepted}")


if __name__ == "__main__":
    main()
