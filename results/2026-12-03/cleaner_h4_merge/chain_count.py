"""d2 seed 1~120에서 "비킬 자리 없음 → 집으로 → STUCK" 동안 운반 로봇이 뒤가 막혀 기다린 꼴을 켬 · 끔으로 센다.

    python3 chain_count.py <레포 뿌리> <동시 판 수>   (ROS를 source하고). 판은 주문이 끝나면(120 s 뒤) 또는 600 s에 끝낸다.
"""
import sys, time
from concurrent.futures import ProcessPoolExecutor
REPO = sys.argv[1]
sys.path[:0] = [f"{REPO}/pc/fleet_core", f"{REPO}/sim/fake_robots"]

def one(args):
    on, seed = args
    from fake_robots.world.world import ZoneWorld
    w = ZoneWorld(layout="d2", seed=seed, robots={"pode1": "P-2", "pode2": "P-3", "pode3": "P-1"},
                  overrides={"clean_band_from_plan": on}, cleaners=("pode3",))
    while w.t < 600.0:
        w.step()
        if w.t > 120 and w.orders_done():
            break
    stuck, waits, chains = [], [], 0
    for t, e in w.events:
        if e.code == "CLEAN_STUCK":
            stuck.append(t)
        if e.code == "RETREAT_WAIT" and "behind" in e.detail:
            waits.append((t, e.robot))
    for t, r in waits:
        if any(0 <= t - s <= 10 or 0 <= s - t <= 5 for s in stuck):
            chains += 1
    i5 = [f"{v.robot} {v.t:.1f}" for v in w.violations if v.code == "I5_STANDING"]
    return on, seed, len(stuck), len(waits), chains, i5

if __name__ == "__main__":
    t0 = time.time()
    jobs = [(on, s) for on in (False, True) for s in range(1, 121)]
    tot = {False: [0, 0, 0, 0, []], True: [0, 0, 0, 0, []]}
    with ProcessPoolExecutor(int(sys.argv[2])) as ex:
        for on, seed, st, wa, ch, i5 in ex.map(one, jobs):
            a = tot[on]; a[0] += st; a[1] += wa; a[2] += ch; a[3] += ch > 0
            if ch or i5:
                a[4].append((seed, st, wa, ch, i5))
    for on in (False, True):
        a = tot[on]
        print(f"on={on}: CLEAN_STUCK {a[0]}, RETREAT_WAIT(behind) {a[1]}, chain events {a[2]} in {a[3]} seeds")
        print("   seeds:", a[4])
    print(f"{time.time()-t0:.0f} s")
