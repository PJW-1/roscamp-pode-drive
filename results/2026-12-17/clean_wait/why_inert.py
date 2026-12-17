"""두 스위치가 판단을 바꿀 기회가 몇 번 있었는지 센다(기록만). '둘 다' 칸을 판정 seed로 다시 돌린다.

    python3 results/2026-12-17/clean_wait/why_inert.py
"""
import math
from collections import Counter

import run_wait as rw
from fake_robots.world import world

seen, made, start = Counter(), [], world.ZoneWorld.__init__


def watched(self, *a, **kw):
    start(self, *a, **kw)
    t = self.traffic
    made.append(t)
    late, eta, ahead = t._comes_late, t.eta_to_point, t._clean_ahead
    asking = []

    def comes_late(*args):
        asking.append([])
        got = late(*args)
        etas = asking.pop()
        kind = "모름" if None in etas else "0(이미 안)" if not min(etas, default=0) else f"{'<=' if min(etas) <= 10 else '>'}10 s"
        seen["eta: 만남 판단에서 가장 이른 도착 예상 " + kind] += 1
        seen["eta: 늦게 온다고 보고 비키지 않음"] += got
        return got

    def eta_to_point(*args):
        got = eta(*args)
        if asking:
            asking[-1].append(got)
        return got

    def clean_ahead(m, job, k, why):
        got, hit = ahead(m, job, k, why), rw.re.match(r"(\S+) is held by (pode[12])$", why)
        if hit:
            o = t._robots[hit[2]]
            far = math.dist((o.x, o.y), t.site.node_pose(hit[1])) > rw.NEAR["clean_wait_near_m"]
            seen["near: 예약한 로봇이 0.5 m " + ("밖" if far else "안")] += 1
            if far:
                seen["near: 밖이고, 먼저 보낼 빈 줄이 " + ("있음" if got else "없음")] += 1
        return got

    t._comes_late, t.eta_to_point, t._clean_ahead = comes_late, eta_to_point, clean_ahead


world.ZoneWorld.__init__ = watched
params, _ = rw.profile_params()
for seed in range(301, 311):
    rw.run("둘 다", seed, params, rw.scenario(), rw.DOCK_S)
for name, n in sorted(seen.items()):
    print(n, name)
