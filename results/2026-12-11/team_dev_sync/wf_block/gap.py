"""Q2로 가는 길이 W_F / W에 선 로봇과 hall 장애물로 닫히는지 planner로 직접 본다."""
from fake_robots.world.nav_goal import plan_around
from fake_robots.world.world import ZoneWorld

w = ZoneWorld("v7", seed=11)
site = w.site
q2 = site.node_pose("Q2")
obs = (1.15, 0.195, 0.05)
docks = {"W": site.node_pose("W")}
if "W_F" in site.nodes:
    docks["W_F"] = site.node_pose("W_F")
print("radius", w.radius, "Q2", q2, "docks", docks)
for start in ("E-1", "E-2", "E-3"):
    s = site.node_pose(start)
    for name, (x, y) in docks.items():
        for with_obs in (False, True):
            others = [(x, y, w.radius)] + ([obs] if with_obs else [])
            way = plan_around(w.space, w.radius, (s[0], s[1]), q2, others)
            print(f"{start} robot@{name}({x:.3f},{y:.3f}) obstacle={with_obs}: "
                  f"{'NO PATH' if way is None else f'path {len(way)} pts, min y {min(p[1] for p in way):.2f}'}")
    way = plan_around(w.space, w.radius, (s[0], s[1]), q2, [obs])
    print(f"{start} obstacle only: {'NO PATH' if way is None else 'path'}")
