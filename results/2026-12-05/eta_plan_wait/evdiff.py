import collections
import sys

R = "/mnt/c/Users/pjw/ros2camp/wt/w5-eta3"
for sub in ("pc/fleet_core", "sim/fake_robots", "tools"):
    sys.path.insert(0, f"{R}/{sub}")
from fake_robots.world.world import ZoneWorld  # noqa: E402


def events(on):
    w = ZoneWorld(layout="v7", seed=int(sys.argv[1]), robots={"pode1": "P-2", "pode2": "P-3"},
                  overrides={"eta_from_plan": on})
    while w.t < 900 and not w.orders_done():
        w.step()
    return [(round(t, 2), e.robot, e.code, e.detail) for t, e in w.events], w.t


a, ta = events(False)
b, tb = events(True)
print("end", ta, tb, len(a), len(b))
diff = [(x, y) for x, y in zip(a, b) if x != y]
print("differing", len(diff))
for x, y in diff[:6]:
    print(" off", x)
    print(" on ", y)
print(collections.Counter(x[2] for x, _ in diff))
