"""판정 뒤 진단: 같은 seed를 끔 · ①만으로 돌려 운반 로봇 사건이 처음 갈리는 시각과 그 앞의 청소 로봇 사건, 운반 로봇이 청소 로봇 때문에 선 사건을 찍는다.

    python3 first_div.py SEED
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import cleaner_defer_sweep as S  # noqa: E402
from fake_robots.world.world import ZoneWorld  # noqa: E402

SKIP = ("ZONE_GRANTED", "ORDER_UPDATED")


def run(seed, extra):
    w = ZoneWorld(layout="v7", seed=seed, robots={**S.TRANSPORTS, S.CLEANER: "P-1"}, overrides=extra, cleaners=(S.CLEANER,))
    while w.t < S.LIMIT_S and not w.orders_done():
        w.step()
    return w


seed = int(sys.argv[1])
base = {"clean_route_legs": True}
a, b = run(seed, base), run(seed, {**base, "clean_wait_near_m": 0.5})
print(f"seed {seed}: 주문 끝 끔 {a.t:.1f} / ①만 {b.t:.1f}")
ta = [(round(t, 1), e.robot, e.code, e.detail) for t, e in a.events if e.robot != S.CLEANER and e.code not in SKIP]
tb = [(round(t, 1), e.robot, e.code, e.detail) for t, e in b.events if e.robot != S.CLEANER and e.code not in SKIP]
i = next((k for k, (x, y) in enumerate(zip(ta, tb)) if x != y), None)
if i is None:
    print("운반 로봇 사건이 갈리지 않는다")
    sys.exit()
t0 = min(ta[i][0], tb[i][0])
print(f"운반 로봇 사건이 처음 갈림: {t0:.1f} s")
print("  끔 :", ta[i][:3], ta[i][3][:90])
print("  ①만:", tb[i][:3], tb[i][3][:90])
for name, w in (("끔", a), ("①만", b)):
    print(f"-- {name}: 갈리기 전 10 s 청소 로봇 사건과 운반 로봇이 청소 로봇에 걸린 사건")
    for t, e in w.events:
        if t0 - 10 <= t <= t0 + 1 and (e.robot == S.CLEANER and e.code not in SKIP or S.CLEANER in e.detail):
            print(f"   {t:6.1f} {e.robot:<6} {e.code:<20} {e.detail[:100]}")
for name, w in (("끔", a), ("①만", b)):
    hits = [(round(t, 1), e.robot, e.code, e.detail[:80]) for t, e in w.events if e.robot != S.CLEANER and S.CLEANER in e.detail]
    print(f"-- {name}: 운반 로봇 사건 중 청소 로봇({S.CLEANER})을 이름으로 든 것 {len(hits)}건")
    for h in hits[:12]:
        print("   ", h)
