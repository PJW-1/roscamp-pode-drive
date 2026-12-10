"""판 하나에서 카트 몸 틈이 작아진 때와 그 앞뒤 FSM 로그 · 관제 사건을 시뮬 시각으로 맞춰 보인다."""
import bisect, math, re, sys
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/rotsafe-1210/results/2026-12-10/rotate_safe_gz/scripts")
import gz_common as gc, scenes
run = Path(sys.argv[1]); lim = float(sys.argv[2]) if len(sys.argv) > 2 else 0.01
scene = run.name.rsplit("_", 2)[0]
rect = scenes.rs_cart_rect(scene)
truth, events, pairs = gc.load_bag(run, ["pode3"], "pode3")
fp = gc.footprint()
low = []
for t, x, y, yaw in truth["pode3"]:
    g, ins = gc.box_gap(rect, x, y, yaw, fp)
    if g <= lim or ins:
        low.append((t, x, y, yaw, g, ins))
if not low:
    print("no sample under", lim); sys.exit()
worst = min(low, key=lambda r: r[4])
print("cart", rect, "samples <= %.3f: %d, t %.2f..%.2f" % (lim, len(low), low[0][0], low[-1][0]))
print("worst t=%.2f pose=(%.3f,%.3f,%.2f) gap=%.4f inside=%s" % worst)
groups, cur = [], [low[0]]
for r in low[1:]:
    if r[0] - cur[-1][0] > 1.0:
        groups.append(cur); cur = [r]
    else:
        cur.append(r)
groups.append(cur)
for gp in groups:
    w = min(gp, key=lambda r: r[4])
    print("  window %.2f..%.2f min %.4f at (%.3f,%.3f,%.2f) yaw span %.2f..%.2f" % (gp[0][0], gp[-1][0], w[4], w[1], w[2], w[3], min(r[3] for r in gp), max(r[3] for r in gp)))
# 벽시계 -> 시뮬 시각
ws = [p[0] for p in pairs]; ss = [p[1] for p in pairs]
def sim(wall):
    i = min(max(bisect.bisect_left(ws, wall), 1), len(ws) - 1)
    return ss[i - 1] + (ss[i] - ss[i - 1]) * (wall - ws[i - 1]) / max(ws[i] - ws[i - 1], 1e-9)
t0, t1 = groups[0][0][0] - float(sys.argv[3] if len(sys.argv) > 3 else 15), groups[-1][-1][0] + 3
pat = re.compile(r"\[(\d+\.\d+)\] \[pode3\.pode_fsm\]: (.*)")
keys = ("ROTATE_GUARD", "AHEAD", "state", "->", "BLOCKED", "backup", "recover", "yield", "goal", "TurnFix", "fix")
lines = []
for line in (run / "launch.log").read_text(errors="replace").splitlines():
    m = pat.search(line)
    if m and any(k in m.group(2) for k in keys):
        st = sim(float(m.group(1)))
        if t0 <= st <= t1:
            lines.append((st, "fsm  " + m.group(2)[:200]))
for t, c, s, d in events:
    if s == "pode3" and t0 <= t <= t1:
        lines.append((t, "evt  %s %s" % (c, str(d)[:160])))
for t, x, y, yaw in truth["pode3"][::10]:
    if t0 <= t <= t1:
        g, _ = gc.box_gap(rect, x, y, yaw, fp)
        lines.append((t, "pose (%.3f,%.3f,%.2f) gap %.3f" % (x, y, yaw, g)))
for t, s in sorted(lines):
    print("%7.2f %s" % (t, s))
