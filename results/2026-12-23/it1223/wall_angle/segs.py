"""로봇이 서 있던 자리마다 중앙값 스캔을 만들고 1 cm 지도에 맞춰 대략 자세를 찾는다: segs.py <tag...> → segs_<tag>.npz"""
from common import *
from scipy.ndimage import distance_transform_edt
from scipy.optimize import least_squares
M = "/home/ane/ros2camp/wt/data-real-1217/tools/real_pode/maps/arena_v7_fine.pgm"
raw = open(M, "rb").read(); import re
h = re.match(rb"P5\s+(?:#.*\s+)*(\d+)\s+(\d+)\s+(\d+)\s", raw); w, hh = int(h[1]), int(h[2])
img = np.frombuffer(raw[h.end():], np.uint8).reshape(hh, w)[::-1]; DT = distance_transform_edt(img > 50) * .01
def dist(x, y):
    i = np.clip(((y + .15) / .01).astype(int), 0, hh - 1); j = np.clip(((x + .15) / .01).astype(int), 0, w - 1); return DT[i, j]
def locate(P):
    r = np.hypot(P[:, 0], P[:, 1]); P = P[r > .11]; Q = P[:: max(1, len(P) // 120)]
    gx, gy = np.meshgrid(np.arange(.07, 1.93, .05), np.arange(.07, .93, .05)); gx, gy = gx.ravel(), gy.ravel(); res = []
    for th in np.radians(np.arange(0, 360, 5)):
        c, s = math.cos(th), math.sin(th); X, Y = Q[:, 0] * c - Q[:, 1] * s, Q[:, 0] * s + Q[:, 1] * c
        D = np.minimum(dist(gx[:, None] + X, gy[:, None] + Y), .06).mean(1); i = int(np.argmin(D)); res.append((D[i], gx[i], gy[i], th))
    best = None
    for _, x, y, th in sorted(res)[:8]:
        p = np.array([x, y, th]); step = np.array([.025, .025, .045]); f = lambda p: np.minimum(dist(p[0] + P[:, 0] * math.cos(p[2]) - P[:, 1] * math.sin(p[2]), p[1] + P[:, 0] * math.sin(p[2]) + P[:, 1] * math.cos(p[2])), .06).mean()
        c = f(p)
        while step[0] > .001:
            go = False
            for a in range(3):
                for sg in (1, -1):
                    q = p.copy(); q[a] += sg * step[a]; cq = f(q)
                    if cq < c: p, c, go = q, cq, True
            if not go: step /= 2
        if best is None or c < best[0]: best = (c, *p)
    return best
for tag in (sys.argv[1:] if __name__ == "__main__" else []):
    d = load(tag); o = d["odom"]; t = o[:, 0]; still = (np.abs(o[:, 5]) < .002) & (np.abs(o[:, 6]) < .01)
    cut = np.flatnonzero(np.diff(still.astype(int))) + 1; idx = np.split(np.arange(len(t)), cut); out = []; last = None
    for g in idx:
        if not still[g[0]] or t[g[-1]] - t[g[0]] < 1.2: continue
        q = o[g[len(g) // 2]]
        if last is not None and math.hypot(q[2] - last[2], q[3] - last[3]) < .004 and abs(math.remainder(q[4] - last[4], 2 * math.pi)) < .008: continue
        last = q; t0 = t[g[0]] + .25; m, R = med(d, t0, min(t0 + 3, t[g[-1]]))
        ok = np.isfinite(m)
        if len(R) < 7 or ok.sum() < 300: continue
        L = locate(pts(m)[ok]); out.append(np.r_[t0, len(R), L, m])
    out = np.array(out); np.savez(S + "segs_" + tag, out=out)
    print(tag, len(out), "score med", np.round(np.median(out[:, 2]), 4) if len(out) else "")
