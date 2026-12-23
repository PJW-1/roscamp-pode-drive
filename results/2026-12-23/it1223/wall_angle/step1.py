"""끝난 도킹마다 선 자세의 벽 각도: 도킹 노드 fit_wall(한 장씩)과 넓은 창, 점 모양"""
from common import *
for run, bots in (("c2c", (1, 3)), ("c1b", (1,))):
    for p in bots:
        d = load(f"{run}_{p}"); o = d["odom"]
        for k in docks(run, f"pode{p}"):
            if not k.get("ok"): continue
            t0, t1 = k["t1"] + .5, k["t1"] + 4
            m, R = med(d, t0, t1); q = o[(o[:, 0] > t0) & (o[:, 0] < t1)]
            print(f"\n== {run} pode{p} {k['id']} t={k['t1']:.0f} n={len(R)} odom drift {math.degrees(np.ptp(np.unwrap(q[:,4]))):.2f} deg rep {[round(x,2) for x in k['rep']]}")
            P = pts(m)
            for n, a in SIDES.items():
                f = fit(P[np.isfinite(m)], a)
                g = [W.fit_wall(pts(r)[np.isfinite(r)], a) for r in R]; g = [math.degrees(x.angle) for x in g if x]
                if f and f[2] > 25:
                    v, u, b = f[4:]; bins = np.arange(-.25, .251, .05); kk = math.tan(math.radians(f[0])); c0 = f[1] / math.cos(math.radians(f[0]))
                    prof = " ".join(f"{1000*np.median((u-c0-kk*v)[(v>=lo)&(v<lo+.05)]):+5.0f}" if ((v>=lo)&(v<lo+.05)).sum() > 1 else "    ." for lo in bins[:-1])
                    print(f"  {n:5s} med {f[0]:+5.2f}deg {f[1]*100:5.1f}cm n{f[2]:3d} rms{f[3]:.1f} span[{v[b].min():+.2f},{v[b].max():+.2f}] | node {np.median(g) if g else float('nan'):+5.2f} sd {np.std(g) if g else 0:.2f} ({len(g)}/{len(R)}) | resid {prof}")
