"""곧게 달릴 때 실제로 간 방향 - 라이다 몸 방향. 몸 방향은 0.45 m보다 먼 점만으로 잰다(가까운 벽의 치우침을 뺀다)"""
from calib import *
import calib; calib.THIN = 1
from near_far import slope
SETS = (("p1_1223", ["c1b_1", "c2c_1"]), ("p1_1218", ["it18_1_2", "it18_1_3", "it18_1_4"]), ("p2_1223", ["c1b_2", "c2c_2"]), ("p2_1218", ["it18_2_0", "it18_2_1"]), ("p3_1223c", ["c2c_3"]), ("p3_1223day", ["day_3_0", "day_3_1", "day_3_2"]), ("p3_1218", ["it16_3", "it18_3_0", "it18_3_1", "it18_3_3"]))
for nm, tags in SETS:
    H, D, sid, src = read(tags, 1); cut = np.r_[0, np.cumsum(np.bincount(sid, minlength=len(H)))]
    _, _, (gx, gy, a, rr) = resid(np.zeros(0), H[:, 1:4], D, sid, []); w = D[:, 2].astype(int); r = D[:, 1]; th = np.full(len(H), np.nan)
    for i in range(len(H)):
        s = slice(cut[i], cut[i + 1]); v = []
        for k in range(4):
            m = (w[s] == k) & (r[s] > .45); al, u = (gy if k < 2 else gx)[s][m], (gx if k < 2 else gy)[s][m]
            if m.sum() > 10 and np.ptp(al) > .3:
                f = slope(al, u)
                if f: v.append((H[i, 3] - (-math.atan(f[0]) if k < 2 else math.atan(f[0])), f[2].sum() * np.ptp(al[f[2]]) ** 2))
        if len(v) >= 2:
            v = np.array(v)
            if np.ptp(v[:, 0]) < math.radians(4): th[i] = np.average(v[:, 0], weights=v[:, 1])
    out = []
    for t in range(len(tags)):
        h, tt = H[src == t], th[src == t]; i = 0
        while i < len(h) - 3:
            j = i + 1
            while j < len(h) and math.hypot(*(h[j, 1:3] - h[i, 1:3])) < .25: j += 1
            if j >= len(h): break
            q, tq = h[i:j + 1], tt[i:j + 1]
            if q[-1, 0] - q[0, 0] < 9 and np.abs(q[:, 5]).max() < .12 and np.abs(q[:, 4]).min() > .02 and np.isfinite(tq).sum() >= 3 and np.ptp(np.unwrap(q[:, 3])) < math.radians(3):
                g = q[:, 1:3] - q[0, 1:3]; di = math.atan2(*(np.sum(g[len(g) // 2:], 0)[::-1])); out.append((math.degrees(math.remainder(di - np.nanmedian(tq), math.pi)), math.degrees(np.nanmedian(tq)) % 360, abs(np.median(q[:, 4])))); i = j
            else: i += 1
    o = np.array(out); print(f"{nm:11s} 전체 {np.median(o[:, 0]):+.2f} 흩어짐 {o[:, 0].std():.2f} n{len(o)} |", " ".join(f"{n}향 {np.median(y):+.2f}/{len(y)}" for q, n in enumerate("동북서남") for y in [o[np.abs((o[:, 1] - 90 * q + 180) % 360 - 180) < 40, 0]] if len(y) > 2), "| 느림(<.07)/빠름", [f"{np.median(y):+.2f}/{len(y)}" for y in (o[o[:, 2] < .07, 0], o[o[:, 2] >= .07, 0]) if len(y)])
