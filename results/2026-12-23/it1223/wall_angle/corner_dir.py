"""1) 북서 모서리의 두 벽 조각(서 y 0.72~0.97, 북 x 0.01~0.47)의 사이각: 보정 없이, 멀리서(>0.3 m) 본 점만, 몸 방향 사분면마다
2) 곧게 달릴 때 실제로 간 방향 - 라이다로 잰 몸 방향(라이다가 몸에 돌아 붙은 각)"""
from calib import *
import calib; calib.THIN = 1
from near_far import slope
for nm, tags in (("p1_1223", ["c1b_1", "c2c_1"]), ("p2_1223", ["c1b_2", "c2c_2"]), ("p3_1223c", ["c2c_3"]), ("p3_1223day", ["day_3_0", "day_3_1", "day_3_2"]), ("p3_1218", ["it16_3", "it18_3_0", "it18_3_1", "it18_3_3"]), ("p1_1218", ["it18_1_2", "it18_1_3", "it18_1_4"]), ("p2_1218", ["it18_2_0", "it18_2_1"])):
    H, D, sid, src = read(tags, 1); cut = np.r_[0, np.cumsum(np.bincount(sid, minlength=len(H)))]
    _, _, (gx, gy, a, rr) = resid(np.zeros(0), H[:, 1:4], D, sid, []); w = D[:, 2].astype(int); r = D[:, 1]; out = {"서북": [], "동북": []}
    for i in range(len(H)):
        if abs(H[i, 5]) > .12: continue
        s = slice(cut[i], cut[i + 1]); X, Y, W_, R_ = gx[s], gy[s], w[s], r[s]
        for nmc, a_, b_ in (("서북", (W_ == 0) & (Y > .72) & (Y < .97), (W_ == 3) & (X > .01) & (X < .47)), ("동북", (W_ == 1) & (Y > .72) & (Y < .97), (W_ == 3) & (X > 1.5) & (X < 1.97))):
            a_, b_ = a_ & (R_ > .3), b_ & (R_ > .3)
            if a_.sum() < 14 or b_.sum() < 14 or np.ptp(Y[a_]) < .18 or np.ptp(X[b_]) < .25: continue
            f, g = slope(Y[a_], X[a_]), slope(X[b_], Y[b_])
            if f and g: out[nmc].append((H[i, 3], math.degrees(-math.atan(f[0]) - math.atan(g[0]))))   # 서벽 기운 각 - 북벽 기운 각
    line = nm
    for c in out:
        x = np.array(out[c]); line += f" | {c} "
        if len(x) < 5: line += "-"; continue
        for q, qn in enumerate("동북서남"):
            y = x[np.abs((np.degrees(x[:, 0]) - 90 * q + 180) % 360 - 180) < 45, 1]
            line += f"{qn}향 {np.median(y):+.2f}±{y.std():.2f}/{len(y)} " if len(y) > 4 else f"{qn}향 - "
    print(line)
    # 달린 방향
    dv = []
    for t in range(len(tags)):
        h = H[src == t]; j = 0
        for i in range(len(h)):
            j = max(j, i + 1)
            while j < len(h) and math.hypot(*(h[j, 1:3] - h[i, 1:3])) < .25: j += 1
            if j >= len(h): break
            q = h[i:j + 1]
            if q[-1, 0] - q[0, 0] > 6 or np.abs(q[:, 5]).max() > .12 or np.ptp(np.unwrap(q[:, 3])) > math.radians(3) or np.abs(q[:, 4]).min() < .03: continue
            c, s = math.cos(q[0, 3]), math.sin(q[0, 3]); g = q[:, 1:3] - q[0, 1:3]; di = math.atan2(*(g[-1][::-1])); 
            di = math.remainder(di - np.unwrap(q[:, 3]).mean(), math.pi); dv.append((math.degrees(di), np.sign(q[:, 4].mean()), math.degrees(q[:, 3].mean()) % 360))
    dv = np.array(dv)
    if len(dv):
        print("    달린 방향 - 라이다 몸 방향:", " ".join(f"{qn}향 {np.median(y):+.2f}±{y.std():.2f}/{len(y)}" for q, qn in enumerate("동북서남") for y in [dv[np.abs((dv[:, 2] - 90 * q + 180) % 360 - 180) < 30, 0]] if len(y) > 4))
