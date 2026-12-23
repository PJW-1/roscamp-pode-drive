"""선 자세의 옆벽 점: 몸 기준 빔 방향 5도마다 거리(원래)와, 옆벽 점 -40~-20도(앞쪽)의 직선 대비 튀어나온 양"""
from common import *
import warnings; warnings.simplefilter("ignore")
for tag in ("c2c_1", "c2c_3", "c1b_1"):
    run, b = tag.split("_"); d = load(tag)
    for k in docks(run, "pode" + b):
        if not k.get("ok") or k["id"][0] == "P": continue
        m, R = med(d, k["t1"] + .5, k["t1"] + 4); P = pts(m); ang = (np.degrees(A) + 180 + 180) % 360 - 180; inten = np.nanmedian(d["Q"][(d["h"][:, 0] > k["t1"] + .5) & (d["h"][:, 0] < k["t1"] + 4)], 0)
        print(tag, k["id"]); r1 = []; r2 = []; r3 = []; r4 = []
        # 몸 오른쪽: 빔 -20 ~ -160
        for a in range(-20, -170, -6):
            q = (ang <= a) & (ang > a - 6); u, v = -P[q, 1], P[q, 0]; n = np.isfinite(u).sum()
            r1.append(f"{a - 3:5d}"); r2.append(f"{np.nanmedian(v) * 100:5.1f}" if n > 1 else "    ."); r3.append(f"{np.nanmedian(u) * 1000:5.0f}" if n > 1 else "    ."); r4.append(f"{np.nanmedian(inten[q]):5.0f}")
        print("  빔 도 ", "".join(r1)); print("  앞+ cm", "".join(r2)); print("  옆 mm ", "".join(r3)); print("  세기  ", "".join(r4))
