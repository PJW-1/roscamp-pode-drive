"""도킹 때 마커 벽 하나가 앞(0도)에서 오른쪽(-90도)으로 쓸려 갈 때: 라이다가 본 그 벽 각도의 변화 - 바퀴가 돈 각도. 라이다가 바르면 0에 머문다"""
from common import *
import warnings; warnings.simplefilter("ignore")
SC = {"c1b_1": .990, "c2c_1": .985, "c2c_3": .9925}; allv = {}
for tag in SC:
    run, b = tag.split("_"); d = load(tag); o = d["odom"]; to, uo = o[:, 1], np.unwrap(o[:, 4]); off = np.median(o[:, 0] - o[:, 1])
    for k in docks(run, "pode" + b):
        if not k.get("ok") or k["id"][0] == "P": continue
        a = [t for t, p in k["ph"] if p == "ALIGN_WALL"][0]; base = None; row = []
        for i in np.flatnonzero((d["h"][:, 0] > a - .7) & (d["h"][:, 0] < k["t1"] + 2)):
            t0 = d["h"][i, 1]; r = d["R"][i].astype(float); ok = np.isfinite(r) & (r > .05); P = pts(r)[ok]; idx = np.flatnonzero(ok); tau = t0 + .1 * (1 - idx / 720.)
            y0 = np.interp(t0 + .05, to, uo); dth = np.interp(tau, to, uo) - y0; c, s = np.cos(dth), np.sin(dth); P = np.column_stack((c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]))
            th = math.degrees(y0) * SC[tag]
            if base is None: g = None; dirn = 0.
            else: dirn = -(th - base[0]) + base[1]
            f = fit(P, math.radians(dirn), umax=.3)
            if not f or f[2] < 40 or np.ptp(f[4][f[6]]) < .2: continue
            brg = dirn - f[0]              # 벽이 놓인 쪽(몸 기준)
            if base is None: base = (th, -f[0]); row.append((brg, 0., f[1])); continue
            row.append((brg, (base[1] - brg) - (th - base[0]), f[1]))
        row = np.array(row); n0 = np.median(row[np.abs(row[:, 0] - row[0, 0]) < 2, 1]); row[:, 1] -= n0; allv.setdefault(b + k["id"][0], []).append(row)
        bins = [(-20, -8), (-8, 10), (-25, -15), (-40, -25), (-55, -40), (-70, -55), (-80, -70), (-95, -84)]
        print(f"{tag} {k['id']:8s}", " ".join(f"{lo}~{hi}:{np.median(row[(row[:, 0] >= lo) & (row[:, 0] < hi), 1]):+.1f}({np.median(row[(row[:, 0] >= lo) & (row[:, 0] < hi), 2]) * 100:.0f}cm)" for lo, hi in bins[1:] if ((row[:, 0] >= lo) & (row[:, 0] < hi)).sum() > 1))
np.savez(S + "turn", **{f"{k}_{i}": r for k, v in allv.items() for i, r in enumerate(v)})
