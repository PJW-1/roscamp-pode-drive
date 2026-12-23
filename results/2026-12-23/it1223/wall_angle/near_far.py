"""보정 없이: 한 벽을 ±25 cm 창으로 잰 각도 - 0.45 m보다 먼 점만으로 잰 몸 방향. 벽까지 거리와 벽이 놓인 쪽으로 나눈다.
near_far.py <이름> <tag,tag..>"""
from calib import *
import calib; calib.THIN = 1
def slope(al, u, tol=.012):
    m = np.ones(len(u), bool)
    for _ in range(4):
        k, b = np.polyfit(al[m], u[m], 1); n = np.abs(u - b - k * al) < tol
        if n.sum() < 15: return None
        m = n; tol = max(.006, tol * .7)
    return k, b, m
def run(tags, wmax=.12):
    H, D, sid, src = read(tags, 1); cut = np.r_[0, np.cumsum(np.bincount(sid, minlength=len(H)))]; g = []; out = []
    zero = np.zeros(0); _, _, (gx, gy, a, rr) = resid(zero, H[:, 1:4], D, sid, g); w = D[:, 2].astype(int); rng = D[:, 1]
    for i in range(len(H)):
        if abs(H[i, 5]) > wmax: continue
        s = slice(cut[i], cut[i + 1]); th = H[i, 3]; W_ = {}
        for k in range(4):
            m = w[s] == k; al, u, r = (gy if k < 2 else gx)[s][m], (gx if k < 2 else gy)[s][m], rng[s][m]
            far = r > .45
            if far.sum() > 10 and np.ptp(al[far]) > .3:
                f = slope(al[far], u[far])
                if f: tilt = -math.atan(f[0]) if k < 2 else math.atan(f[0]); W_[k] = (th - tilt, np.ptp(al[far][f[2]]) ** 2 * f[2].sum())
        if len(W_) < 2: continue
        v = np.array(list(W_.values())); ref = np.average(v[:, 0], weights=v[:, 1]); spread = np.ptp(v[:, 0])
        if spread > math.radians(4): continue
        for k in range(4):
            m = w[s] == k; u, al = (gx if k < 2 else gy)[s][m], (gy if k < 2 else gx)[s][m]; me = H[i, 1 + (k >= 2)], H[i, 2 if k < 2 else 1]
            dist = abs((-.006, 1.986, -.006, .986)[k] - me[0]); q = np.abs(al - me[1]) < .25
            if dist > .6 or q.sum() < 14 or np.ptp(al[q]) < .2: continue
            f = slope(al[q], u[q], .008)
            if not f or np.ptp(al[q][f[2]]) < .2: continue
            tilt = -math.atan(f[0]) if k < 2 else math.atan(f[0])
            brg = math.degrees(math.remainder((math.pi, 0, -math.pi / 2, math.pi / 2)[k] - th, 2 * math.pi))
            out.append((src[i], H[i, 0], k, dist, brg, math.degrees(th - tilt - ref), H[i, 1], H[i, 2], H[i, 5]))
    return np.array(out)
if __name__ == "__main__":
    nm, tags = sys.argv[1], sys.argv[2].split(","); o = run(tags); np.save(S + "nf_" + nm, o)
    db = [.08, .10, .12, .15, .19, .24, .32, .42, .6]
    print(f"== {nm} {tags} n={len(o)}  (값: 중앙값 도 ± 표준편차/개수)"); print(" 쪽      " + " ".join(f"{a * 100:3.0f}-{b * 100:3.0f}cm     " for a, b in zip(db, db[1:])))
    for side, c in (("앞", 0), ("왼", 90), ("뒤", 180), ("오른", -90)):
        row = []
        for a, b in zip(db, db[1:]):
            x = o[(o[:, 3] >= a) & (o[:, 3] < b) & (np.abs((o[:, 4] - c + 180) % 360 - 180) < 25), 5]
            row.append(f"{np.median(x):+5.2f}±{x.std():.1f}/{len(x):<4d}" if len(x) > 4 else "      .       ")
        print(f" {side:3s}", " ".join(row))
