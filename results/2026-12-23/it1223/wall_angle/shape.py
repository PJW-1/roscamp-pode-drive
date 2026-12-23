"""벽 모양: 전체 맞춤 뒤 벽을 따라 5 cm마다 남은 차이(mm)를 먼 거리 · 가까운 거리로 나눠 낸다: shape.py <tags> [모형]"""
from calib import *
tags = sys.argv[1].split(","); m = sys.argv[2] if len(sys.argv) > 2 else "wbps1n"; H, D, sid, src = read(tags, int(sys.argv[3]) if len(sys.argv) > 3 else 3)
g, p, pose, r, (gx, gy, a, rr) = solve(H, D, sid, m); w = D[:, 2].astype(int); print(tags, m, len(H), show(g, p))
rng = D[:, 1]
for k, nm in enumerate("서동남북"):
    al = gy if k < 2 else gx; L = .98 if k < 2 else 1.98; e = np.arange(0, L + .001, .05 if k < 2 else .1)
    for lo, hi in ((.05, .17), (.17, .35), (.35, .8), (.8, 3)):
        q = (w == k) & (rng > lo) & (rng < hi); row = []
        for i in range(len(e) - 1):
            x = q & (al >= e[i]) & (al < e[i + 1]); row.append(f"{np.median(r[x]) * 1000:+4.0f}" if x.sum() > 15 else "   .")
        print(f" {nm} r{lo:.2f}-{hi:.2f}", " ".join(row))
