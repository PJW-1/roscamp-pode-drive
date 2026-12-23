"""near_far 결과를 벽 · 놓인 쪽으로 나눠 같은 벽이 다른 쪽에 있을 때를 견준다"""
from common import *
for nm in ("p1_1223", "p1_1218", "p3_1223c", "p3_1223day", "p3_1218", "p2_1223", "p2_1218"):
    o = np.load(S + f"nf_{nm}.npy"); print(nm)
    for lo, hi in ((.08, .125), (.125, .20), (.20, .32)):
        row = []
        for k in range(4):
            for s, c in (("앞", 0), ("왼", 90), ("뒤", 180), ("오른", -90)):
                x = o[(o[:, 2] == k) & (o[:, 3] >= lo) & (o[:, 3] < hi) & (np.abs((o[:, 4] - c + 180) % 360 - 180) < 25), 5]
                if len(x) > 7: row.append(f"{'서동남북'[k]}벽:{s} {np.median(x):+.2f}/{len(x)}")
        print(f"  {lo * 100:.0f}-{hi * 100:.0f}cm ", "  ".join(row))
