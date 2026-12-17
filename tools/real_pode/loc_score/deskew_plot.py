#!/usr/bin/env python3
"""가장 빨리 돌던 순간의 스캔을 정답 자세로 지도에 얹어, 펴기 전과 뒤를 나란히 그린다.

    python3 deskew_plot.py <자료 폴더> <편 스캔 폴더> <bag 이름> <out.png>
"""
import math
import sys
from pathlib import Path

import bagdata as bd
import matplotlib
import numpy as np
import truth as tr

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

FONT = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
if FONT.exists():  # 한글이 네모로 나오지 않게
    font_manager.fontManager.addfont(FONT)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
INK, SOFT = "#191919", "#666666"

if __name__ == "__main__":
    data, folder, b, out = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3], sys.argv[4]
    d, T, z = tr.load(data / "bags" / b, b[-5:]), np.load(data / "truth" / f"{b}.npz")["truth"], np.load(folder / f"{b}.npz")
    ok = T[T[:, 6] > 0]
    w = np.interp(ok[:, 0] + 0.05, d.odom[:, 0], d.odom[:, 5])
    i = int(np.argmax(np.abs(w)))
    k, pose, F = int(np.argmin(np.abs(d.scan_t[:, 0] - ok[i, 0]))), ok[i, 1:4], tr.Field()
    ang = d.head[0] + d.head[1] * np.arange(d.ranges.shape[1]) + math.pi
    scale, plus = tr.RANGE_FIX[b[-5:]]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), sharex=True, sharey=True, facecolor="#ffffff")
    for ax, raw, name, color in ((axes[0], np.array(d.ranges[k]), "받은 스캔", "#f47230"), (axes[1], z["ranges"][k], "편 스캔", "#257de0")):
        use = np.isfinite(raw) & (raw > tr.R_MIN) & (raw < tr.R_MAX)
        r = (raw[use] - plus) / scale
        p = bd.compose(pose, np.stack([r * np.cos(ang[use]) + tr.LIDAR_X, r * np.sin(ang[use]), 0 * r], -1))
        e = 100 * np.abs(F.at(p[:, 0], p[:, 1])[0])
        x, y = F.ox + F.res * (np.arange(F.d.shape[1]) + 0.5), F.oy + F.res * (np.arange(F.d.shape[0]) + 0.5)
        ax.contour(x, y, F.d, levels=[0], colors="#9c9c9c", linewidths=1)
        ax.scatter(p[:, 0], p[:, 1], s=9, color=color, linewidths=0, zorder=3)
        ax.plot(*pose[:2], marker=(3, 0, math.degrees(pose[2]) - 90), ms=11, color=INK, zorder=4)
        ax.set_title(f"{name}: 벽까지 거리 중앙값 {np.median(e):.1f} cm, 90 % {np.percentile(e, 90):.1f} cm", color=INK, fontsize=12, loc="left")
        ax.set_aspect("equal")
        ax.tick_params(colors=SOFT, length=0)
        for s in ax.spines.values():
            s.set_visible(False)
        ax.set_xlabel("x (m)", color=SOFT)
    axes[0].set_ylabel("y (m)", color=SOFT)
    fig.suptitle(f"{b}, {abs(math.degrees(w[i])):.0f}도/s로 도는 순간의 라이다 한 바퀴 (회색 선: 지도의 벽, 검은 세모: 로봇)", color=INK, fontsize=13, x=0.02, ha="left")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(out, f"{math.degrees(w[i]):.1f}도/s")
