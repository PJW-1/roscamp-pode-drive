import pickle, sys, math
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
s = pickle.load(open(sys.argv[1], "rb")); out = sys.argv[2]
def arr(g):
    return np.frombuffer(g["data"], dtype=np.uint8).reshape(g["h"], g["w"]), g
def body(x, y, th, L=0.12, W=0.112, cx=-0.018):
    pts = [(cx + L/2, W/2), (cx + L/2, -W/2), (cx - L/2, -W/2), (cx - L/2, W/2)]
    c, sn = math.cos(th), math.sin(th)
    return [(x + c*px - sn*py, y + sn*px + c*py) for px, py in pts]
fig, axs = plt.subplots(2, 2, figsize=(16, 9))
for ax, key, title in [(axs[0][0], "/pode3/map", "static map"), (axs[0][1], "/pode3/keepout_filter_mask", "keepout mask"),
                       (axs[1][0], "/pode3/global_costmap/costmap", "global costmap"), (axs[1][1], "/pode3/local_costmap/costmap", "local costmap (odom frame, NOT aligned to map)")]:
    a, g = arr(s[key])
    ext = (g["ox"], g["ox"] + g["w"]*g["res"], g["oy"], g["oy"] + g["h"]*g["res"])
    v = a.astype(np.int8).astype(float)  # OccupancyGrid 값: -1 모름, 0 ~ 100
    rgb = np.dstack([1.0 - np.clip(v, 0, 100) / 100.0] * 3)
    rgb[v < 0] = (0.75, 0.85, 1.0)  # 모름은 옅은 파랑
    rgb[v >= 99] = (0.0, 0.0, 0.0)  # INSCRIBED(99) · LETHAL(100)은 검정
    ax.imshow(rgb, origin="lower", extent=ext, interpolation="nearest")
    for k, col in (("/pode3/amcl_pose", "red"), ("/pode3/sim/truth", "lime")):
        x, y, th = s[k]
        ax.add_patch(Polygon(body(x, y, th), closed=True, fill=False, ec=col, lw=1.5))
        ax.arrow(x, y, 0.08*math.cos(th), 0.08*math.sin(th), color=col, width=0.004)
    ax.plot([0.14], [0.29], "b*", ms=12)
    ax.set_xlim(-0.05, 1.85); ax.set_ylim(-0.05, 0.85); ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_title(f"{title} (res {g['res']:.4f})  red=AMCL  green=truth  blue*=goal (0.14,0.29)")
plt.tight_layout(); plt.savefig(out, dpi=110)
a, g = arr(s["/pode3/global_costmap/costmap"])
# 계획이 지나야 할 남쪽 통로 띠(y 0.20~0.36)에서 x마다 가장 낮은 비용
xs = []
for x in np.arange(0.10, 1.32, 0.04):
    i = int((x - g["ox"]) / g["res"])
    j0, j1 = int((0.18 - g["oy"]) / g["res"]), int((0.40 - g["oy"]) / g["res"])
    col = a[j0:j1, i]
    col = col.astype(np.int8)
    xs.append((round(float(x), 2), int(col.min()), int((col >= 99).sum()), int((col < 0).sum())))
print("corridor y 0.18..0.40 by x (x, min value, n cells >= 99, n unknown):", xs)
