"""bag의 전역 costmap에서 지도(arena_v7_a1)에 없는 막힘 칸을 묶어 장애물 대략 좌표를 낸다.
쓰는 법: python3 obstacles_from_bag.py <bag 폴더> <지도 yaml>[,<keepout yaml>...] [ns]
지도 벽에서 margin(기본 3 cm) 안의 칸은 뺀다(지도 칸과 costmap 칸의 어긋남). 묶음은 8방향 이웃."""
import sys, math
from collections import deque
import numpy as np
import yaml
from PIL import Image
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid

bag, map_yaml = sys.argv[1], sys.argv[2]
ns = sys.argv[3] if len(sys.argv) > 3 else "pode2"
margin_m = 0.03
occ_map = None
for mp in map_yaml.split(","):
    my = yaml.safe_load(open(mp))
    img = np.array(Image.open(mp.rsplit("/", 1)[0] + "/" + my["image"]).convert("L"))
    r_, o_ = my["resolution"], (my["origin"][0], my["origin"][1])
    if occ_map is None:
        res, ox, oy = r_, o_[0], o_[1]
        occ_map = np.zeros(img.shape, dtype=bool)
    assert (r_, o_, img.shape) == (res, (ox, oy), occ_map.shape), f"{mp}: 칸 · 원점 · 크기가 첫 지도와 다르다"
    occ_map |= (img < 128)[::-1, :]   # 아래가 y=0
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
topic = f"/{ns}/global_costmap/costmap"
reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
grids = []
while reader.has_next():
    t, data, _ = reader.read_next()
    grids.append((t, deserialize_message(data, OccupancyGrid)))
if not grids:
    sys.exit(f"{topic} 메시지가 없다")
# 판 동안 한 번이라도 막힌(254 → OccupancyGrid 100, 99는 inscribed라 뺀다) 칸을 모은다
seen = None
for t, gm in grids:
    a = np.array(gm.data, dtype=np.int16).reshape(gm.info.height, gm.info.width)
    seen = (a == 100) if seen is None else (seen | (a == 100))
gi = grids[-1][1].info
gres, gox, goy = gi.resolution, gi.origin.position.x, gi.origin.position.y
# 지도 벽 근처(margin) 칸을 지운다
near = np.zeros_like(occ_map)
r = int(round(margin_m / res))
ys, xs = np.nonzero(occ_map)
for dy in range(-r, r + 1):
    for dx in range(-r, r + 1):
        yy, xx = ys + dy, xs + dx
        ok = (yy >= 0) & (yy < near.shape[0]) & (xx >= 0) & (xx < near.shape[1])
        near[yy[ok], xx[ok]] = True
extra = np.zeros_like(seen)
for j, i in zip(*np.nonzero(seen)):
    x, y = gox + (i + 0.5) * gres, goy + (j + 0.5) * gres
    mi, mj = int((x - ox) / res), int((y - oy) / res)
    if 0 <= mj < near.shape[0] and 0 <= mi < near.shape[1] and near[mj, mi]:
        continue
    extra[j, i] = True
# 8방향 묶음
lab = np.zeros(extra.shape, dtype=int); n = 0; out = []
for j0, i0 in zip(*np.nonzero(extra)):
    if lab[j0, i0]:
        continue
    n += 1; q = deque([(j0, i0)]); lab[j0, i0] = n; cells = []
    while q:
        j, i = q.popleft(); cells.append((j, i))
        for dj in (-1, 0, 1):
            for di in (-1, 0, 1):
                jj, ii = j + dj, i + di
                if 0 <= jj < extra.shape[0] and 0 <= ii < extra.shape[1] and extra[jj, ii] and not lab[jj, ii]:
                    lab[jj, ii] = n; q.append((jj, ii))
    xs_ = [gox + (i + 0.5) * gres for _, i in cells]; ys_ = [goy + (j + 0.5) * gres for j, _ in cells]
    out.append((len(cells), sum(xs_) / len(xs_), sum(ys_) / len(ys_), min(xs_), max(xs_), min(ys_), max(ys_)))
out.sort(reverse=True)
print(f"전역 costmap {len(grids)}개, 칸 {gres:.3f} m, 지도 밖 막힘 묶음 {len(out)}개(칸 수 많은 순, 지도 벽 {margin_m*100:.0f} cm 안 뺌)")
print("칸수,중심x,중심y,x범위,y범위")
for c, cx, cy, x0, x1, y0, y1 in out:
    if c < 4:
        continue
    print(f"{c},{cx:.2f},{cy:.2f},{x0:.2f}~{x1:.2f},{y0:.2f}~{y1:.2f}")
