"""급행 통로에서 3 cm 규칙이 후진을 얼마나 거절하는지 잰다(물체 없음). PYTHONPATH는 README "다시 돌리기"와 같게."""
import math
import numpy as np
from agent_local import fixed_points, local_costmap
from fleet_core.agent_recovery.local_map import LocalMap, NearView
from fleet_core.fleet_map import load_fleet_map
for layout, y0 in (("d2", 0.89), ("v7", 0.887)):
    site = load_fleet_map(layout); pts = fixed_points(site)
    print(layout, "EXPRESS y", y0)
    for d in (0.03, 0.06, 0.12):
        print(f"  back {d:.2f} m")
        for lat in (0.0, 0.01, 0.02):
            row = []
            for deg in (0, 1, 2, 3, 4, 5):
                ok = n = 0
                for sx in np.arange(0.9, 1.1, 0.0125/3):          # 칸 경계와 어긋나는 자리들
                    for sgn in (-1, 1):
                        for s2 in (-1, 1):
                            pose = (sx, y0 + s2 * lat + 0.0031 * (n % 4 - 1.5), sgn * math.radians(deg))
                            v = NearView(LocalMap(local_costmap(pose, pts), (0., 0., 0.)), pose)
                            ok += not v.back(d); n += 1
                row.append(f"{deg}deg {100*ok/n:3.0f}%")
            print(f"    off centre {lat*100:.0f} cm: " + "  ".join(row))
