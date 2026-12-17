"""Gazebo 충돌 모양의 바닥 윤곽(base_footprint 틀, m)을 만든다.
메이커 충돌 STL(base_link · 램프 · 캐스터 · 라이다)의 모든 점 + wheel_shape=real 바퀴 · 카메라 · 화면 · 캐스터 바퀴의 볼록 껍질.
높이를 무시하고 바닥에 겹쳐 놓은 것이라 실제 몸보다 작지 않다(그래서 '닿지 않음' 쪽 판정은 안전하다).
STL 폴더는 PINKY_STL(기본 ~/pinky_deps_ws/src/pinky_pro/pinky_description/meshes/collision)."""
import math, os, struct
import numpy as np
STL = os.path.expanduser(os.environ.get("PINKY_STL", "~/pinky_deps_ws/src/pinky_pro/pinky_description/meshes/collision"))
# 각 STL을 base_footprint 틀로 옮기는 거리(pinky.urdf.xacro의 고정 관절: base_link z 0.028, 캐스터 −0.0585, 라이다 −0.017)
OFFSET = {"base_link.stl": (0, 0), "caster_mount.stl": (-0.0585, 0), "caster_rotate.stl": (-0.0585, 0),
          "robot_lamp.stl": (0, 0), "rplidar_c1.stl": (-0.017, 0)}


def vertices(path):
    b = open(path, "rb").read()
    if b[:5] == b"solid" and b"facet" in b[:300]:
        return np.array([[float(v) for v in l.split()[1:4]] for l in b.decode(errors="ignore").splitlines()
                         if l.split()[:1] == ["vertex"]])
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3).astype(float)


def box(x0, x1, y0, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def hull(P):
    P = sorted(set((round(x, 5), round(y, 5)) for x, y in P))
    cr = lambda o, a, b: (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(P):
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 0: up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


pts = [(x + ox, y + oy) for name, (ox, oy) in OFFSET.items() for x, y, _ in vertices(os.path.join(STL, name))]
pts += box(-0.028, 0.028, 0.0473, 0.0488) + box(-0.028, 0.028, -0.0488, -0.0473)  # 바퀴 원판
pts += box(-0.026, 0.026, 0.0488, 0.0560) + box(-0.026, 0.026, -0.0560, -0.0488)  # 바퀴 링
pts += box(0.0165, 0.0386, -0.0225, 0.0225) + box(0.0125, 0.0421, -0.038, 0.038)  # 카메라 · 화면(기운 상자의 바닥 그림자)
pts += [(-0.0695 + 0.0065 * math.cos(a), 0.0065 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 24)]  # 캐스터 바퀴
H = hull(pts)
if __name__ == "__main__":
    print(len(pts), "points; hull", len(H))
    print([(round(x*1000, 1), round(y*1000, 1)) for x, y in H])
