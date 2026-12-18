#!/usr/bin/env python3
"""band.py 시험(WSL, ROS 환경에서 python3 test_band.py)."""
import math

import band
import movers as mv

SHELF = mv.rect(0.0, 0.0, 1.0, 0.1)
BODY = [(-0.05, -0.05), (0.05, -0.05), (0.05, 0.05), (-0.05, 0.05)]
# 몸을 진열대 위 변에 2 cm 걸침: 맞닿은 부분은 x 0.45 ~ 0.55, y 0.08 ~ 0.101
region = band.clip(mv.to_world(BODY, 0.5, 0.13, 0.0), SHELF)
assert min(p[0] for p in region) == 0.45 and max(p[0] for p in region) == 0.55, region
assert math.isclose(min(p[1] for p in region), 0.08) and math.isclose(max(p[1] for p in region), 0.101), region
assert band.inside_one(region, [(0.4, 0.05, 0.6, 0.2)])
# 띠가 맞닿은 부분보다 1 mm 좁으면 밖이다(2 mm 표본이 놓칠 수 있던 경우)
assert not band.inside_one(region, [(0.451, 0.05, 0.6, 0.2)])
# 띠 두 개에 나눠 걸치면 밖으로 친다
assert not band.inside_one(region, [(0.4, 0.05, 0.5, 0.2), (0.5, 0.05, 0.6, 0.2)])
# 1 mm 안에 떠 있으면 얇은 띠 모양 부분이 남는다, 2 mm 떨어지면 없다
assert band.clip(mv.to_world(BODY, 0.5, 0.1505, 0.0), SHELF)
assert band.clip(mv.to_world(BODY, 0.5, 0.152, 0.0), SHELF) == []
# 기울어진 몸: 꼭짓점 하나만 들어가도 잘린 부분이 그 꼭짓점을 갖는다
tilted = mv.to_world(BODY, 0.5, 0.16, math.radians(45))
region = band.clip(tilted, SHELF)
low = min(tilted, key=lambda p: p[1])
assert any(math.isclose(p[0], low[0]) and math.isclose(p[1], low[1]) for p in region), region
# 자세: 기록된 자세(띠 밖에서 닿음)를 20 ms 자세 사이에서 빠뜨리지 않는다
track = [(0.005, 0.5, 0.3, 0.0), (0.013, 0.5, 0.13, 0.0), (0.019, 0.5, 0.3, 0.0)]  # 20 ms 배수 시각이 하나도 없다
assert (0.013, 0.5, 0.13, 0.0) in band.poses(track)
hit, outside, *_ = band.check(track, BODY, [SHELF], [(0.0, 0.2, 1.0, 0.3)])
assert hit == 1 and outside == 1, (hit, outside)
print("test_band: 8 cases passed")
