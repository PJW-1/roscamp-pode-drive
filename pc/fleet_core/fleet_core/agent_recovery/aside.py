# ---- 다른 로봇이 그 자리에서 통로 한쪽 면에 붙어 서서 길을 내주는 움직임(make_way의 left · right) ----
# 어느 로봇이 어느 쪽인지는 모델이 고르고(사용자 지시 12-24), 설 자리와 꺾은 길은 청소 로봇의 붙어 서기 계산(tuck.plan)이 정한다.
# left · right는 비켜 줄 로봇이 보는 방향에서의 왼쪽 · 오른쪽이다. 검사는 drive와 같은 것(drive.check)을 그 로봇의 둘레로 한다.
from __future__ import annotations

import math
from dataclasses import dataclass, replace

from fleet_core import tuck

from . import drive
from .contract import RIGHT, UNKNOWN_NEAR

CLEAR_M = 0.05  # 붙어 설 때 옆면과 진열대 · 벽 사이(청소 로봇의 clean_tuck_clear_m과 같다. 더 붙으면 다시 떠날 때 돌지 못한다)
# 꺾은 뒤 tuck의 5 cm만 곧게 가면 로봇은 9도쯤 틀어져 4 mm 덜 붙은 채 선다(따라가는 앞보기 10 cm). 옆에 남는 폭이 mm 단위로 모자라는
# 통로라, 자리가 있으면 이만큼 더 가서 나란히 세운다
GO_ON_M = (0.05, 0.02, 0.0)
SPARE_M = 0.03  # 길 끝에서 이만큼 더 가도 되는 자리를 먼저 고른다: 가는 동안 위치 추정이 바뀌면 앞의 물체가 가까워 보여 감시가 세운다
ALONG_RAD = math.radians(30)  # 통로 방향에서 이보다 틀어져 보면 붙어 서지 않는다
SHIFT_MIN_M = 0.02  # 옆으로 이보다 적게 가면 이미 붙어 선 것이다
PASS_M = 0.185  # 옆에 남는 폭이 이보다 좁으면 다른 로봇이 관제 검사(몸 반지름 8.5 cm 둘 + 1.5 cm)로 지나가지 못한다


@dataclass(frozen=True)
class Aside:
    spot: tuple  # 설 자리 (x, y, 방향)
    path: tuple  # 로봇에 보낼 길 (x, y, 방향)들
    road: tuple  # 가는 동안 몸이 지날 자세들(제자리에서 도는 동안도 든다)
    legs: tuple  # 검사에 쓴 drive.Leg 둘
    beside_m: float  # 붙어 선 옆에 남는 통로 폭


def plan(f, side: str) -> tuple[str, Aside | None]:
    """f(비켜 줄 로봇의 Frame)가 side 쪽 면에 붙어 설 길. 안 되면 (까닭, None)."""
    if f.near is None:
        return UNKNOWN_NEAR, None
    if f.lost:
        return "its pose does not fit the map", None
    (x, y, yaw), site = f.pose, f.site
    axis = 0 if abs(math.cos(yaw)) >= abs(math.sin(yaw)) else 1
    lo, hi = tuck.faces(site.shelves, site.bounds(), (x, y), axis, tuck.AISLE_LOOK_M)
    if not 0.0 < hi - lo <= tuck.AISLE_MAX_M:
        return "it does not stand in an aisle", None
    ahead = (0.0 if math.cos(yaw) > 0 else math.pi) if axis == 0 else math.copysign(math.pi / 2, math.sin(yaw))
    if abs(math.remainder(yaw - ahead, math.tau)) > ALONG_RAD:
        return "it does not face along the aisle", None
    # 왼쪽이 좌표가 큰 쪽인 때: +x를 볼 때와 -y를 볼 때
    left_is_high = math.cos(ahead) > 0.5 or math.sin(ahead) < -0.5
    low = left_is_high is (side == RIGHT)
    beside = hi - lo - CLEAR_M - 2 * tuck.BODY_HALF_M
    if beside < PASS_M:
        return f"only {beside:.2f} m of the aisle would stay free beside it, too little for a robot to pass", None
    got = tuck.plan(site.shelves, site.bounds(), (x, y), yaw, axis, clear=CLEAR_M, radius=f.scene.body_m, rows=0, low=low)
    if got is None:
        return "there is no room to stand there", None
    if abs(got.spot[1 - axis] - (x, y)[1 - axis]) < SHIFT_MIN_M:
        return "it already stands at that side", None
    corner = got.path[1]
    slant = math.atan2(corner[1] - y, corner[0] - x)
    from .view import inside_held  # view가 이 모듈을 쓴다
    for spare, on in ((spare, on) for spare in (SPARE_M, 0.0) for on in GO_ON_M):
        spot = (got.spot[0] + on * math.cos(ahead), got.spot[1] + on * math.sin(ahead))
        legs = (drive.Leg(1, math.dist((x, y), corner), turn=math.remainder(slant - yaw, math.tau)),
                drive.Leg(1, math.dist(corner, spot) + drive.SHORT_M, turn=math.remainder(ahead - slant, math.tau)))
        if not (why := drive.check(f, (legs[0], replace(legs[1], m=legs[1].m + spare)), inside_held)):
            break
    else:
        return why, None
    at, road, path = f.pose, [], []
    for leg in legs:
        road += [drive.place(at, q) for q in drive.shape(leg)]
        way = [drive.place(at, q) for q in drive.road(leg)]
        path += [*way[:-1:2], way[-1]]
        at = way[-1]
    return "", Aside((*spot, math.remainder(ahead, math.tau)), tuple(path), tuple(road), legs, beside)

