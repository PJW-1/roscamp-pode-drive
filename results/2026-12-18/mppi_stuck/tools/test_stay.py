"""stay.py stays() 시험(WSL ROS 환경에서: python3 test_stay.py). 판정 도구라 plan.md 4절 정의를 지키는지 본다."""
import math
import stay

HZ = 50


def track(points):
    """[(초, x, y, 방향 도)] 구간을 HZ로 채운다(각 구간 안은 그 자리에 그대로)."""
    out, t = [], 0.0
    for span, x, y, deg in points:
        for _ in range(int(span * HZ)):
            out.append((t, x, y, math.radians(deg)))
            t += 1 / HZ
    return out


def cmds_for(tr):
    return [p[0] for p in tr]  # 50 Hz cmd_vel(제어기가 몰았다)


sx, sy = stay.SPOT
# Codex 12-18 예: 10.1 cm 자리에서 0.5 s, 2 mm 들어와 9.9 cm에서 9 s 그대로 → 머묾 하나(약 9 s)
tr = track([(0.5, sx + 0.101, sy, 0), (9.0, sx + 0.099, sy, 0), (1.0, sx + 0.5, sy, 0)])
got = stay.stays(tr, cmds_for(tr))
assert len(got) == 1 and 8.8 < got[0][1] - got[0][0] < 9.6, got
# 3 s 못 되는 정지 뒤 1.5 cm 옮겨 다시 정지: 앞 구간에 고정하면 놓친다 → 두 구간을 한 번으로 합쳐 셈
tr = track([(2.0, sx, sy, 0), (4.0, sx + 0.015, sy, 0), (1.0, sx + 0.5, sy, 0)])
got = stay.stays(tr, cmds_for(tr))
assert len(got) == 1 and got[0][1] - got[0][0] > 3.0, got
# 10 cm 밖에서만 서 있으면 0, cmd_vel이 없으면(관제가 세운 것) 0
tr = track([(9.0, sx + 0.12, sy, 0)])
assert stay.stays(tr, cmds_for(tr)) == []
tr = track([(9.0, sx, sy, 0)])
assert stay.stays(tr, []) == []
# 갇힌 머묾 둘은 둘로 센다
tr = track([(5.0, sx, sy, 0), (1.0, sx + 0.5, sy, 0), (5.0, sx, sy, 90), (1.0, sx + 0.5, sy, 0)])
assert len(stay.stays(tr, cmds_for(tr))) == 2
print("test_stay: 5 cases passed")
