"""contacts.py의 속도 · 정지 판정이 접촉 뒤 자료를 쓰지 않는지 본다(ROS 없이: python3 test_contacts.py)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contacts as c  # noqa: E402


def track():
    # 0 ~ 1 s 서 있다가 1 s(접촉)부터 0.1 m/s로 움직인다. 표본 간격 0.04 s
    rows = []
    for k in range(51):
        t = k * 0.04
        x = 0.0 if t <= 1.0 else 0.1 * (t - 1.0)
        rows.append((t, x, 0.0, 0.0))
    return rows


def test_stopped_ignores_motion_after_contact():
    truth = track()
    times = [r[0] for r in truth]
    i = 25  # t = 1.0, 접촉 표본
    assert c.max_speed_before(truth, times, i) < c.STOP_V
    assert c.velocity(truth, times, truth[i][0]) == (0.0, 0.0)


def test_short_burst_before_contact_is_seen():
    truth = track()
    # 접촉 0.2 s 전 한 표본만 1 cm 튀었다 돌아온다: 평균이면 가려지지만 최댓값은 잡아야 한다
    truth[20] = (truth[20][0], 0.01, 0.0, 0.0)
    times = [r[0] for r in truth]
    assert c.max_speed_before(truth, times, 25) > c.STOP_V


def test_window_start_excludes_earlier_sample():
    # 표본이 0.79 · 0.81 · 1.0 s에 있고 0.79 → 0.81 사이에만 움직였다. 창 [0.8, 1.0]에는 움직임이 없다
    truth = [(0.79, 0.0, 0.0, 0.0), (0.81, 0.01, 0.0, 0.0), (1.0, 0.01, 0.0, 0.0)]
    times = [r[0] for r in truth]
    assert c.velocity(truth, times, 1.0) == (0.0, 0.0)
    # 정지 판정도 같다: 창 [0.5, 1.0] 밖(0.49 → 0.51)의 움직임은 세지 않는다
    truth = [(0.49, 0.0, 0.0, 0.0), (0.51, 0.01, 0.0, 0.0), (0.75, 0.01, 0.0, 0.0), (1.0, 0.01, 0.0, 0.0)]
    times = [r[0] for r in truth]
    assert c.max_speed_before(truth, times, 3) < c.STOP_V


def test_mover_pose_is_not_after_contact():
    # 대역 표본이 0.98 · 1.02 s에 있고 접촉은 1.0 s: 다가간 방향은 0.98 s 자세로 구한다
    mtrack = [(0.98, (1.0, 0.0, 0.0)), (1.02, (2.0, 0.0, 0.0))]
    mtimes = [m[0] for m in mtrack]
    assert c.mover_pose_before(mtrack, mtimes, 0, 1.0) == (1.0, 0.0, 0.0)


if __name__ == "__main__":
    test_stopped_ignores_motion_after_contact()
    test_short_burst_before_contact_is_seen()
    test_window_start_excludes_earlier_sample()
    test_mover_pose_is_not_after_contact()
    print("4 passed")
