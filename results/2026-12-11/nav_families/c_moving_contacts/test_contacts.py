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


if __name__ == "__main__":
    test_stopped_ignores_motion_after_contact()
    test_short_burst_before_contact_is_seen()
    print("2 passed")
