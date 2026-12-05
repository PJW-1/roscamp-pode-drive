"""ScanFilter의 트레이 기둥 점 지우기(rclpy 필요): 기본 꺼짐은 scan을 그대로 낸다."""
import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("tf2_ros")


def _node(*args):
    rclpy.init(args=["--ros-args", *args])
    from pode_scan_filter.node import ScanFilter
    node = ScanFilter()
    sent = []
    node.pub = type("Rec", (), {"publish": staticmethod(sent.append)})()
    return node, sent


@pytest.fixture
def make():
    made = []

    def build(*args):
        node, sent = _node(*args)
        made.append(node)
        return node, sent

    yield build
    for node in made:
        node.destroy_node()
    rclpy.try_shutdown()


def _scan():
    from sensor_msgs.msg import LaserScan
    s = LaserScan()
    s.angle_min, s.angle_increment, s.range_min, s.range_max = -3.14159, 0.0174533, 0.05, 12.0
    s.ranges = [0.1] * 90 + [float("inf"), float("nan")] + [2.0] * 100
    return s


def test_off_by_default_leaves_the_scan_identical(make):
    node, sent = make()
    assert node.tray_windows == []
    scan = _scan()
    before = [repr(r) for r in scan.ranges]
    node.on_scan(scan)
    assert [repr(r) for r in sent[0].ranges] == before


def test_windows_without_a_range_stay_off(make):
    node, sent = make("-p", "tray_windows:=-170,-160")
    assert node.tray_windows == []
    node.on_scan(_scan())
    assert sum(1 for r in sent[0].ranges if r != r) == 1  # only the input NaN


def test_with_a_window_and_range_near_points_in_it_become_nan(make):
    node, sent = make("-r", "__ns:=/pode1", "-p", "tray_windows:=-170,-160", "-p",
                      "tray_max_range_m:=0.12")
    node.on_scan(_scan())
    # 입력 NaN 하나 + 창(-170..-160도, 빔 10~19) 안의 열 개
    assert sum(1 for r in sent[0].ranges if r != r) == 1 + 10
    assert all(sent[0].ranges[i] != sent[0].ranges[i] for i in range(10, 20))
    assert sent[0].ranges[9] == pytest.approx(0.1) and sent[0].ranges[20] == pytest.approx(0.1)
    assert sent[0].ranges[90] == float("inf")


def test_a_range_above_the_bound_stays_off(make):
    node, sent = make("-p", "tray_windows:=-170,-160", "-p", "tray_max_range_m:=0.16")
    assert node.tray_windows == []
    node.on_scan(_scan())
    assert sum(1 for r in sent[0].ranges if r != r) == 1


def test_the_bound_itself_is_allowed(make):
    node, _ = make("-r", "__ns:=/pode1", "-p", "tray_windows:=-170,-160", "-p",
                   "tray_max_range_m:=0.15")
    assert node.tray_windows == [(-170.0, -160.0)]


@pytest.mark.parametrize("ns", ["/", "/pode2", "/pode3", "/pode10"])
def test_the_filter_stays_off_unless_the_namespace_is_pode1(make, ns):
    node, sent = make("-r", f"__ns:={ns}", "-p", "tray_windows:=-170,-160", "-p",
                      "tray_max_range_m:=0.12")
    assert node.tray_windows == []
    node.on_scan(_scan())
    assert sum(1 for r in sent[0].ranges if r != r) == 1  # only the input NaN
