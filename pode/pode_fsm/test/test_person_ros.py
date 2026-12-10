"""PersonInputs 감지 변환: ROS 그래프 없이 가짜 TF · 시계로 본다."""
import math
import threading

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_ros import ExtrapolationException, LookupException
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from pode_fsm.person_ros import PersonInputs
from pode_fsm.person_watch import PersonParams

STAMP = TimeMsg(sec=100, nanosec=0)


class Clock:
    def __init__(self, sec):
        self.sec = sec

    def now(self):
        return Time(seconds=self.sec)


class Owner:
    def __init__(self, sec=100.05):
        self.clock = Clock(sec)
        self.warned = []

    def get_clock(self):
        return self.clock

    def get_logger(self):
        owner = self

        class Log:
            def warn(self, text):
                owner.warned.append(text)
        return Log()


class Tf:
    """처음 misses번은 아직 없다고(미래 외삽) 답하고, 그 뒤 (1, 2, 90°)를 준다."""

    def __init__(self, misses=0, error=None):
        self.misses, self.error, self.asked = misses, error, []

    def lookup_transform(self, target, source, stamp):
        self.asked.append(stamp)
        if self.error is not None:
            raise self.error
        if self.misses > 0:
            self.misses -= 1
            raise ExtrapolationException("future")
        t = TransformStamped()
        t.transform.translation.x, t.transform.translation.y = 1.0, 2.0
        q = t.transform.rotation
        q.z, q.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
        return t


class Fsm:
    def __init__(self):
        self.seen = []

    def see(self, now, items, lost=False):
        self.seen.append((list(items), lost))


def inputs(tf, owner=None):
    p = object.__new__(PersonInputs)  # 구독 · 액션 없이 변환만 본다
    p._owner, p.p, p._fsm, p._lock = owner or Owner(), PersonParams(enabled=True), Fsm(), \
        threading.RLock()
    p._tf, p._map, p._warned, p._pending = tf, "map", set(), None
    return p


def message(kind="person", x=0.5, y=0.0):
    msg = Detection3DArray()
    msg.header.stamp, msg.header.frame_id = STAMP, "base_footprint"
    det = Detection3D()
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id, hyp.hypothesis.score = kind, 1.0
    det.results.append(hyp)
    det.bbox.center.position.x, det.bbox.center.position.y = x, y
    msg.detections.append(det)
    return msg


def test_a_detection_is_moved_with_the_transform_at_its_own_stamp():
    tf = Tf()
    p = inputs(tf)
    p._on_vision(message())
    [(items, lost)] = p._fsm.seen
    assert tf.asked == [Time.from_msg(STAMP)] and not lost
    [seen] = items
    assert seen.kind == "person"
    assert math.isclose(seen.x, 1.0, abs_tol=1e-9) and math.isclose(seen.y, 2.5, abs_tol=1e-9)


def test_a_detection_waits_for_its_transform_instead_of_using_the_latest():
    tf = Tf(misses=1)
    p = inputs(tf)
    p._on_vision(message())
    assert p._fsm.seen == []
    p.poll()  # 다음 tick: TF가 왔다
    [([seen], _)] = p._fsm.seen
    assert math.isclose(seen.x, 1.0, abs_tol=1e-9) and math.isclose(seen.y, 2.5, abs_tol=1e-9)
    assert tf.asked == [Time.from_msg(STAMP)] * 2


def test_a_detection_whose_transform_never_comes_is_dropped():
    tf = Tf(misses=99)
    p = inputs(tf, Owner(sec=100.6))  # stale_s 0.5보다 오래됨
    p._on_vision(message())
    p.poll()
    assert p._fsm.seen == [] and p._pending is None


def test_a_missing_frame_is_warned_once_and_not_fed():
    p = inputs(Tf(error=LookupException("no frame")))
    p._on_vision(message())
    p._on_vision(message())
    assert p._fsm.seen == [] and len(p._owner.warned) == 1


def test_lost_and_empty_messages_need_no_transform():
    tf = Tf(error=LookupException("no frame"))
    p = inputs(tf)
    p._on_vision(message(kind="camera_lost"))
    empty = Detection3DArray()
    empty.header.stamp, empty.header.frame_id = STAMP, "base_footprint"
    p._on_vision(empty)
    assert p._fsm.seen == [([], True), ([], False)] and tf.asked == []
