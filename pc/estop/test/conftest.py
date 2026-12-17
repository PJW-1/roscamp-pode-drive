"""estop 시험 공용 fixture. ROS는 가져오지 않는다."""
import pytest
from estop.state import EStopCore, StateFile


class Published(list):
    """발행한 값을 쌓고, 발행 순간 디스크에 있던 값을 disk에 나란히 쌓는다."""

    def __init__(self, store):
        super().__init__()
        self._store = store
        self.disk = []

    def __call__(self, value):
        self.disk.append(self._store.load())
        self.append(value)


@pytest.fixture
def make_core(tmp_path):
    def make(clock=None, path=None, log=None):
        store = StateFile(path or tmp_path / "estop_state.json")
        published = Published(store)
        core = EStopCore(store, clock or (lambda: 1_000), published,
                         log=log or (lambda msg: None))
        return core, published
    return make
