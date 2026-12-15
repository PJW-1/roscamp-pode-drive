"""모드 전환 절차 뼈대 (C-15 앞부분): 몸통이 비어 있어 아무도 모르게 쓰지 못하는지만 본다."""
import pytest
from service_bridge.core import mode_switch as ms

STEPS = [
    (ms.begin_switch, (None, "TEST", 1)),
    (ms.pause_for_switch, (None, 1)),
    (ms.switch_waiting, (None, "RUNNING", True)),
    (ms.entry_close_slot, (None,)),
    (ms.switch_database, ("TEST",)),
    (ms.exit_close_slot, (None,)),
    (ms.switch_completed, ("RUNNING", 5, 5)),
    (ms.finish_switch, ()),
]


@pytest.mark.parametrize("fn,args", STEPS, ids=[f.__name__ for f, _ in STEPS])
def test_every_step_is_not_implemented_yet(fn, args):
    with pytest.raises(NotImplementedError):
        fn(*args)


def test_current_switch_is_none_by_default():
    assert ms.current_switch() is None
