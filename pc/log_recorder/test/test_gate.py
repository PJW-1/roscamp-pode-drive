from log_recorder.gate import StateGate, fingerprint, level_admit


def test_gate_first_message_admitted():
    assert StateGate().admit("/a", {"x": 1}, 0.0) is True


def test_gate_same_value_within_period_rejected():
    g = StateGate()
    assert g.admit("/a", {"x": 1}, 0.0)
    assert g.admit("/a", {"x": 1}, 0.5) is False


def test_gate_same_value_after_period_admitted():
    g = StateGate()
    assert g.admit("/a", {"x": 1}, 0.0)
    assert g.admit("/a", {"x": 1}, 1.0) is True
    # 저장 시각이 1.0으로 갱신되어 1.5는 거절
    assert g.admit("/a", {"x": 1}, 1.5) is False


def test_gate_changed_value_admitted_immediately():
    g = StateGate()
    assert g.admit("/a", {"state": 1}, 0.0)
    assert g.admit("/a", {"state": 2}, 0.1) is True


def test_gate_ignores_stamp_only_change():
    g = StateGate()
    assert g.admit("/a", {"stamp": {"sec": 1}, "v": 1}, 0.0)
    assert g.admit("/a", {"stamp": {"sec": 2}, "v": 1}, 0.1) is False
    assert g.admit("/b", {"items": [{"stamp": 1, "v": 1}]}, 0.0)
    assert g.admit("/b", {"items": [{"stamp": 2, "v": 1}]}, 0.1) is False
    assert fingerprint({"a": [{"stamp": 1, "b": 2}]}) == fingerprint({"a": [{"stamp": 9, "b": 2}]})


def test_gate_topics_independent():
    g = StateGate()
    assert g.admit("/a", {"x": 1}, 0.0)
    assert g.admit("/b", {"x": 1}, 0.1) is True
    assert g.admit("/a", {"x": 1}, 0.2) is False


def test_level_admit():
    assert level_admit({"level": 20}, 30) is False
    assert level_admit({"level": 30}, 30) is True
    assert level_admit({"level": 40}, 30) is True
