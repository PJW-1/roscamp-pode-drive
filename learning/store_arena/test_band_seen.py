"""선생이 세우는 자리에서 사람이 화각 안인지 재는 도구 (band_seen.py) 시험.
Run: python -m pytest learning/store_arena/test_band_seen.py -q (no Isaac)."""

import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import band_seen as B  # noqa: E402

T, DT = 100, 0.05


def record(d, episodes):
    """episodes: (세운 스텝, 끝난 스텝, 스텝마다의 사람 자리 (T, 2)) 목록. 로봇은 원점에서 +x 를 봄."""
    n = len(episodes)
    hold, done, person = np.zeros((T, n), bool), np.zeros((T, n), bool), np.zeros((T, n, 2, 2), np.float32)
    for e, (held, end, where) in enumerate(episodes):
        hold[list(held), e] = True
        done[end, e] = True
        person[:, e, 0] = where
        person[:, e, 1] = (0.5, 0.0)  # 카트는 세지 않음
    os.makedirs(d, exist_ok=True)
    np.savez(os.path.join(d, "rollouts.npz"), dt=DT, blocked=hold, done=done, pose=np.zeros((T, n, 3), np.float32), mover_xy=person)
    return str(d)


def at(x, y):
    return np.tile(np.array((x, y), np.float32), (T, 1))


def test_counts_the_held_steps_and_the_last_release_in_the_camera_cone(tmp_path):
    front, side, close = at(0.5, 0.0), at(0.3, 0.4), at(0.12, 0.0)
    leaves = at(0.5, 0.0)
    leaves[40:] = (0.3, 0.4)  # 세우는 동안 (20 ~ 59) 의 가운데서 옆으로 나감
    d = record(tmp_path / "e", [
        (range(20, 60), 80, front), (range(20, 60), 80, side), (range(20, 60), 80, close), (range(20, 60), 80, leaves),
        (range(20, 25), 80, front),  # 0.5 s 보다 짧게 섬: 세지 않음
        (range(20, 81), 80, front),  # 끝까지 세움: 풀어 준 때가 없음
        ([*range(20, 40), *range(90, 100)], 60, front),  # 끝난 뒤 (다음 에피소드) 는 보지 않음
    ])
    r = B.seen(d)
    assert (r["waits"], r["releases"], r["releases_in_view"]) == (6, 5, 2)
    assert r["held_steps"] == 4 * 40 + 61 + 20 and r["held_in_view"] == 40 + 21 + 61 + 20
    assert abs(r["unseen_s_median"] - 1.0) < 1e-6  # 0, 0, 1.0 (스텝 39 끝에 마지막으로 봄, 59 끝에 정함), 끝내 못 봄 둘


def test_a_decision_is_read_from_the_state_before_its_step(tmp_path):
    """규칙은 스텝의 물리 전 상태로 정하고 rollouts 는 물리 뒤 상태를 적는다. 끝난 스텝의 사람 자리는 다음 에피소드의 것이다."""
    just_in, reset = at(0.3, 0.4), at(0.3, 0.4)
    just_in[59] = (0.5, 0.0)  # 스텝 59 끝 = 스텝 60 이 풀어 주기로 정할 때 보인 것
    reset[60:] = (0.5, 0.0)  # 60 에서 끝나 초기화된 뒤의 자리
    r = B.seen(record(tmp_path / "in", [(range(20, 60), 80, just_in)]))
    assert (r["releases"], r["releases_in_view"]) == (1, 1)
    r = B.seen(record(tmp_path / "out", [(range(20, 60), 60, reset)]))
    assert (r["releases"], r["releases_in_view"]) == (1, 0)


def test_the_command_line_needs_enough_waits_and_every_run_above_the_bar(tmp_path):
    front, side = at(0.5, 0.0), at(0.3, 0.4)
    wait = range(20, 60)
    good = record(tmp_path / "good", [(wait, 80, front)] * 36 + [(wait, 80, side)] * 4)
    bad = record(tmp_path / "bad", [(wait, 80, front)] * 30 + [(wait, 80, side)] * 10)
    few = record(tmp_path / "few", [(wait, 80, front)] * 5)
    out = str(tmp_path / "s.json")
    assert B.main(["x", out, "0.8", good]) == 0
    got = json.load(open(out, encoding="utf-8"))
    assert got["pass"] and got["runs"]["good"]["share"] == 0.9
    assert B.main(["x", out, "0.8", good, bad]) == 1 and not json.load(open(out, encoding="utf-8"))["pass"]
    assert B.main(["x", out, "0.8", few]) == 1  # 센 판이 모자라면 합격이 아님
