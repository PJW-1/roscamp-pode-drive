"""compare_video.py: 틈 계산, 기록 읽기, 전체 결과 세기 (그리기는 보지 않는다)."""

import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))

import arena_spec as arena  # noqa: E402
import compare_video as cv  # noqa: E402
import stuck_spec as ss  # noqa: E402

BOXES = np.array([(-0.05, -0.05, 2.03, 0.0), (-0.05, 0.98, 2.03, 1.03), (-0.05, 0.0, 0.0, 0.98), (1.98, 0.0, 2.03, 0.98),
                  (0.654, 0.754, 1.574, 0.794), (0.704, 0.364, 1.014, 0.404), (1.264, 0.364, 1.574, 0.404), (0.24, 0.0, 0.26, 0.1)])


def test_nearest_is_the_gap_the_env_ends_on():
    rng = np.random.default_rng(1)
    poses = np.column_stack((rng.uniform(0.1, 1.88, 600), rng.uniform(0.1, 0.88, 600), rng.uniform(-3.1, 3.1, 600)))
    env = ss.clearance(poses[:, :2], poses[:, 2], np.tile(BOXES, (len(poses), 1, 1)), arena.ArenaSpec())
    free = env > 0  # 겹친 자세는 두 점으로 말할 수 없다
    assert free.sum() > 200
    for pose, want in zip(poses[free], env[free], strict=True):
        gap, body, rect, _ = cv.nearest(pose, BOXES)
        assert gap == pytest.approx(want, abs=1e-7)  # env 식은 단정밀도
        assert np.linalg.norm(body - rect) == pytest.approx(gap, abs=1e-12)


def write(folder, last_y, code=1, hit=0, graze=1, pose=True):
    """한 에피소드 세 스텝: 남쪽 벽으로 내려간다."""
    folder.mkdir(exist_ok=True)
    p = np.array([[0.4, 0.3, 0.0], [0.4, 0.2, 0.0], [0.4, last_y, 0.0]])
    extra = {"pose": p[:, None], "next_pose": np.zeros((3, 1, 3))} if pose else {}
    np.savez(folder / "rollouts.npz", done=np.array([[False], [False], [True]]), route=np.zeros((3, 1), int), dt=0.05,
             first_pose=np.array([[0.4, 0.4, 0.0]]), boxes=BOXES, path=np.array([[(0.4, 0.4), (1.0, 0.5)]]), npts=np.array([2]),
             obstacle_xy=np.full((1, 3, 2), np.nan), obstacle_sizes=np.array([0.1, 0.15, 0.2]), **extra)
    np.savez(folder / "episodes.npz", code=[code], keys=np.array(["success", "collision", "oob", "timeout"]), stuck_row=[7],
             stuck_kind=[0], hit_kind=[hit], hit_kinds=np.array(["wall_shelf", "box", "mover", "robot"]))
    (folder / "eval.json").write_text(json.dumps({"collisions_graze_only": graze}))
    return str(folder)


def test_load_ends_on_the_last_pose_before_the_robot_is_moved(tmp_path):
    (ep,) = cv.load(write(tmp_path / "a", 0.051))
    assert ep["poses"].shape == (4, 3) and ep["poses"][0].tolist() == [0.4, 0.4, 0.0] and ep["poses"][-1][1] == 0.051
    assert ep["gap"] == pytest.approx(0.004) and ep["name"] == "벽" and ep["graze"] and ep["seconds"] == pytest.approx(0.15)
    assert cv.lines_of(ep)[0] == "스침"
    (hit,) = cv.load(write(tmp_path / "b", 0.060, graze=0))  # 접촉 센서로 끝난 것: 스침이라고 하지 않는다
    word, _, notes = cv.lines_of(hit)
    assert word == "부딪힘" and "닿아" in notes[1] and "5 mm" not in notes[1]


def test_each_episode_says_itself_whether_it_was_a_graze(tmp_path):
    folder = write(tmp_path / "a", 0.051, graze=1)
    e = dict(np.load(tmp_path / "a" / "episodes.npz"))
    np.savez(tmp_path / "a" / "episodes.npz", **e, graze=[False])  # 합계와 달라도 에피소드의 기록을 믿는다
    assert not cv.load(folder)[0]["graze"]


def test_old_records_that_mix_grazes_and_contacts_are_refused(tmp_path):
    folder = write(tmp_path / "a", 0.051, graze=2)  # 에피소드별 기록이 없고 합계로는 나눌 수 없다
    with pytest.raises(SystemExit):
        cv.load(folder)


def test_the_score_on_the_last_card_is_counted_from_the_shown_runs():
    ok, bad = {"code": "success"}, {"code": "collision"}
    assert cv.score([(bad, ok), (ok, ok), (bad, bad)]) == (1, 2)


@pytest.mark.parametrize("bad", [dict(last_y=0.060), dict(last_y=0.051, hit=1), dict(last_y=0.051, pose=False)])
def test_load_refuses_a_record_that_does_not_show_the_result(tmp_path, bad):
    with pytest.raises(SystemExit):
        cv.load(write(tmp_path / "a", **bad))


def test_totals_pair_the_same_poses(tmp_path):
    def one(name, rows, code):
        (tmp_path / name).mkdir()
        np.savez(tmp_path / name / "episodes.npz", stuck_row=rows, code=code, stuck_kind=[r % 3 for r in rows])
        return str(tmp_path / name)

    a, b, c = one("a", [3, 1, 2, 0], [0, 1, 1, 1]), one("b", [0, 1, 2, 3], [0, 0, 3, 1]), one("c", [1, 0, 2, 3], [1, 0, 0, 0])
    t = cv.totals(a, b, c)
    assert t["left"].tolist() == [1, 3, 0, 0] and t["right"].tolist() == [2, 1, 0, 1]
    assert (t["only_right"], t["only_left"], t["other"], t["pool"].tolist()) == (2, 1, 0.75, [0])
    with pytest.raises(SystemExit):
        cv.totals(a, one("d", [0, 1, 2, 4], [0, 0, 0, 0]))
