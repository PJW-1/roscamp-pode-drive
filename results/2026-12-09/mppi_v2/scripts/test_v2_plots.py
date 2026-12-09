import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import v2_plots as vp  # noqa: E402

CAND = "FollowPathMPPI_X"


def leg(ctrl, rep, name, dur, wall=None, status="SUCCEEDED", cmd=None):
    wall = dur if wall is None else wall
    truth = [[100 + i * 0.1, 0.1 * i, 0.05 * i, 0.0] for i in range(5)]
    return {"controller": ctrl, "repeat": rep, "leg": name, "status": status,
            "t_start": 100.0, "t_end": 100.0 + dur, "wall_s": wall,
            "truth": truth, "cmd": cmd or [[100.0, 0.1, 0.0], [100.5, 0.1, 0.0]],
            "goal": {"x": 0.5, "y": 0.2, "yaw_deg": 90.0},
            "start_cfg": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}}


def make_cell(tmp_path, legs, name="C1"):
    cdir = tmp_path / name
    (cdir / "legs").mkdir(parents=True)
    scene = tmp_path / "scene.yaml"
    scene.write_text(
        "movers:\n"
        "  b: {shape: box, size: [0.1, 0.2, 0.3], path: [[0.3, 0.1]], speed: 0.0}\n"
        "  p: {shape: cylinder, size: [0.05, 0.2], path: [[0.2, 0.0], [0.4, 0.3]], speed: 0.2}\n"
        "scenarios:\n  s1: [b, p]\n")
    (cdir / "cell.txt").write_text(
        f"cell {name} domain 1 config {scene} scenario s1 controllers "
        f"FollowPathGoal {CAND} repeats 5\n")
    for i, d in enumerate(legs):
        (cdir / "legs" / f"{i}.json").write_text(json.dumps(d))
    return name


def both_legs(ctrl, rep, dur, **kw):
    return [leg(ctrl, rep, "a", dur, **kw), leg(ctrl, rep, "b", 5.0, **kw)]


def runs_of(legs):
    return vp.group_runs(legs)[CAND]


def test_median_and_worst():
    legs = []
    for rep, dur in [(0, 10), (1, 20), (2, 30), (3, 40)]:
        legs += both_legs(CAND, rep, dur)
    r = runs_of(legs)
    assert vp.pick_repeat(r, ["a", "b"], "median") == 1  # 짝수면 작은 쪽 가운데
    assert vp.pick_repeat(r, ["a", "b"], "worst") == 3


def test_median_tie_smaller_repeat():
    legs = both_legs(CAND, 5, 10) + both_legs(CAND, 2, 10) + both_legs(CAND, 7, 10)
    assert vp.pick_repeat(runs_of(legs), ["a", "b"], "median") == 2  # 가운데 시간이 같으면 작은 판 번호
    legs = both_legs(CAND, 9, 5) + both_legs(CAND, 4, 10) + both_legs(CAND, 3, 10) + both_legs(CAND, 1, 20)
    assert vp.pick_repeat(runs_of(legs), ["a", "b"], "median") == 3


def test_required_legs_from_scene(tmp_path):
    cfg = tmp_path / "s.yaml"
    cfg.write_text("legs:\n- name: a\n- name: b\nscenarios:\n  s: []\n", encoding="utf-8")
    assert vp.scene_legs(str(cfg), [{"leg": "a"}]) == ["a", "b"]
    # 장면 파일이 없으면 기록 합집합으로 대신하지 않고 멈춤
    import pytest
    with pytest.raises(FileNotFoundError):
        vp.scene_legs(str(tmp_path / "없음.yaml"), [{"leg": "a"}])
    # 장면에 legs가 없으면(한 구간 장면) 기록에 나온 이름
    cfg2 = tmp_path / "t.yaml"
    cfg2.write_text("scenarios:\n  s: []\n", encoding="utf-8")
    assert vp.scene_legs(str(cfg2), [{"leg": ""}]) == [""]
    # 모든 판에 b가 없으면 고를 판 없음
    assert vp.pick_repeat(runs_of([leg(CAND, 0, "a", 10)]), ["a", "b"], "median") is None


def test_arena_rects():
    rects = vp.arena_rects()
    assert len(rects) >= 4 and all(r[2] > r[0] and r[3] > r[1] for r in rects)


def test_low_rtf_excluded():
    legs = both_legs(CAND, 0, 10) + both_legs(CAND, 1, 50, wall=100.0)  # rtf 0.5
    legs += both_legs(CAND, 2, 30)
    r = runs_of(legs)
    assert vp.pick_repeat(r, ["a", "b"], "worst") == 2
    assert vp.pick_repeat(runs_of(both_legs(CAND, 0, 10, wall=100.0)), ["a", "b"], "median") is None


def test_one_direction_only_excluded():
    legs = [leg(CAND, 0, "a", 99)] + both_legs(CAND, 1, 10)
    assert vp.pick_repeat(runs_of(legs), ["a", "b"], "worst") == 1


def test_handovers():
    cmd = [[0, 0, 0], [1, 0, 0.5], [2, 0, 0.5], [3, 0.1, 0], [4, 0.1, 0],
           [5, 0, 0.01], [6, 0.1, 0], [7, 0, -0.3], [8, 0.2, 0]]
    assert vp.find_handovers(cmd) == [3, 8]


def test_obstacles(tmp_path):
    make_cell(tmp_path, both_legs(CAND, 0, 10))
    info = vp.parse_cell_txt(str(tmp_path / "C1" / "cell.txt"))
    assert info["controllers"] == ["FollowPathGoal", CAND]
    obs = vp.load_obstacles(info["config"], info["scenario"])
    assert [o["moving"] for o in obs] == [False, True]
    assert obs[0]["shape"] == "box"


def test_png_and_picks(tmp_path):
    legs = []
    for rep in range(3):
        legs += both_legs("FollowPathGoal", rep, 10 + rep)
    hand = [[100.0, 0.0, 0.5], [101.0, 0.1, 0.0]]
    legs += both_legs(CAND, 0, 10, cmd=hand)
    legs += [leg(CAND, 1, "a", 12)]  # 한 방향뿐
    make_cell(tmp_path, legs)
    # r1 칸: 판 번호 +200
    r1 = tmp_path / "C1_r1" / "legs"
    r1.mkdir(parents=True)
    for i, d in enumerate(both_legs(CAND, 0, 30)):
        (r1 / f"{i}.json").write_text(json.dumps(d))
    out = tmp_path / "out"
    out.mkdir()
    picks = vp.run_cell(str(tmp_path), "C1", str(out), ["median", "worst"])
    assert (out / "C1_median.png").stat().st_size > 1000
    assert (out / "C1_worst.png").stat().st_size > 1000
    data = json.loads((out / "C1_picks.json").read_text())
    assert data["median"]["FollowPathGoal"]["repeat"] == 1
    assert data["worst"]["FollowPathGoal"]["repeat"] == 2
    assert data["median"][CAND]["repeat"] == 0
    assert data["worst"][CAND]["repeat"] == 200
    assert picks == data


def test_no_pick_is_null(tmp_path):
    legs = both_legs("FollowPathGoal", 0, 10)
    make_cell(tmp_path, legs)
    out = tmp_path / "out"
    out.mkdir()
    vp.run_cell(str(tmp_path), "C1", str(out), ["median"])
    data = json.loads((out / "C1_picks.json").read_text())
    assert data["median"][CAND] is None
    assert (out / "C1_median.png").exists()


def test_limits_pad_shows_near_shelves():
    leg_ = {"truth": [[0, 0.5, 0.5, 0]], "goal": {"x": 0.5, "y": 0.5}, "start_cfg": {"x": 0.5, "y": 0.5}}
    (x0, x1), (y0, y1) = vp.trajectory_limits([[leg_]], [])
    assert x0 <= 0.5 - vp.PAD and x1 >= 0.5 + vp.PAD and vp.PAD >= 0.2
