"""단계 3 도구 시험: 설정 · 만든 덮어쓰기 · 판정. PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test_short.py"""
import json
import math
import sys
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[4] / "tools" / "nav_bench")]
import judge as jd  # noqa: E402
import make_overrides as mo  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

CFG = mv.load(HERE / "cg_scenarios.yaml")
AISLE_X = (0.654, 1.574)


def test_three_scenes_three_arms_five_legs_and_a_90_s_limit():
    assert list(CFG["scenarios"]) == ["cg_once", "cg_cross", "cg_headon"]
    assert CFG["controllers"] == list(mo.ARMS.values())
    assert (CFG["repeats"], CFG["leg_timeout_s"], CFG["collision_m"], CFG["arrive_m"]) == (5, 90.0, 0.005, 0.10)


def test_every_person_is_the_readme_person_and_never_yields_or_shoves():
    for m in CFG["movers"].values():
        assert (m.shape, m.size, m.speed, m.yield_m, m.collide) == ("cylinder", (0.04, 0.25), 0.10, 0.0, False)


def test_every_person_path_stays_in_the_arena_and_off_the_shelves():
    statics = mt.arena_rects()[4:]
    for m in CFG["movers"].values():
        length = mv.path_length(m.path)
        for k in range(101):
            pose = mv.pose_at(m, length * k / 100)
            assert 0.04 < pose[0] < 1.94 and 0.04 < pose[1] < 0.94, m.name
            assert min(mv.poly_dist(mv.mover_shape(m, pose), r) for r in statics) > 0.0, m.name


@pytest.mark.parametrize("speed", [0.08, 0.10, 0.12])
def test_the_head_on_person_meets_the_robot_inside_the_middle_aisle(speed):
    m = CFG["movers"]["person_headon"]
    robot, walked, dt = m.start_x, 0.0, 0.01
    while mv.pose_at(m, walked)[0] - robot > 0.0:
        robot += speed * dt
        walked = mv.step(m, walked, dt, (robot, 0.55), mv.pose_at(m, walked))
    assert AISLE_X[0] < robot < AISLE_X[1]
    # 출발 자리는 목표 M_E에서 0.15 m 넘게 떨어져 목표 옆 비용 칸을 만들지 않는다
    assert math.dist(m.path[0], (CFG["goal"]["x"], CFG["goal"]["y"])) > 0.15


def test_the_overrides_file_is_the_generated_copy_and_only_the_plugin_changes():
    on_disk = yaml.safe_load((HERE / "cg_arms.yaml").read_text(encoding="utf-8"))
    assert on_disk == mo.render(False)
    body = on_disk["controller_server"]["ros__parameters"]
    off = body[mo.A3G]
    for mode in ("stop", "dodge"):
        wrapped = body[mo.ARMS[mode]]
        assert {k for k in set(wrapped) | set(off) if wrapped.get(k) != off.get(k)} == {
            "plugin", "closing_guard_inner_controller", "closing_guard_mode"}
        assert (wrapped["plugin"], wrapped["closing_guard_inner_controller"], wrapped["closing_guard_mode"]) == (
            mo.SHIM, off["plugin"], mode)
    assert body["progress_checker"] == {"plugin": mo.GUARD_PC,
                                        "closing_guard_inner_progress_checker": "nav2_controller::SimpleProgressChecker"}
    assert yaml.safe_load((HERE / "cg_off_only.yaml").read_text(encoding="utf-8")) == mo.render(True)


# ---- 판정 ----
def _rec(controller, repeat, truth, cmd, movers, guard=(), status="SUCCEEDED", scenario="cg_cross"):
    return {"scenario": scenario, "controller": controller, "repeat": repeat, "status": status,
            "t_start": 0.0, "t_end": truth[-1][0], "truth": truth, "cmd": cmd, "movers": movers,
            "movers_names": ["person_cross"], "guard": list(guard), "wall_t0": 0.0, "wall_t1": 1.0}


def _drive(stop_at=None, person_v=0.02):
    """로봇이 y 0.55로 동쪽으로 0.1 m/s, stop_at(s)부터 선다. 사람은 x 1.139에서 남쪽으로 지나간다."""
    truth, cmd, movers = [], [], []
    for k in range(0, 1201):
        t = k * 0.05
        moving = stop_at is None or t < stop_at
        x = 0.6 + 0.1 * (t if moving else stop_at)
        if t > 52:  # 끝에 목표로 옮겨 도착하게
            x = 1.645
        truth.append([t, x, 0.55, 0.0])
        cmd.append([t, 0.1 if moving else 0.0, 0.0])
        movers.append([t, [1.139, max(0.10, 0.80 - person_v * t), 0.0]])
    return truth, cmd, movers


def test_a_person_walking_into_a_stopped_robot_is_a_contact_but_not_a_forward_one():
    body, statics = mt.footprint(), mt.arena_rects()
    moving = jd.leg(_rec(mo.A3G, 0, *_drive(person_v=0.04)), CFG, body, statics, [])
    stopped = jd.leg(_rec(mo.ARMS["stop"], 0, *_drive(stop_at=4.8), guard=[[t * 0.1, "stop"] for t in range(48, 308)]),
                     CFG, body, statics, [])
    assert moving["person_hits"] >= 1 and moving["person_fwd_hits"] >= 1
    assert stopped["person_hits"] >= 1 and stopped["person_fwd_hits"] == 0
    assert stopped["stops"] == 1 and stopped["stop_s"] == pytest.approx(25.9 + jd.STALE_S, abs=0.1)
    assert moving["stops"] == 0 and moving["ok"] and stopped["ok"]


def test_a_guard_state_older_than_half_a_second_reads_idle():
    guard = [[1.0, "stop"], [1.4, "stop"], [3.0, "dodge"]]
    assert jd.guard_at(guard, 1.8) == "stop" and jd.guard_at(guard, 1.95) == "idle"
    assert jd.guard_at(guard, 3.2) == "dodge" and jd.guard_at(guard, 0.5) == "idle"
    assert jd.guard_episodes(guard, 0.0, 4.0, "stop")[0] == 1
    assert jd.guard_episodes(guard, 0.0, 4.0, "dodge")[0] == 1


def test_dodge_kinds_come_from_the_controller_log_inside_the_leg_wall_window():
    lines = ["[component_container_isolated-5] [INFO] [100.5] [pode1.controller_server]: CLOSING_DODGE kind=back m=0.20",
             "[component_container_isolated-5] [WARN] [101.0] [pode1.controller_server]: CLOSING_STOP",
             "[component_container_isolated-5] [INFO] [200.0] [pode1.controller_server]: CLOSING_DODGE kind=left m=0.1"]
    kinds, counts = jd.dodge_kinds(lines, 100.0, 150.0)
    assert dict(kinds) == {"back": 1} and dict(counts) == {"CLOSING_DODGE": 1, "CLOSING_STOP": 1}


def _row(arm, repeat, person=0, fwd=0, wall=0, ok=True, touch=0, reason="", scenario="cg_once"):
    return {"scenario": scenario, "arm": arm, "repeat": repeat, "person_hits": person, "person_fwd_hits": fwd,
            "wall_hits": wall, "ok": ok, "dodge_touch_samples": touch, "reason": reason, "time_s": 20.0,
            "stops": 0, "dodges": 0, "stop_s": 0.0, "dodge_s": 0.0, "dodge_kinds": {}}


def test_the_verdicts_follow_readme_2_3_and_flag_three_same_failures():
    cfg = {"scenarios": {"cg_once": []}}
    rows = [_row("off", r, person=1, fwd=1) for r in range(5)]
    rows += [_row("stop", r, person=1) for r in range(5)]
    rows += [_row("dodge", r, person=int(r == 0), ok=r > 2, reason="" if r > 2 else "TIMEOUT@(1.1, 0.6)")
             for r in range(5)]
    [scene], total = jd.verdicts(rows, cfg, 5)
    assert scene["verdict"] == {"a": True, "b": True, "c_scene": True, "d": False, "e": True}
    assert scene["early_stop"] == {"dodge": "TIMEOUT@(1.1, 0.6)"}
    assert total == {"person_contact_legs_all_scenes": {"off": 5, "stop": 5, "dodge": 1}, "c_sum": True}
    rows[5]["wall_hits"] = 1  # 멈춤 칸 진열대 닿음
    rows[10]["dodge_touch_samples"] = 3
    [scene], _ = jd.verdicts(rows, cfg, 5)
    assert not scene["verdict"]["a"] and not scene["verdict"]["e"]


def test_the_judge_reads_a_batch_folder(tmp_path, capsys):
    (tmp_path / "legs").mkdir()
    (tmp_path / "cg_cross").mkdir()
    rec = _rec(mo.A3G, 0, *_drive())
    (tmp_path / "legs" / "cg_cross_x_0.json").write_text(json.dumps(rec), encoding="utf-8")
    jd.main([str(tmp_path), "--json", str(tmp_path / "v.json")])
    out = json.loads((tmp_path / "v.json").read_text(encoding="utf-8"))
    assert out["legs"][0]["arm"] == "off" and out["pass"] is False
    assert "판 부족" in capsys.readouterr().out


def test_a_wrapped_leg_without_guard_messages_is_left_out_as_unmeasured(tmp_path, capsys):
    (tmp_path / "legs").mkdir()
    (tmp_path / "cg_cross").mkdir()
    rec = _rec(mo.ARMS["stop"], 0, *_drive())
    (tmp_path / "legs" / "cg_cross_stop_0.json").write_text(json.dumps(rec), encoding="utf-8")
    jd.main([str(tmp_path), "--json", str(tmp_path / "v.json")])
    out = json.loads((tmp_path / "v.json").read_text(encoding="utf-8"))
    assert out["legs"][0]["unmeasured"] == ["no closing_guard/state"]
    scene = next(s for s in out["scenes"] if s["scenario"] == "cg_cross")
    assert scene["legs"]["stop"] == 0 and scene["unmeasured"]


def test_guard_messages_count_only_inside_the_leg(tmp_path):
    """다시 시도한 판에 앞 시도의 늦은 글이 남아도, goal을 보낸 뒤 받은 글이 없으면 잴 수 없는 판이다."""
    (tmp_path / "legs").mkdir()
    (tmp_path / "cg_cross").mkdir()
    before = _rec(mo.ARMS["stop"], 0, *_drive())
    before["guard"] = [[before["t_start"] - 1.0, "idle"]]
    inside = _rec(mo.ARMS["stop"], 1, *_drive())
    inside["guard"] = [[inside["t_start"] + 0.2, "idle"]]
    for name, rec in (("cg_cross_stop_0.json", before), ("cg_cross_stop_1.json", inside)):
        (tmp_path / "legs" / name).write_text(json.dumps(rec), encoding="utf-8")
    jd.main([str(tmp_path), "--json", str(tmp_path / "v.json")])
    out = json.loads((tmp_path / "v.json").read_text(encoding="utf-8"))
    assert [leg["unmeasured"] for leg in out["legs"]] == [["no closing_guard/state"], []]
