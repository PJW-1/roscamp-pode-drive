import conditions as c

DISC = ('<link name="{n}"><collision><origin xyz="0 0 0" rpy="1.5708 0 0"/>'
        '<geometry><cylinder radius="0.028" length="0.0015"/></geometry></collision>{ring}</link>')
RING = ('<collision><origin xyz="0 {y} 0" rpy="1.5708 0 0"/>'
        '<geometry><cylinder radius="0.026" length="0.00795"/></geometry></collision>')
JOINT = '<joint name="j{n}" type="continuous"><child link="{n}"/><origin xyz="0 {y} 0"/></joint>'


def urdf(real: bool) -> str:
    parts = []
    for n, side in (("l_wheel", 1), ("r_wheel", -1)):
        ring = RING.format(y=side * (0.04805 + 0.00795 / 2 - 0.04805)) if real else ""
        parts.append(DISC.format(n=n, ring=ring) + JOINT.format(n=n, y=side * 0.04805))
    return "<robot name='p'>" + "".join(parts) + "</robot>"


def test_real_wheels_pass_and_disc_fails():
    ok, width, _ = c.wheel_verdict(c.wheel_collisions(urdf(True)))
    assert ok and abs(width - 0.112) < 1e-6
    ok, width, why = c.wheel_verdict(c.wheel_collisions(urdf(False)))
    assert not ok and abs(width - 0.0976) < 1e-6 and "two cylinders" in why


def test_a_cylinder_not_along_the_axle_fails():
    text = urdf(True).replace('<origin xyz="0 0 0" rpy="1.5708 0 0"/>', '<origin xyz="0 0 0" rpy="0 0 0"/>', 1)
    ok, _, why = c.wheel_verdict(c.wheel_collisions(text))
    assert not ok and "axle" in why


def test_a_joint_rotation_moves_the_collision_y():
    # 관절이 x축으로 180° 돌면 링크 안 y가 뒤집힌다: 고리 원점 y가 반대쪽이 되어 폭이 줄어든다
    text = urdf(True).replace('<origin xyz="0 0.04805 0"/>', '<origin xyz="0 0.04805 0" rpy="3.14159265 0 0"/>')
    ok, width, _ = c.wheel_verdict(c.wheel_collisions(text))
    assert not ok and width < 0.112 - 0.001


def test_missing_wheels_fail():
    assert c.wheel_verdict(c.wheel_collisions("<robot name='p'/>"))[0] is False


def test_amcl_legacy_values_fail_and_real_values_pass():
    base = {"z_hit": 0.5, "z_rand": 0.5, "max_beams": 60, "laser_max_range": 100.0,
            "update_min_d": 0.25, "update_min_a": 0.2, "alpha1": 0.2}
    ok, diff = c.amcl_verdict(dict(base, use_sim_time=True), base)
    assert ok and diff == {}
    legacy = dict(base, z_hit=0.95, laser_max_range=12.0)
    ok, diff = c.amcl_verdict(legacy, base)
    assert not ok and set(diff) == {"z_hit", "laser_max_range"}
    ok, diff = c.amcl_verdict(dict(base, alpha1=0.3), base)  # 옛 시뮬 키가 아닌 차이는 기록만
    assert ok and diff == {"alpha1": [0.3, 0.2]}
    ok, _ = c.amcl_verdict({k: v for k, v in base.items() if k != "z_rand"}, base)
    assert not ok


def test_params_of_dump_flattens_the_node_block():
    dump = {"/pode1/amcl": {"ros__parameters": {"z_hit": 0.5, "qos_overrides": {"a": {"b": 1}}}}}
    assert c.params_of_dump(dump) == {"z_hit": 0.5, "qos_overrides.a.b": 1}
    assert c.params_of_dump({"pode1/amcl": {"ros__parameters": {"x": 1}}}) == {"x": 1}


def test_current_attempt_picks_the_latest_start_and_sees_its_end(tmp_path):
    import record_conditions as rc
    a, b = tmp_path / "x__navfn", tmp_path / "y__smac2d"
    a.mkdir(); b.mkdir()
    (a / "runs.txt").write_text("x start 2026-12-13T20:00:00+09:00 avail 1MB\nx end 2026-12-13T20:05:00+09:00\n")
    (b / "runs.txt").write_text("y start 2026-12-13T20:06:00+09:00 avail 1MB\n")
    cell, start, _, ended = rc.current_attempt(tmp_path)
    assert (cell, start, ended) == ("y__smac2d", "2026-12-13T20:06:00+09:00", False)
    # 같은 이름으로 다시 만든 칸: 새 start 줄이 새 판이다
    (a / "runs.txt").write_text("x start 2026-12-13T20:10:00+09:00 avail 1MB\n")
    assert rc.current_attempt(tmp_path)[:2] == ("x__navfn", "2026-12-13T20:10:00+09:00")
    (a / "runs.txt").write_text("x start 2026-12-13T20:10:00+09:00 avail 1MB\nx end 2026-12-13T20:15:00+09:00\n")
    assert rc.current_attempt(tmp_path)[3] is True


def test_table_flags_a_mismatched_cell(tmp_path, capsys):
    import json
    import record_conditions as rc
    for cell, ok in (("s__navfn", True), ("s__smac2d", False), ("t__navfn", None)):
        (tmp_path / "sim" / cell).mkdir(parents=True)
        if ok is None:
            continue
        (tmp_path / "conditions").mkdir(exist_ok=True)
        rec = {"cell": cell, "attempt_start": "t", "planner_plugin": rc.want_plugin(cell), "wheel_ok": True,
               "wheel_width_m": 0.112, "amcl_ok": ok, "amcl_diff_from_real": {} if ok else {"z_hit": [0.95, 0.5]}}
        (tmp_path / "conditions" / f"{cell}.json").write_text(json.dumps(rec))
    assert rc.table(tmp_path) == 1
    out = capsys.readouterr().out
    assert "조건이 어긋난 칸: s__smac2d" in out and "| t__navfn |  | 기록 없음" in out
