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



LOG = "[INFO] [launch]: All log files can be found below /home/pjw/.ros/log/2026-12-13-18-50-16-181611-DESKTOP-X-{pid}\n"
BASE = {"z_hit": 0.5, "z_rand": 0.5, "max_beams": 60, "laser_max_range": 100.0, "update_min_d": 0.15,
        "update_min_a": 0.1}


def test_launch_pid_reads_the_log_folder_number():
    assert c.launch_pid("x\n" + LOG.format(pid=81428)) == 81428
    assert c.launch_pid("no log line") is None


def make_cell(root, tmp, cell, tries, amcl, plugin):
    import yaml
    scene = root / "sim" / cell / "s"
    scene.mkdir(parents=True)
    for n, pid in tries:
        (scene / f"launch_{n}.out").write_text(LOG.format(pid=pid))
        params = {"amcl": {"ros__parameters": amcl}, "planner_server": {"ros__parameters": {"GridBased": {"plugin": plugin}}}}
        (tmp / f"nav2_params_sim_pode1_{pid}.yaml").write_text(yaml.safe_dump(params))


def test_table_uses_the_last_try_and_flags_mismatches(tmp_path, capsys):
    import record_conditions as rc
    tmp = tmp_path / "tmp"; tmp.mkdir()
    legacy = dict(BASE, z_hit=0.95)
    # 칸 a: try 1(옛 값) 뒤 try 2(실물 값) - 벤치는 try 2를 썼으므로 맞음
    make_cell(tmp_path, tmp, "a__navfn", [(1, 101), (2, 102)], BASE, rc.PLUGIN["navfn"])
    (tmp / "nav2_params_sim_pode1_101.yaml").write_text((tmp / "nav2_params_sim_pode1_101.yaml").read_text().replace("0.5", "0.95", 1))
    make_cell(tmp_path, tmp, "b__smac2d", [(1, 201)], legacy, rc.PLUGIN["smac2d"])   # 옛 AMCL: 어긋남
    make_cell(tmp_path, tmp, "c__navfn", [(1, 301)], BASE, rc.PLUGIN["smac2d"])       # 계획기가 칸 이름과 다름
    copied = rc.copy_params(tmp_path, tmp)
    assert len(copied) == 4 and all((tmp_path / n).exists() for n in copied)
    real = urdf(True)
    assert rc.table(tmp_path, BASE, read_desc=lambda bag: real, tmp=tmp) == 1
    out = capsys.readouterr().out
    assert "조건이 어긋난 칸: b__smac2d, c__navfn" in out and "| a__navfn | 2 · 102 |" in out
    # /tmp가 사라져도 복사본으로 읽는다
    for f in tmp.iterdir():
        f.unlink()
    assert rc.table(tmp_path, BASE, read_desc=lambda bag: real, tmp=tmp) == 1
    # bag에 robot_description이 없으면 못 읽은 것으로만 적고 어긋남으로 치지 않는다
    rows = rc.cell_rows(tmp_path, BASE, read_desc=lambda bag: None, tmp=tmp)
    assert all("robot_description" in r["missing"] for r in rows)
    disc = urdf(False)
    assert rc.table(tmp_path, BASE, read_desc=lambda bag: disc, tmp=tmp) == 1
    assert "a__navfn" in capsys.readouterr().out.split("조건이 어긋난 칸:")[1]
