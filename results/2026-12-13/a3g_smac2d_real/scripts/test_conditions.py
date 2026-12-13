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
