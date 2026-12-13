"""보기 실행기 도구 시험: 덮어쓰기 생성 · 별칭 · 숫자 반영, 판마다 한 줄."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE))
import make_watch_override as mw  # noqa: E402
import watch_line as wl  # noqa: E402

TB = mw.TB
A3G = mw.A3G


def test_defaults_are_yesterdays_numbers():
    n = mw.numbers({})
    assert n == {"min_deg": 29.0, "max_deg": 75.0, "v_max": 0.12, "v_min": 0.03, "w": 1.0, "check_s": 1.0,
                 "shape": 1.0, "knee_deg": 0.0, "knee_v": 0.0}


def test_shape_goes_into_the_tb_block_as_float(tmp_path):
    out = tmp_path / "o.yaml"
    n = mw.numbers({"TB_MIN_DEG": "20", "TB_SHAPE": "2"})
    mw.write(n, out)
    assert mw.errors(out, n) == []
    tb = yaml.safe_load(out.read_text())["controller_server"]["ros__parameters"][mw.TB]
    assert tb["turn_band_shape"] == 2.0 and isinstance(tb["turn_band_shape"], float)


def test_env_numbers_go_into_the_tb_block_as_floats(tmp_path):
    env = {"TB_MIN_DEG": "35", "TB_MAX_DEG": "60", "TB_V_MAX": "0.10", "TB_V_MIN": "0.05", "TB_W": "0.8",
           "TB_CHECK_S": "0.7"}
    out = tmp_path / "w.yaml"
    n = mw.numbers(env)
    mw.write(n, out)
    tb = mw.tb_check.blocks(out)[TB]
    assert tb["turn_band_min_deg"] == 35.0 and isinstance(tb["turn_band_min_deg"], float)
    assert tb["turn_band_max_deg"] == 60.0 and isinstance(tb["turn_band_max_deg"], float)
    assert tb["turn_band_v_max"] == 0.10 and tb["turn_band_v_min"] == 0.05
    assert tb["turn_band_w"] == 0.8 and tb["turn_band_check_s"] == 0.7
    assert tb["angular_dist_threshold"] == pytest.approx(math.radians(60.0), abs=1e-6)
    assert mw.errors(out, n) == []


def test_default_file_keeps_yesterdays_values_and_passes(tmp_path):
    out = tmp_path / "w.yaml"
    n = mw.numbers({})
    mw.write(n, out)
    tb = mw.tb_check.blocks(out)[TB]
    base = mw.tb_check.blocks(mw.BASE)[TB]
    assert tb["angular_dist_threshold"] == pytest.approx(base["angular_dist_threshold"], abs=1e-3)
    assert mw.tb_check.blocks(out)[A3G] == mw.tb_check.blocks(mw.BASE)[A3G]
    assert mw.errors(out, n) == []


def test_written_file_has_no_yaml_alias(tmp_path):
    out = tmp_path / "w.yaml"
    mw.write(mw.numbers({}), out)
    assert mw.tb_check.alias_errors(out) == []
    assert "&id" not in out.read_text(encoding="utf-8") and "*id" not in out.read_text(encoding="utf-8")


def test_alias_in_a_file_is_refused(tmp_path):
    out = tmp_path / "w.yaml"
    mw.write(mw.numbers({}), out)
    data = yaml.safe_load(out.read_text(encoding="utf-8"))
    p = data["controller_server"]["ros__parameters"]
    p[TB]["critics"] = p[A3G]["critics"]  # 같은 객체: dump가 별칭을 만든다
    out.write_text(yaml.dump(data), encoding="utf-8")
    assert any("alias" in e for e in mw.errors(out, mw.numbers({})))


@pytest.mark.parametrize("env", [
    {"TB_MIN_DEG": "80"},              # min > max
    {"TB_MAX_DEG": "190"},
    {"TB_V_MIN": "0.2"},               # v_min > v_max
    {"TB_W": "0"},
    {"TB_CHECK_S": "6"},
    {"TB_V_MAX": "abc"},
    {"TB_SHAPE": "0.99"},              # 곡선 지수는 1 ~ 5(플러그인 검사와 같음)
    {"TB_SHAPE": "5.01"},
    {"TB_SHAPE": "nan"},
    {"TB_MIN_DEG": "20", "TB_KNEE_DEG": "20", "TB_KNEE_V": "0.06"},   # knee = min
    {"TB_MIN_DEG": "20", "TB_KNEE_DEG": "75", "TB_KNEE_V": "0.06"},   # knee = max
    {"TB_KNEE_DEG": "-5", "TB_KNEE_V": "0.06"},
    {"TB_MIN_DEG": "20", "TB_KNEE_DEG": "30", "TB_KNEE_V": "0.13"},   # knee_v > v_max
    {"TB_MIN_DEG": "20", "TB_KNEE_DEG": "30", "TB_KNEE_V": "0.02"},   # knee_v < v_min
    {"TB_MIN_DEG": "20", "TB_KNEE_DEG": "30"},                        # knee_v 없음(0 < v_min)
    {"TB_MIN_DEG": "20", "TB_V_MIN": "0", "TB_KNEE_DEG": "30"},       # knee_v 없음(v_min 0이어도, 플러그인처럼 꼭 준다)
    {"TB_MIN_DEG": "20", "TB_KNEE_DEG": "30", "TB_KNEE_V": "0.06", "TB_SHAPE": "2"},  # knee는 shape 1만
])
def test_bad_numbers_are_refused(env):
    with pytest.raises(ValueError):
        mw.numbers(env)


def test_unknown_tb_env_name_is_refused():
    with pytest.raises(ValueError):
        mw.numbers({"TB_VMIN": "0.05"})


def test_a_stray_change_outside_the_numbers_is_reported(tmp_path):
    out = tmp_path / "w.yaml"
    n = mw.numbers({})
    mw.write(n, out)
    data = yaml.safe_load(out.read_text(encoding="utf-8"))
    data["controller_server"]["ros__parameters"][TB]["vx_max"] = 0.2
    out.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    assert any("vx_max" in e for e in mw.errors(out, n))


def test_numbers_not_matching_the_request_are_reported(tmp_path):
    out = tmp_path / "w.yaml"
    mw.write(mw.numbers({}), out)
    assert any("turn_band_v_min" in e for e in mw.errors(out, mw.numbers({"TB_V_MIN": "0.05"})))


# ---- 판마다 한 줄 ----

def _rec(stop_at=(3.0, 3.8), ctl=TB, period=0.05):
    """가짜 구간: 동쪽으로 0.1 m/s, stop_at 구간에 멈춤 명령, 계산은 20 Hz."""
    t0, t1 = 0.0, 6.0
    cmd, truth, compute = [], [], []
    x = 0.49
    for k in range(int(round((t1 - t0) / period)) + 1):
        t = round(t0 + k * period, 6)  # 더해 가면 0.1 단위 오차로 멈춤 시작이 한 칸 밀린다
        stopped = stop_at[0] <= t < stop_at[1]
        v = 0.0 if stopped else 0.1
        cmd.append([t, v, 0.0])
        truth.append([t, x, 0.58, 0.0])
        compute.append([t, ctl, 5.0])
        x += v * period
    return {"controller": ctl, "repeat": 0, "t_start": t0, "t_end": t1, "cmd": cmd, "truth": truth,
            "compute": compute, "kept": [[0.0]], "goal": {"x": 1.645, "y": 0.55, "yaw_deg": 0},
            "status": "SUCCEEDED", "wall_s": 6.0}


def test_stop_times_match_the_judge_count():
    rec = _rec()
    times = wl.stop_times(rec, 0.3, 0.10)
    assert [round(s, 2) for s, _ in times] == [3.0]
    assert round(times[0][1], 2) == 0.8
    assert len(times) == wl.tb_judge.long_stops(rec, 0.3, 0.10)


def test_short_stop_is_not_counted():
    rec = _rec(stop_at=(3.0, 3.4))
    assert wl.stop_times(rec, 0.3, 0.10) == []


def test_control_hz_from_compute_stamps():
    assert wl.control_hz(_rec()) == pytest.approx(20.0, rel=1e-3)
    assert wl.control_hz(_rec(period=0.1)) == pytest.approx(10.0, rel=1e-3)


def test_line_has_every_field():
    rec = _rec()
    m = {"time_s": 6.0, "body_min_m": 0.0123, "collisions": 0, "ok": True}
    s = wl.format_line(rec, m, turns=2, stops=wl.stop_times(rec, 0.3, 0.10), rtf=0.98, hz=20.0)
    for part in ("TB", "판 0", "제자리 회전 2", "0.5 s 멈춤 1 (3.0 s 0.80 s)", "몸 최소 0.012 m", "구간 6.0 s",
                 "실시간 비 0.98", "제어 20.0 Hz", "성공"):
        assert part in s, (part, s)


# ---- 실행기 ----

def _sh(*args, root, env_extra=None):
    import os
    import subprocess
    env = {**os.environ, "WATCH_ROOT": str(root), **(env_extra or {})}
    return subprocess.run(["bash", str(HERE / "watch_tb.sh"), *args], env=env, capture_output=True, text=True,
                          timeout=60)


def test_runner_refuses_without_holding_slot_1(tmp_path):
    r = _sh("tb", root=tmp_path)
    assert r.returncode == 1 and "not held" in r.stdout


def test_runner_usage_on_unknown_word(tmp_path):
    r = _sh("rpp", root=tmp_path)
    assert r.returncode == 2 and "watch_tb.sh hold" in r.stdout


def test_release_without_holder_is_harmless(tmp_path):
    r = _sh("release", root=tmp_path)
    assert r.returncode == 0 and "no holder" in r.stdout


def test_default_threshold_is_the_base_value_exactly(tmp_path):
    out = tmp_path / "w.yaml"
    mw.write(mw.numbers({}), out)
    base = mw.tb_check.blocks(mw.BASE)[TB]["angular_dist_threshold"]
    assert mw.tb_check.blocks(out)[TB]["angular_dist_threshold"] == base  # 1.309, 다시 셈한 1.308997이 아님


def test_follow_waits_for_a_fresh_last_leg(tmp_path, monkeypatch):
    """END가 있어도 1 s 안에 쓰인 마지막 기록을 건너뛰고 끝내지 않는다."""
    import json as _json
    legs = tmp_path / "legs"
    legs.mkdir()
    (tmp_path / "END").touch()
    (legs / "a.json").write_text(_json.dumps(_rec()), encoding="utf-8")  # 방금 씀
    monkeypatch.setattr(wl, "leg_line", lambda rec, scene: "줄")
    monkeypatch.setattr(wl.time, "sleep", lambda s: None)
    out = tmp_path / "lines.txt"
    wl.main(["--legs", str(legs), "--scene", "x", "--follow", "--until", str(tmp_path / "END"), "--out", str(out)])
    assert out.read_text(encoding="utf-8").splitlines() == ["줄"]


def test_follow_retries_a_leg_that_fails_to_parse_once(tmp_path, monkeypatch):
    import json as _json
    import os
    legs = tmp_path / "legs"
    legs.mkdir()
    f = legs / "a.json"
    f.write_text("{", encoding="utf-8")  # 아직 다 안 쓴 파일
    old = f.stat().st_mtime - 5
    os.utime(f, (old, old))
    (tmp_path / "END").touch()
    calls = {"n": 0}

    def fake_sleep(s):
        calls["n"] += 1
        if calls["n"] == 1:
            f.write_text(_json.dumps(_rec()), encoding="utf-8")
            os.utime(f, (old, old))

    monkeypatch.setattr(wl, "leg_line", lambda rec, scene: "줄")
    monkeypatch.setattr(wl.time, "sleep", fake_sleep)
    out = tmp_path / "lines.txt"
    wl.main(["--legs", str(legs), "--scene", "x", "--follow", "--until", str(tmp_path / "END"), "--out", str(out)])
    assert out.read_text(encoding="utf-8").splitlines() == ["줄"]


def test_no_lock_bypass_variable_is_left():
    assert "WATCH_NO_LOCK" not in (HERE / "watch_tb.sh").read_text(encoding="utf-8")


def test_runner_runs_setup_check_before_launch():
    s = (HERE / "watch_tb.sh").read_text(encoding="utf-8")
    assert s.index('mppi_a3h/scripts/check_setup.py" --install') < s.index('nav_bench/tune_cell.sh" "$cell"')


def _flock_holder(path):
    """path를 flock으로 쥔 채 기다리는 자식 프로세스(판이 도는 것처럼)."""
    import subprocess
    import time as _t
    p = subprocess.Popen(["bash", "-c", f'exec {{f}}>>"{path}"; flock -n $f && echo ok; exec sleep 60'],
                         stdout=subprocess.PIPE, text=True)
    assert p.stdout.readline().strip() == "ok"
    _t.sleep(0.1)
    return p


def test_release_refuses_while_a_watch_run_holds_run_lock(tmp_path):
    p = _flock_holder(tmp_path / "run.lock")
    try:
        r = _sh("release", root=tmp_path)
        assert r.returncode == 1 and "release after it ends" in r.stdout
        r = _sh("tb", root=tmp_path)  # 두 번째 판도 거절
        assert r.returncode == 1 and "one at a time" in r.stdout
    finally:
        p.kill()
        p.wait()
    r = _sh("release", root=tmp_path)
    assert r.returncode == 0 and "no holder" in r.stdout


def test_a_sleeper_that_only_opened_slot_1_is_not_a_holder(tmp_path):
    """명령행이 맞고 칸 1 파일을 열었어도 잠금의 주인이 아니면 holder가 아니다."""
    import os
    import subprocess
    slot = os.path.expanduser("~/ros2camp/.heavy_run.lock")
    if not os.path.exists(slot):
        pytest.skip("no slot 1 file")
    p = subprocess.Popen(["bash", "-c", f'exec 9>>"{slot}"; exec -a watch_tb_hold sleep infinity'])
    try:
        import time as _t
        _t.sleep(0.3)
        (tmp_path / "hold.pid").write_text(str(p.pid), encoding="utf-8")
        r = _sh("release", root=tmp_path)
        assert r.returncode == 0 and "no holder" in r.stdout
        assert p.poll() is None  # 죽이지 않았다
    finally:
        p.kill()
        p.wait()


def test_threshold_follows_a_max_near_the_default(tmp_path):
    out = tmp_path / "w.yaml"
    n = mw.numbers({"TB_MAX_DEG": "75.01"})
    mw.write(n, out)
    assert mw.tb_check.blocks(out)[TB]["angular_dist_threshold"] == round(math.radians(75.01), 6)
    assert mw.errors(out, n) == []


def test_follow_ends_on_an_empty_leg_file(tmp_path, monkeypatch):
    import os
    legs = tmp_path / "legs"
    legs.mkdir()
    f = legs / "a.json"
    f.touch()
    old = f.stat().st_mtime - 5
    os.utime(f, (old, old))
    (tmp_path / "END").touch()
    monkeypatch.setattr(wl.time, "sleep", lambda s: None)
    out = tmp_path / "lines.txt"
    assert wl.main(["--legs", str(legs), "--scene", "x", "--follow", "--until", str(tmp_path / "END"),
                    "--out", str(out)]) == 0
    assert "읽기 실패" in out.read_text(encoding="utf-8")


def test_follow_ends_when_the_parent_is_gone(tmp_path, monkeypatch):
    import subprocess
    p = subprocess.Popen(["true"])
    p.wait()
    legs = tmp_path / "legs"
    legs.mkdir()
    monkeypatch.setattr(wl.time, "sleep", lambda s: (_ for _ in ()).throw(AssertionError("should not wait")))
    assert wl.main(["--legs", str(legs), "--scene", "x", "--follow", "--until", str(tmp_path / "END"),
                    "--parent", str(p.pid)]) == 0


def test_hold_pid_of_another_process_is_not_a_holder(tmp_path):
    import os
    (tmp_path / "hold.pid").write_text(str(os.getpid()), encoding="utf-8")  # pytest: watch_tb_hold가 아님
    r = _sh("release", root=tmp_path)
    assert r.returncode == 0 and "no holder" in r.stdout
    r = _sh("tb", root=tmp_path)
    assert r.returncode == 1 and "not held" in r.stdout


# ---- 12-13 14:2x 지시: pre 장면, 짧은 기록, 더한 줄 ----

def test_scene_env_name_is_not_refused():
    assert mw.numbers({"TB_SCENE": "drop"})["min_deg"] == 29.0


def test_pre_scene_is_drop_with_a_standing_cart():
    pre = wl.mv.load(HERE / "scenes" / "tb_pre.yaml")
    drop = wl.mv.load(REPO_ROOT / "results" / "2026-12-12" / "turn_band" / "scenes" / "tb_drop.yaml")
    cart = pre["movers"]["tb_cart"]
    assert cart.speed == 0.0 and cart.path == ((0.90, 0.645),) and cart.size == drop["movers"]["tb_cart"].size
    assert wl.mv.pose_at(cart, 0.0)[:2] == (0.90, 0.645)
    assert drop["movers"]["tb_cart"].path[-1][:2] == (0.9001, 0.645) or drop["movers"]["tb_cart"].path[1] == (0.90, 0.645)
    same = {k: v for k, v in pre.items() if k not in ("movers", "scenarios", "cart_seen_wait_s")}
    assert same == {k: v for k, v in drop.items() if k not in ("movers", "scenarios")}
    assert pre["scenarios"] == {"tb_pre": ["tb_cart"]} and pre["cart_seen_wait_s"] == 10.0


def test_runner_scene_choice_and_bag_topics():
    s = (HERE / "watch_tb.sh").read_text(encoding="utf-8")
    assert 'TB_SCENE=${TB_SCENE:-pre}' in s
    for topic in ("plan", "plan_kept", "amcl_pose", "sim/truth", "cmd_vel", "tf"):
        assert topic in s.split("BENCH_BAG_REGEX=")[1].split()[0], topic


def _kept_rec():
    rec = _rec()
    # 로봇은 3.0 ~ 3.8 s에 x 0.79에 서 있다. 동쪽 길 → 3.0 s에 서쪽(뒤)으로 도는 길(뒤집힘) → 4.0 s에 조금 꺾인 서쪽 길(아님)
    east = [[0.79 + 0.05 * i, 0.58] for i in range(10)]
    west = [[0.79 - 0.05 * i, 0.58] for i in range(10)]
    west_bent = [[0.79 - 0.05 * i, 0.58 + 0.02 * i] for i in range(10)]
    rec["kept"] = [[0.5, east], [3.0, west], [4.0, west_bent]]
    return rec


def test_flip_counts_a_new_path_that_jumps_over_60_degrees():
    import watch_detail as wd
    rec = _kept_rec()
    fl = wd.flips(rec, rec["truth"])
    assert len(fl) == 1 and round(fl[0][0], 1) == 3.0 and abs(fl[0][2]) > 170


def test_amcl_error_max_uses_truth_at_the_same_time():
    import watch_detail as wd
    rec = _rec()
    amcl = [[1.0, math.radians(10.0)], [2.0, math.radians(-25.0)], [9.0, math.radians(90.0)]]  # 9 s는 구간 밖
    err, n = wd.amcl_err_max(rec, amcl)
    assert n == 2 and round(err) == -25


def test_who_stopped_names():
    import watch_detail as wd
    base = {"source": "대부분 RotationShim", "stop_labels": {"rot": 12}, "stop_w_first_last": [-0.2, 0.27]}
    assert wd.who_stopped(base) == "RotationShim 방향 뒤집기"
    assert wd.who_stopped({**base, "stop_w_first_last": [0.2, 0.27]}) == "RotationShim"
    assert wd.who_stopped({"source": "MPPI", "stop_labels": {"mppi": 12}, "stop_w_first_last": [0.1, 0.1]}) == "MPPI"
    assert wd.who_stopped({"source": "섞임", "stop_labels": {"other": 8, "rot": 4}, "stop_w_first_last": [0.1, 0.1]}) == "TB"


def test_who_stopped_without_tb_has_no_tb_turn():
    import watch_detail as wd
    row = {"source": "RotationShim 또는 TB 제자리 회전", "stop_labels": {"rot": 12}, "stop_w_first_last": [0.2, 0.25]}
    assert wd.who_stopped(row, tb=False) == "RotationShim"
    assert wd.who_stopped(row, tb=True) == "RotationShim 또는 TB 제자리 회전"


def test_flip_does_not_count_a_straight_path_the_robot_has_moved_along():
    """Codex 지적: 앞 길의 처음부터 재면 이미 지나간 점을 뒤로 본다. 같은 직선을 다시 받으면 뒤집힘이 아니다."""
    import watch_detail as wd
    rec = _rec()
    line = [[0.49 + 0.05 * i, 0.58] for i in range(30)]
    later = [[0.85 + 0.05 * i, 0.58] for i in range(20)]
    rec["kept"] = [[0.1, line], [4.5, later]]  # 4.5 s에 로봇은 x 약 0.86: 앞 길의 0.15 m 점(0.64)은 이미 지남
    assert wd.flips(rec, rec["truth"]) == []


def test_flip_count_is_unknown_without_poses():
    import watch_detail as wd
    assert wd.flips(_kept_rec(), []) is None


def test_band_comes_from_the_controller_block(tmp_path):
    import watch_detail as wd
    out = tmp_path / "w.yaml"
    mw.write(mw.numbers({"TB_MIN_DEG": "20"}), out)
    assert wd.band_for({"controller": TB}, out) == (20.0, pytest.approx(75.0, abs=0.01))
    assert wd.band_for({"controller": A3G}, out) == (0.0, pytest.approx(28.648, abs=0.01))


# ---- 곡선 지수 확인(Codex 검토 12-13 14:5x) ----

def test_shape_of_reads_the_exact_value(tmp_path):
    out = tmp_path / "o.yaml"
    mw.write(mw.numbers({"TB_SHAPE": "1.000004"}), out)
    assert mw.shape_of(out) == 1.000004  # 출력 줄(:g)은 1로 반올림하므로 그것으로 판단하지 않는다
    import subprocess
    r = subprocess.run([sys.executable, str(HERE / "make_watch_override.py"), "--shape-of", str(out)],
                       capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout.split() == ["1.000004", "1.00"], r


def test_shape_of_a_default_file_is_one(tmp_path):
    out = tmp_path / "o.yaml"
    mw.write(mw.numbers({}), out)
    assert mw.shape_of(out) == 1.0


def test_runner_checks_the_exact_shape_and_the_last_launch_log():
    s = (HERE / "watch_tb.sh").read_text(encoding="utf-8")
    assert '--shape-of "$RUN/watch_override.yaml"' in s
    assert 'launch_*.out' in s and 'launch_1.out' not in s
    i = s.index("plugin shape check failed")
    assert "rc=1" in s[i:i + 120]  # 맞지 않으면 칸의 끝 코드를 실패로


def test_build_script_refuses_to_build_into_yesterdays_install(tmp_path):
    import os
    import subprocess
    src = tmp_path / "turnband"
    src.mkdir()
    env = {**os.environ, "SHAPE_SRC": str(src), "TB_BUILD": str(tmp_path / "x" / ".." / "turnband")}
    r = subprocess.run(["bash", str(HERE / "build_tbshape.sh")], env=env, capture_output=True, text=True, timeout=30)
    assert r.returncode == 2 and "refuse" in r.stdout + r.stderr, r
    assert sorted(p.name for p in tmp_path.iterdir()) == ["turnband"]


def test_build_script_does_not_reuse_old_test_results():
    s = (HERE / "build_tbshape.sh").read_text(encoding="utf-8")
    assert 'rm -rf "$2/build/pode_turn_band/test_results"' in s
    assert "|| true" not in s


def test_runner_reads_the_exit_with_the_main_call():
    lines = [x for x in (HERE / "watch_tb.sh").read_text(encoding="utf-8").splitlines() if x and not x.startswith("#")]
    assert lines[-1] == 'main "$@"; exit $?'  # 도는 중에 파일을 고쳐도 끝난 뒤 엉뚱한 줄을 읽지 않게


# ---- 실물 AMCL 값 판(사용자 12-13 15:00) ----

REAL6 = {"z_hit": 0.5, "z_rand": 0.5, "max_beams": 60, "laser_max_range": 100.0, "update_min_d": 0.15,
         "update_min_a": 0.1}


def test_amcl_keys_are_the_sim_overrides_and_real_values_come_from_nav2_params():
    assert mw.sim_amcl() == {"z_hit": 0.95, "z_rand": 0.05, "max_beams": 120, "laser_max_range": 12.0,
                             "update_min_d": 0.05, "update_min_a": 0.05}
    real = mw.real_amcl()
    assert real == REAL6 and isinstance(real["max_beams"], int)


def test_amcl_real_writes_the_real_block_and_passes(tmp_path):
    out = tmp_path / "o.yaml"
    n = mw.numbers({})
    mw.write(n, out, amcl="real")
    data = yaml.safe_load(out.read_text())
    assert data["amcl"] == {"ros__parameters": REAL6}
    assert mw.errors(out, n, amcl="real") == []


def test_amcl_sim_writes_no_block(tmp_path):
    out = tmp_path / "o.yaml"
    n = mw.numbers({})
    mw.write(n, out, amcl="sim")
    assert "amcl" not in yaml.safe_load(out.read_text())
    assert mw.errors(out, n, amcl="sim") == []
    assert any("amcl" in e for e in mw.errors(out, n, amcl="real"))


def test_amcl_block_changes_are_reported(tmp_path):
    out = tmp_path / "o.yaml"
    n = mw.numbers({})
    mw.write(n, out, amcl="real")
    out.write_text(out.read_text().replace("z_rand: 0.5", "z_rand: 0.4"))
    assert any("amcl" in e for e in mw.errors(out, n, amcl="real"))
    assert any("amcl" in e for e in mw.errors(out, n, amcl="sim"))


def test_runner_default_amcl_is_real():
    assert "export TB_AMCL=${TB_AMCL:-real}" in (HERE / "watch_tb.sh").read_text(encoding="utf-8")


def test_amcl_mode_must_be_sim_or_real():
    assert mw.amcl_mode({}) == "real" and mw.amcl_mode({"TB_AMCL": "sim"}) == "sim"  # 사용자 12-13 15:20: real이 기본
    with pytest.raises(ValueError):
        mw.amcl_mode({"TB_AMCL": "Real"})
    mw.numbers({"TB_AMCL": "real"})  # 숫자가 아닌 TB_ 이름으로 받아 준다


def test_merged_launch_params_carry_the_real_amcl(tmp_path):
    for d in ("sim/fleet_gz_sim", "pc/fleet_core"):  # 이 worktree의 소스로(설치본 아님)
        sys.path.insert(0, str(mw.REPO / d))
    from fleet_gz_sim import launch_parts as lp
    out = tmp_path / "o.yaml"
    mw.write(mw.numbers({}), out, amcl="real")
    avoid = mw.REPO / "pode" / lp.AVOIDANCE_PACKAGE / lp.AVOIDANCE_FILE
    merged = lp.sim_nav_params(mw.REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml",
                               tmp_path / "m.yaml", overrides=yaml.safe_load(out.read_text()), avoidance=avoid)
    amcl = yaml.safe_load(Path(merged).read_text())["amcl"]["ros__parameters"]
    assert {k: amcl[k] for k in REAL6} == REAL6
    sim = lp.sim_nav_params(mw.REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml",
                            tmp_path / "s.yaml", avoidance=avoid)
    assert {k: yaml.safe_load(Path(sim).read_text())["amcl"]["ros__parameters"][k] for k in REAL6} == mw.sim_amcl()


def _param_file(tmp_path, *sets, extra=""):
    """판 중 읽기 파일: 여섯 키를 다 읽은 묶음마다 'set <시각> 키=값 ...' 한 줄(Codex 12-13 15:0x 뒤 형식)."""
    p = tmp_path / "amcl_params.txt"
    p.write_text("".join("set 15:00:00 " + " ".join(f"{k}={v}" for k, v in vals.items()) + "\n" for vals in sets)
                 + extra)
    return p


def test_amcl_param_check(tmp_path):
    assert mw.amcl_check(_param_file(tmp_path, REAL6), "real")[0]
    assert mw.amcl_check(_param_file(tmp_path, REAL6, REAL6), "real")[0]
    assert not mw.amcl_check(_param_file(tmp_path, {**REAL6, "z_rand": 0.05}), "real")[0]
    assert not mw.amcl_check(_param_file(tmp_path, {k: v for k, v in REAL6.items() if k != "z_hit"}), "real")[0]
    assert mw.amcl_check(_param_file(tmp_path, mw.sim_amcl()), "sim")[0]
    assert not mw.amcl_check(_param_file(tmp_path), "real")[0]  # 다 읽은 묶음이 없으면 실패


def test_amcl_param_check_fails_when_any_set_differs(tmp_path):
    # launch를 다시 띄워 새 노드가 다른 값을 가지면, 앞 묶음이 맞아도 실패(Codex 지적 1)
    assert not mw.amcl_check(_param_file(tmp_path, REAL6, mw.sim_amcl()), "real")[0]


def test_amcl_param_check_after_a_relaunch_needs_a_set_from_the_new_launch(tmp_path):
    # launch를 다시 띄우면 앞 launch 로그가 끝난 시각(after) 뒤에 읽은 묶음이 있어야 한다(Codex 2회차 지적 1)
    p = tmp_path / "amcl_params.txt"
    line = "set {} " + " ".join(f"{k}={v}" for k, v in REAL6.items()) + "\n"
    p.write_text(line.format("15:09:22") + line.format("15:11:05"))
    assert mw.amcl_check(p, "real")[0]
    assert not mw.amcl_check(p, "real", after="15:11:50")[0]
    p.write_text(line.format("15:09:22") + line.format("15:12:15"))
    assert mw.amcl_check(p, "real", after="15:11:50")[0]


def test_installed_amcl_block_compare_is_strict_about_types_and_keys(tmp_path):
    text = mw.NAV2.read_text(encoding="utf-8")
    p = tmp_path / "n.yaml"
    p.write_text(text.replace("do_beamskip: false", "do_beamskip: 0"), encoding="utf-8")
    assert mw.amcl_base_errors(p)  # False == 0이지만 자료형이 다르다
    p.write_text(text.replace("    lambda_short: 0.1\n", "    lambda_short: null\n"), encoding="utf-8")
    assert mw.amcl_base_errors(p)
    p.write_text(text.replace("    lambda_short: 0.1\n", ""), encoding="utf-8")
    assert mw.amcl_base_errors(p)


def test_runner_passes_the_relaunch_time_to_the_amcl_check():
    s = (HERE / "watch_tb.sh").read_text(encoding="utf-8")
    assert 'date -r "$prev" +%T' in s and '--after "$after"' in s
    assert "\n    set -- " not in s  # $1(tb · a3g)을 덮지 않는다


def test_amcl_param_check_refuses_nan(tmp_path):
    assert not mw.amcl_check(_param_file(tmp_path, {**REAL6, "z_hit": "nan"}), "real")[0]
    assert not mw.amcl_check(_param_file(tmp_path, {**REAL6, "z_hit": "inf"}), "real")[0]


def test_installed_amcl_block_must_equal_the_repo_one(tmp_path):
    good = tmp_path / "nav2_params.yaml"
    good.write_text(mw.NAV2.read_text(encoding="utf-8"), encoding="utf-8")
    assert mw.amcl_base_errors(good) == []
    bad = tmp_path / "bad.yaml"
    bad.write_text(mw.NAV2.read_text(encoding="utf-8").replace("sigma_hit: 0.05", "sigma_hit: 0.2"), encoding="utf-8")
    assert mw.amcl_base_errors(bad)


def test_amcl_error_is_printed_with_one_decimal():
    import watch_detail as wd
    assert wd.fmt_err(5.4) == "+5.4" and wd.fmt_err(-20.04) == "-20.0" and wd.fmt_err(None) == "?"


def test_runner_reads_amcl_params_during_the_run():
    s = (HERE / "watch_tb.sh").read_text(encoding="utf-8")
    assert "ros2 param get --no-daemon --spin-time 3 /pode1/amcl" in s
    assert "while :; do" in s and 'echo "set ' in s  # 칸이 끝날 때까지 되풀이해 읽고, 다 읽은 묶음만 남긴다
    assert "--amcl-base-errors" in s
    assert '--amcl-check "$RUN/amcl_params.txt" "$TB_AMCL"' in s
    i = s.index("say \"amcl param check failed")
    assert "rc=1" in s[i:i + 80]


# ---- 꺾인 직선(사용자 12-13 15:20) ----

def test_knee_goes_into_the_tb_block_as_floats(tmp_path):
    out = tmp_path / "o.yaml"
    n = mw.numbers({"TB_MIN_DEG": "20", "TB_KNEE_DEG": "30", "TB_KNEE_V": "0.06"})
    mw.write(n, out)
    assert mw.errors(out, n) == []
    tb = yaml.safe_load(out.read_text())["controller_server"]["ros__parameters"][mw.TB]
    assert (tb["turn_band_knee_deg"], tb["turn_band_knee_v"]) == (30.0, 0.06)
    assert all(isinstance(tb[k], float) for k in ("turn_band_knee_deg", "turn_band_knee_v"))
    import subprocess
    r = subprocess.run([sys.executable, str(HERE / "make_watch_override.py"), "--knee-of", str(out)],
                       capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout.strip() == "30.0", r


def _cfg(knee: str) -> str:
    return ("turn band for pode_timing_shim::TimingShim on (20.0~75.0 deg, v 0.120~0.030 m/s, shape p 1.00, "
            f"{knee}, w 1.00 rad/s, check 1.00 s)")


@pytest.mark.parametrize("deg, v, good", [
    (30.0, 0.06, "knee 30.000 deg v 0.0600"),
    (74.95, 0.06, "knee 74.950 deg v 0.0600"),   # 라디안 왕복을 플러그인처럼 해서 맞춘다
    (30.04, 0.0604, "knee 30.040 deg v 0.0604"),
])
def test_knee_log_check_matches_the_plugin_line(tmp_path, deg, v, good):
    out = tmp_path / "o.yaml"
    mw.write(mw.numbers({"TB_MIN_DEG": "20", "TB_KNEE_DEG": str(deg), "TB_KNEE_V": str(v)}), out)
    assert mw.knee_log_errors(_cfg(good), out) == []
    for bad in ("knee 30.000 deg v 0.0610", "knee 30.100 deg v 0.0600", "knee 0.000 deg v 0.0600"):
        if bad != good:
            assert mw.knee_log_errors(_cfg(bad), out), bad
    assert mw.knee_log_errors("", out)  # configure 줄이 없으면 실패
    assert mw.knee_log_errors(_cfg("knee nan deg v nan"), out)


def test_knee_log_check_is_quiet_when_the_knee_is_off(tmp_path):
    out = tmp_path / "o.yaml"
    mw.write(mw.numbers({}), out)
    assert mw.knee_log_errors("", out) == []  # 꺼져 있으면 어제 플러그인(knee를 모름)도 같은 출력


def test_knee_log_check_cli_exit_codes(tmp_path):
    import subprocess
    out = tmp_path / "o.yaml"
    mw.write(mw.numbers({"TB_MIN_DEG": "20", "TB_KNEE_DEG": "30", "TB_KNEE_V": "0.06"}), out)
    cmd = [sys.executable, str(HERE / "make_watch_override.py"), "--knee-log-check", str(out)]
    assert subprocess.run(cmd + [_cfg("knee 30.000 deg v 0.0600")], capture_output=True).returncode == 0
    assert subprocess.run(cmd + [_cfg("knee 30.000 deg v 0.0610")], capture_output=True).returncode == 1


def test_runner_checks_the_knee_like_the_shape():
    s = (HERE / "watch_tb.sh").read_text(encoding="utf-8")
    assert '--knee-of "$RUN/watch_override.yaml"' in s
    assert "'knee %.3f deg v %.4f'" in s
    assert '--knee-log-check "$RUN/watch_override.yaml" "$cfg"' in s
    i = s.index("plugin knee check failed")
    assert "rc=1" in s[i:i + 120]


# ---- B2 몸 여유(사용자 12-13 15:55): local costmap footprint_padding을 덮어쓰기에 넣고 판 중 값을 확인 ----
def test_local_pad_is_off_unless_given():
    assert mw.local_pad({}) is None
    assert mw.local_pad({"WATCH_LOCAL_PAD": ""}) is None


@pytest.mark.parametrize("raw", ["-0.001", "0.0201", "x", "nan", "inf"])
def test_bad_local_pad_is_refused(raw):
    with pytest.raises(ValueError):
        mw.local_pad({"WATCH_LOCAL_PAD": raw})


@pytest.mark.parametrize("pad", [0.005, 0.01, 0.0])
def test_local_pad_goes_into_the_local_costmap_only(tmp_path, pad):
    n = mw.numbers({})
    out = tmp_path / "o.yaml"
    mw.write(n, out, amcl="real", pad=pad)
    data = yaml.safe_load(out.read_text(encoding="utf-8"))
    got = data["local_costmap"]["local_costmap"]["ros__parameters"]
    assert got == {"footprint_padding": pad} and type(got["footprint_padding"]) is float
    assert "global_costmap" not in data
    assert mw.errors(out, n, amcl="real", pad=pad) == []
    assert mw.errors(out, n, amcl="real", pad=None) != []  # 덮어쓰기에 있는데 요청하지 않았으면 걸린다
    assert mw.errors(out, n, amcl="real", pad=pad + 0.001) != []


def test_no_pad_writes_no_local_costmap(tmp_path):
    n = mw.numbers({})
    out = tmp_path / "o.yaml"
    mw.write(n, out, amcl="real")
    assert "local_costmap" not in yaml.safe_load(out.read_text(encoding="utf-8"))
    assert mw.errors(out, n, amcl="real") == []
    assert mw.errors(out, n, amcl="real", pad=0.005) != []


def test_pad_check_needs_every_read_to_match(tmp_path):
    f = tmp_path / "pad.txt"
    f.write_text("set 16:30:00 footprint_padding=0.005\nset 16:30:10 footprint_padding=0.005\n", encoding="utf-8")
    assert mw.pad_check(f, 0.005)[0]
    assert not mw.pad_check(f, 0.01)[0]
    f.write_text("set 16:30:00 footprint_padding=0.005\nset 16:30:10 footprint_padding=0.0\n", encoding="utf-8")
    assert not mw.pad_check(f, 0.005)[0]
    f.write_text("", encoding="utf-8")
    assert not mw.pad_check(f, 0.005)[0]


def test_runner_passes_wheel_shape_and_checks_it_and_the_pad():
    s = (HERE / "watch_tb.sh").read_text(encoding="utf-8")
    assert "WHEEL_SHAPE=${WHEEL_SHAPE:-sphere}" in s
    assert 'wheel_shape:=$WHEEL_SHAPE' in s.split("TUNE_LAUNCH_EXTRA=")[1].split("\n")[0]
    assert "wheel check failed" in s and "robot_description" in s
    assert "/pode1/local_costmap/local_costmap footprint_padding" in s
    assert "--pad-check" in s
