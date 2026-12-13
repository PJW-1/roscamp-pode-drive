"""stop_cause.py 시험(가짜 구간 기록). python3 -m pytest -q results/2026-12-13/turn_band_watch/stop_cause"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stop_cause as sc  # noqa: E402

TB = sc.tj.TB
GOAL = {"x": 1.0, "y": 0.0, "yaw_deg": 0}


def leg(cmd, truth=None, **kw):
    t0, t1 = cmd[0][0], cmd[-1][0] + 0.05
    truth = truth or [[t, 0.0, 0.0, 0.0] for t, _, _ in cmd]
    return {"t_start": t0, "t_end": t1, "cmd": cmd, "truth": truth, "goal": GOAL, "repeat": 0,
            "controller": TB, **kw}


def series(t, n, v, w):
    return [[round(t + 0.05 * k, 3), v, w] for k in range(n)], round(t + 0.05 * n, 3)


def fake_cmds():
    a, t = series(0.0, 10, 0.1, 0.0)      # 주행
    b, t = series(t, 14, 0.0, 0.1)        # 0.70 s 멈춤(|w| < 0.3) → 셈
    c, t = series(t, 10, 0.1, 0.0)
    d, t = series(t, 6, 0.0, 0.0)         # 0.30 s 멈춤 → 안 셈
    e, t = series(t, 10, 0.0, 0.3)        # |w| = 0.3은 멈춤이 아님(제자리 회전)
    f, t = series(t, 4, 0.1, 0.0)
    return a + b + c + d + e + f


def test_find_stops_matches_tb_judge():
    rec = leg(fake_cmds())
    _, stops = sc.find_stops(rec, 0.3, 0.10)
    assert len(stops) == 1 == sc.tj.long_stops(rec, 0.3, 0.10)
    i, j, ts, te = stops[0]
    assert ts == 0.5 and math.isclose(te - ts, 0.7, abs_tol=1e-9)


def test_stop_near_goal_is_dropped():
    truth = [[t, 0.95, 0.0, 0.0] for t, _, _ in fake_cmds()]  # goal 0.05 m 안
    rec = leg(fake_cmds(), truth)
    assert sc.find_stops(rec, 0.3, 0.10)[1] == [] and sc.tj.long_stops(rec, 0.3, 0.10) == 0


def test_leading_zero_commands_are_skipped():
    z, t = series(0.0, 20, 0.0, 0.0)  # 첫 움직임 전 1 s 0 명령: 멈춤이 아님
    m, _ = series(t, 10, 0.1, 0.0)
    rec = leg(z + m)
    assert sc.find_stops(rec, 0.3, 0.10)[1] == [] and sc.tj.long_stops(rec, 0.3, 0.10) == 0


def test_ahead_angle_straight_and_turning():
    east = [(0.01 * k, 0.0) for k in range(60)]
    assert math.isclose(sc.ahead_angle(east, (0.0, 0.0, 0.0)), 0.0, abs_tol=1e-9)
    assert math.isclose(math.degrees(sc.ahead_angle(east, (0.0, 0.02, math.radians(30)))), -30.0, abs_tol=1e-6)
    # 0.10 m 동쪽 뒤 북쪽으로 꺾임: 몸(0.05, 0) 앞 0.10 ~ 0.20 m 구간은 북쪽 길
    ell = [(0.01 * k, 0.0) for k in range(11)] + [(0.10, 0.01 * k) for k in range(1, 40)]
    assert math.isclose(math.degrees(sc.ahead_angle(ell, (0.05, 0.0, 0.0))), 90.0, abs_tol=1e-6)


def test_shim_angle_is_tb_point():
    # TB · RotationShim 점: 경로 첫 점에서 0.15 m 이상 떨어진 첫 점. 몸은 그 점을 왼쪽 45°로 봄
    path = [(0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (0.3, 0.0)]
    a = sc.sm.shim_angle(path, (0.1, -0.1, 0.0))
    assert math.isclose(math.degrees(a), 45.0, abs_tol=1e-6)
    assert sc.in_band(a) and not sc.in_band(math.radians(80)) and not sc.in_band(math.radians(-20))


def test_guess_source():
    assert sc.guess_source(["mppi"] * 5, 10.0, 12.0, 0)[0] == "MPPI"
    assert sc.guess_source(["rot"] * 12, 80.0, 120.0, 20)[0] == "대부분 RotationShim"
    assert sc.guess_source(["rot"] * 12, 100.0, None, 20)[0] == "대부분 RotationShim"
    assert sc.guess_source(["rot"] * 12, 60.0, 120.0, 20)[0] == "대부분 RotationShim(경계)"
    assert "많아야 9" in sc.guess_source(["rot"] * 12, 80.0, 120.0, 20)[1]
    assert sc.guess_source(["rot"] * 12, 60.0, 50.0, 20)[0].startswith("RotationShim 또는")


def test_stop_rows_on_fake_leg():
    cmd = fake_cmds()
    path = [(0.01 * k, 0.0) for k in range(100)]
    rec = leg(cmd, compute=[[c[0], TB, 1.0] for c in cmd if c[1] > 0],  # 움직이는 명령만 MPPI가 냄
              kept=[[0.0, path], [0.45, [(0.0, 0.0), (-0.2, 0.0)]]],  # 멈춤 0.05 s 앞에 뒤쪽 경로
              plans=[], movers=[], movers_names=[])
    cfg = {"turn_wz": 0.3, "arrive_m": 0.10, "movers": {}}
    statics = [sc.mv.rect(-1.0, 0.5, 2.0, 0.6)]  # 몸 중심에서 북쪽 0.5 m
    rows = sc.stop_rows(rec, cfg, sc.mt.footprint(), statics)
    assert len(rows) == 1
    r = rows[0]
    assert r["t_decide"] == 0.5 and math.isclose(r["kept_age_s"], 0.05, abs_tol=1e-9)
    assert r["shim_deg"] == 180.0 and r["shim_prev_kept_deg"] == 0.0
    assert r["source"] == "대부분 RotationShim" and r["rot_run"] == 14
    assert r["pre_labels"] == {"mppi": 6} and r["pre_v_mean"] == 0.1
    assert 0.4 < r["shelf_m"] < 0.5 and r["cart_m"] is None


def test_table_header_separator_and_rows_have_the_same_columns():
    """머리글 · 구분 줄 · 데이터 줄의 열 수가 같아야 값이 제 열에 읽힌다(Codex 지적: 한 열씩 밀렸음)."""
    md = (Path(__file__).resolve().parent / "stop_cause.md").read_text(encoding="utf-8").splitlines()
    i = next(k for k, line in enumerate(md) if line.startswith("| # |"))
    rows = [line for line in md[i + 2:] if line.startswith("| ")]
    n = len(md[i].strip().strip("|").split(" | "))
    assert md[i + 1].count("---") == n
    assert rows and all(len(r.strip().strip("|").split(" | ")) == n for r in rows)
