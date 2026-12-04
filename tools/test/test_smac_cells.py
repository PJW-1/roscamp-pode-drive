"""Smac Lattice 1단계 판정(tools/nav_bench/smac_cells.py)의 G1~G5와 최종 판정. ROS 없이 돈다."""
import importlib.util
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
spec = importlib.util.spec_from_file_location("smac_cells", ROOT / "tools" / "nav_bench" /
                                              "smac_cells.py")
cells = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cells)
GZ = ROOT / "results" / "2026-12-04" / "smac_lattice" / "gz"


def rows(stops, times=None, ok=True, collisions=0, blocked=0, rtf=1.0):
    times = times or [40.0 + 0.1 * i for i in range(len(stops))]
    return [{"stop_s": s, "time_s": t, "ok": ok, "collisions": collisions, "blocked": blocked,
             "rtf": rtf} for s, t in zip(stops, times, strict=True)]


N_STOP = [5.0, 5.5, 6.0, 4.5, 5.2, 5.8, 4.9, 5.1, 5.6, 5.3]
S_STOP = [1.0, 1.2, 0.8, 1.1, 0.9, 1.3, 1.0, 0.7, 1.2, 1.1]


def test_a_clear_stop_drop_passes_every_item():
    r = cells.judge("f_cart", rows(N_STOP), rows(S_STOP))
    assert all(r[k] for k in ("G1_contact", "G2_success", "G3_stop", "G4_blocked", "G5_time"))
    assert r["stop_z"] < -2


def test_one_contact_or_one_failure_stops_s():
    hit = rows(S_STOP)
    hit[3]["collisions"] = 1
    assert cells.judge("f_cart", rows(N_STOP), hit)["G1_contact"] is False
    fail = rows(S_STOP)
    fail[0]["ok"] = False
    r = cells.judge("e3_box", rows(N_STOP), fail)
    assert r["G2_success"] is False
    assert cells.verdict([r]) == "S 멈춤"


def test_slow_runs_are_dropped_and_then_ten_good_runs_are_missing():
    slow = rows(S_STOP)
    slow[0]["rtf"] = 0.9
    r = cells.judge("f_cart", rows(N_STOP), slow)
    assert (r["s_used"], r["s_dropped"], r["enough"]) == (9, 1, False)
    assert cells.verdict([r]) == "판정 못 함"


def test_n_also_needs_ten_usable_runs():
    short = rows(N_STOP)[:7]
    r = cells.judge("f_cart", short, rows(S_STOP))
    assert (r["n_used"], r["enough"]) == (7, False)
    assert cells.verdict([r]) == "판정 못 함"
    slow = rows(N_STOP)
    slow[2]["rtf"] = 0.5
    assert cells.verdict([cells.judge("e3_box", slow, rows(S_STOP))]) == "판정 못 함"


def test_a_contact_still_stops_s_even_when_n_is_short():
    hit = rows(S_STOP)
    hit[0]["collisions"] = 1
    r = cells.judge("f_cart", rows(N_STOP)[:5], hit)
    assert cells.verdict([r]) == "S 멈춤"


def test_zero_spread_is_judged_by_the_sign_of_the_mean_difference():
    # 두 칸 모두 분산 0: Welch 표준오차가 0이라도 평균 차이로 판정한다
    n_same, s_less, s_more = [5.0] * 10, [1.0] * 10, [9.0] * 10
    drop = cells.judge("f_cart", rows(n_same), rows(s_less))
    assert drop["G3_stop"] is True
    rise = cells.judge("e3_box", rows(n_same), rows(s_more))
    assert rise["G3_stop"] is False
    equal = cells.judge("e3_box", rows(n_same), rows(n_same))
    assert equal["G3_stop"] is True
    side_equal = cells.judge("hall_cart", rows(n_same), rows(n_same))
    assert side_equal["G3_stop"] is False
    slow = cells.judge("f_cart", rows(S_STOP, times=[40.0] * 10),
                       rows(S_STOP, times=[50.0] * 10))
    assert slow["G5_time"] is False


def test_e3_needs_only_no_increase_and_the_side_scenes_need_one_drop():
    same = cells.judge("e3_box", rows(N_STOP), rows(N_STOP))
    assert same["G3_stop"] is True
    side_same = cells.judge("hall_cart", rows(N_STOP), rows(N_STOP))
    assert side_same["G3_stop"] is False
    drop = cells.judge("f_cart", rows(N_STOP), rows(S_STOP))
    assert cells.verdict([drop, side_same, same]) == "1단계 통과"
    assert cells.verdict([side_same, side_same, same]) == "효과 없음"


def test_much_slower_s_fails_the_time_item():
    slower = rows(S_STOP, times=[60.0 + 0.1 * i for i in range(10)])
    r = cells.judge("f_cart", rows(N_STOP), slower)
    assert r["G5_time"] is False
    assert cells.verdict([r]) == "효과 없음"


def test_the_configs_name_the_scenes_the_judge_reads():
    for scene, name in cells.CONFIGS.items():
        cfg = yaml.safe_load((GZ / name).read_text(encoding="utf-8"))
        assert scene in cfg["scenarios"]
        assert cfg["controllers"] == ["FollowPathGoal"]
        assert all(m in cfg["movers"] for m in cfg["scenarios"][scene])


def test_a_run_with_unknown_rtf_is_not_a_usable_run():
    unknown = rows(S_STOP)
    unknown[4]["rtf"] = None
    r = cells.judge("f_cart", rows(N_STOP), unknown)
    assert (r["s_used"], r["enough"]) == (9, False)
    assert cells.verdict([r]) == "판정 못 함"
    edge = rows(S_STOP, rtf=0.95)
    assert cells.judge("f_cart", rows(N_STOP), edge)["s_used"] == 10


def test_contact_or_failure_in_a_dropped_s_run_still_stops_s():
    # rtf를 모르거나 낮아 판 수에서 빠진 S 판도 접촉 · 실패는 본다(기준 4절: S의 모든 판)
    hit = rows(S_STOP) + rows([1.0], rtf=None)
    hit[-1]["collisions"] = 1
    r = cells.judge("f_cart", rows(N_STOP), hit)
    assert (r["s_used"], r["G1_contact"]) == (10, False)
    assert cells.verdict([r]) == "S 멈춤"
    failed = rows(S_STOP) + rows([1.0], rtf=0.5, ok=False)
    r = cells.judge("f_cart", rows(N_STOP), failed)
    assert (r["s_used"], r["G2_success"]) == (10, False)
    assert cells.verdict([r]) == "S 멈춤"
    # 판이 모자라도 이미 난 실패는 S 멈춤이다(더 돌아도 지워지지 않는다)
    short_failed = rows(S_STOP)[:5] + rows([1.0], ok=False)
    r = cells.judge("f_cart", rows(N_STOP), short_failed)
    assert (r["enough"], r["G2_success"]) == (False, False)
    assert cells.verdict([r]) == "S 멈춤"
    # 판이 모자라고 실패가 없으면 G2는 아직 모른다
    assert cells.judge("f_cart", rows(N_STOP), rows(S_STOP)[:5])["G2_success"] is None
