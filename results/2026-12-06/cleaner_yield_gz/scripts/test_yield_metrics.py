"""비키기 지표 · 장면 · 판 돌리기 스크립트를 가짜 입력으로 시험한다(Gazebo 없이).

    PYTHONUTF8=1 python -m pytest -q -p no:cacheprovider test_yield_metrics.py      # Windows
    python3 -m pytest -q test_yield_metrics.py                                     # WSL
"""
import math
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
if str(REPO / "pc" / "fleet_core") not in sys.path:
    sys.path.append(str(REPO / "pc" / "fleet_core"))
import end_watch  # noqa: E402
import scenes  # noqa: E402
import yield_metrics as ym  # noqa: E402

BASH = shutil.which("bash") or "bash"
CLEANING = REPO / "pc" / "fleet_core" / "fleet_core" / "traffic" / "zone" / "cleaning.py"
SQUARE = ((0.05, 0.05), (-0.05, 0.05), (-0.05, -0.05), (0.05, -0.05))  # 시험용 0.1 m 정사각 발자국
LINE0 = ((0.0, 0.0), (1.0, 0.0), 0)  # 시험용 줄 0: x 0 -> 1, y 0


def straight(t0, t1, p0, p1, yaw=None, hz=20.0):
    """t0~t1 동안 p0에서 p1로 곧게(같은 속도) 가는 참 자세."""
    n = int(round((t1 - t0) * hz))
    yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0]) if yaw is None else yaw
    return [(t0 + (t1 - t0) * i / n, p0[0] + (p1[0] - p0[0]) * i / n,
             p0[1] + (p1[1] - p0[1]) * i / n, yaw) for i in range(n + 1)]


def still(t0, t1, p, yaw=0.0, hz=20.0):
    return straight(t0, t1, p, p, yaw, hz)


def facts(truth, events, run="fleet8_baseline_1", lines=(LINE0,), edges=()):
    pairs = [(t, t) for t, *_ in truth.get("pode3", [])]
    return ym.facts_of(run, truth, events, pairs, list(lines), list(edges), solid=None, fp=SQUARE)


def ev(t, code, detail, src="pode3"):
    return (t, code, src, detail)


# ---- 사건 묶기 ----
def test_episode_opens_on_a_named_yield_and_resumes_on_the_next_cleaning_send():
    events = [ev(0, "CLEAN_SENT", "line 0 to clean_line_0, holds []"),
              ev(5, "CLEAN_YIELD", "goes for pode1 to (0.4, 0.5): its way meets pode1's way"),
              ev(5, "CLEAN_SENT", "yield to clean_yield, holds []"),
              ev(9, "CLEAN_LINE_WAIT", "line 0: pode1's base passes near"),
              ev(20, "CLEAN_SENT", "line 0 to clean_line_0, holds []")]
    (ep,) = ym.episodes_of(events)
    assert (ep["start"], ep["resume"], ep["kind"]) == (5, 20, "yield")
    assert ep["leg"] == ("line", 0, "clean_line_0")  # 시작 때 줄 0을 가던 중


def test_events_without_a_transport_name_and_other_sources_do_not_open():
    events = [ev(1, "CLEAN_LINE_WAIT", "line 3: O_X is in EXPRESS, not a shared zone"),
              ev(2, "CLEAN_YIELD", "goes for pode1 ...", src="pode1"),
              ev(3, "CLEAN_OBSTACLE", "line 6: blocked by pode1?")]
    assert ym.episodes_of(events) == []


def test_resends_within_merge_s_are_one_episode_and_kind_is_the_strongest():
    events = [ev(0, "CLEAN_SENT", "line 6 to clean_line_6, holds []")]
    for k in range(5):
        t = 10 + 0.2 * k
        events += [ev(t, "CLEAN_YIELD", f"stops for pode2: pode2 closes in (0.2{k} m)"),
                   ev(t + 0.1, "CLEAN_SENT", "line 6 to clean_line_6, holds []")]
    events += [ev(30, "CLEAN_HOME", "goes home to P-1: pode1 still meets it 10 s after yielding (x)"),
               ev(30, "CLEAN_SENT", "back to E-1, holds []")]
    eps = ym.episodes_of(events)
    assert len(eps) == 2
    assert (eps[0]["start"], eps[0]["resume"], eps[0]["merged"]) == (10, pytest.approx(10.9), 4)
    assert eps[1]["kind"] == "home" and eps[1]["resume"] == 30  # "back"도 다시 감이다


def test_wait_chain_names_several_transports_and_keeps_the_last():
    events = [ev(1, "CLEAN_LINE_WAIT", "line 9: Q2 is held by pode1"),
              ev(21, "CLEAN_LINE_DEFERRED", "line 9 (1): Q2 is held by pode2"),
              ev(21, "CLEAN_LINE_WAIT", "line 10: Q2 is held by pode2")]
    (ep,) = ym.episodes_of(events)
    assert ep["transports"] == ["pode1", "pode2"] and ep["last_transport"] == "pode2"
    assert ep["resume"] is None and ep["kind"] == "wait"


def test_episode_codes_and_leg_names_match_cleaning_py():
    from fleet_core.traffic.zone import cleaning
    text = CLEANING.read_text(encoding="utf-8")
    for code in ym.OPEN_CODES + ("CLEAN_SENT", "CLEAN_LAP_START", "CLEAN_LAP_DONE", "CLEAN_LAPS_END"):
        assert f'"{code}"' in text
    assert set(ym.YIELD_LEGS) == {cleaning.YIELD, cleaning.EDGE_BACK}
    assert set(ym.CLEAN_LEGS) == {cleaning.LINE, cleaning.DETOUR}
    assert 'f"{what} to {leg.target}, holds {list(leg.nodes)}"' in text
    assert 'gaps, covered "' in text and ':.3f} "\n                    "of the clean grid, "' in text
    assert 'f"{what or f\'line {k}\'}: {why}"' in text  # CLEAN_LINE_WAIT: "line k: 까닭"


# ---- 앞섬 · 다시 감 늦음 · 만남 꼴 ----
def crossing_run(transport_from=(0.5, -1.0), transport_to=(0.5, 1.0), t_go=10.0, t_end=30.0):
    """청소 로봇은 줄 0 위 (0.2, 0)에 서 있고(5 s에 비키기, 26 s에 다시 감), 운반 로봇은 t_go부터 곧게 지난다."""
    truth = {"pode3": still(0, 40, (0.2, 0.0)),
             "pode1": still(0, t_go, transport_from, math.pi / 2) + straight(t_go, t_end, transport_from,
                                                                          transport_to)[1:]
             + still(t_end, 40, transport_to)[1:],
             "pode2": still(0, 40, (1.8, 0.9))}
    events = [ev(0, "CLEAN_LAP_START", "lap 1, 1 lines (0 gaps)"),
              ev(0, "CLEAN_SENT", "line 0 to clean_line_0, holds []"),
              ev(5, "CLEAN_YIELD", "stops for pode1: its way meets pode1's way"),
              ev(26, "CLEAN_SENT", "line 0 to clean_line_0, holds []"),
              ev(39, "CLEAN_LAP_DONE", "lap 1 in 39.0 s: 1/1 lines, 0 deferrals, skipped [], 0 gaps, covered "
                                       "0.950 of the clean grid, at P-1, obstacles left 0 cells uncovered")]
    return truth, events


def test_lead_and_resume_delay_of_a_crossing():
    truth, events = crossing_run()
    f = facts(truth, events)
    (e,) = f["episodes"]
    # 운반 로봇은 0.1 m/s로 y -1 -> 1. P = (0.2, 0)~(1, 0)의 나머지 줄. y = -0.18에 10 + 8.2 s 닿음,
    # y = 0.23 (0.18 + 0.05)를 넘을 때 떠남: 10 + 12.3 s
    assert e["path"] == "rest of line 0"
    assert e["enter"] == pytest.approx(18.2, abs=0.06)
    assert e["lead"] == pytest.approx(13.2, abs=0.06)
    assert e["exit"] == pytest.approx(22.35, abs=0.06)
    assert e["resume_delay"] == pytest.approx(26 - 22.35, abs=0.06)
    assert e["class"] == "crossing"
    assert e["duration"] == 21
    assert f["lead"]["n"] == 1 and f["resume_delay"]["median"] == pytest.approx(3.65, abs=0.06)


def test_same_and_opposite_direction_by_geometry():
    # 줄 0은 +x 방향. 운반 로봇이 줄 위를 +x로 가면 같은 방향, -x로 오면 마주 옴
    truth, events = crossing_run((-1.0, 0.0), (2.0, 0.0))
    assert facts(truth, events)["episodes"][0]["class"] == "same"
    truth, events = crossing_run((2.0, 0.05), (-1.0, 0.05))
    assert facts(truth, events)["episodes"][0]["class"] == "opposite"


def test_transport_already_in_the_zone_gives_negative_lead_and_stationary():
    truth, events = crossing_run((0.9, 0.1), (0.9, 0.1))  # 줄 끝 곁에 서 있음
    (e,) = facts(truth, events)["episodes"]
    assert e["lead"] == pytest.approx(-5.0) and e["exit"] is None and e["resume_delay"] is None
    assert e["class"] == "stationary"


def test_transport_that_never_comes_near_is_a_no_conflict_episode():
    truth, events = crossing_run((0.5, 0.6), (1.5, 0.6))  # y 0.6: 줄에서 0.6 m
    f = facts(truth, events)
    (e,) = f["episodes"]
    assert e["enter"] is None and e["lead"] is None and e["resume_delay"] is None
    assert f["episodes_no_conflict"] == 1


def test_conflict_window_is_limited_to_horizon_after_start():
    truth, events = crossing_run(t_go=ym.HORIZON_S + 10, t_end=ym.HORIZON_S + 30)
    truth = {r: [s for s in seq] for r, seq in truth.items()}
    truth["pode3"] = still(0, ym.HORIZON_S + 40, (0.2, 0.0))
    (e,) = facts(truth, events)["episodes"]
    assert e["lead"] is None  # 닿음이 시작 뒤 HORIZON_S를 넘는다


def test_wait_on_a_line_uses_the_whole_line_as_the_path():
    truth = {"pode3": still(0, 40, (-0.3, 0.0)),
             "pode1": straight(0, 20, (0.5, -1.0), (0.5, 1.0)) + still(20, 40, (0.5, 1.0))[1:],
             "pode2": still(0, 40, (1.8, 0.9))}
    events = [ev(0, "CLEAN_LAP_START", "lap 1"),
              ev(2, "CLEAN_LINE_WAIT", "line 0: pode1's base passes near"),
              ev(15, "CLEAN_SENT", "line 0 to clean_line_0, holds []")]
    (e,) = facts(truth, events)["episodes"]
    assert e["path"] == "line 0" and e["kind"] == "wait"
    assert e["lead"] == pytest.approx(10 * 0.82 - 2, abs=0.06)  # y -0.18에 8.2 s


def test_resume_delay_uses_the_last_named_transport():
    truth, events = crossing_run()
    truth["pode2"] = straight(0, 40, (0.6, -1.0), (0.6, 1.0))  # 0.05 m/s: y 0.23은 24.6 s
    events.insert(3, ev(12, "CLEAN_LINE_WAIT", "line 0: pode2's base passes near"))
    (e,) = facts(truth, events)["episodes"]
    assert e["transports"] == ["pode1", "pode2"]
    assert e["exit"] == pytest.approx(24.6, abs=0.06)
    assert e["resume_delay"] == pytest.approx(1.4, abs=0.06)


# ---- 정지 비율 · 덮음 · 바퀴 ----
def test_stopped_ratio_and_lap_time():
    truth = {"pode3": still(0, 10, (0.0, 0.0)) + straight(10, 20, (0.0, 0.0), (1.0, 0.0))[1:]
             + still(20, 40, (1.0, 0.0))[1:],
             "pode1": still(0, 40, (1.8, 0.9)), "pode2": still(0, 40, (1.8, 0.1))}
    events = [ev(0, "CLEAN_LAP_START", "lap 1"), ev(0, "CLEAN_SENT", "line 0 to clean_line_0, holds []"),
              ev(20, "CLEAN_LINE_DONE", "line 0 (1/1)"),
              ev(30, "CLEAN_LAP_DONE", "lap 1 in 30.0 s: ..., covered 0.990 of the clean grid, at P-1")]
    f = facts(truth, events)
    assert f["lap_time"] == 30
    assert f["stopped_ratio"] == pytest.approx(20 / 30, abs=0.01)
    assert f["coverage_reported"] == 0.99
    assert f["coverage_truth"] == pytest.approx(1.0)
    assert f["shipped"] == 0 and f["orders_done"] is None


def test_line_coverage_counts_only_cleaning_legs_and_the_reached_part():
    # 나가기 다리(out)로 줄 0 앞 절반을 지나고, 줄 다리로는 뒤 절반 중 0.5~0.8만 간다
    truth = {"pode3": straight(0, 10, (0.0, 0.0), (0.5, 0.0)) + straight(10, 13, (0.5, 0.0), (0.8, 0.0))[1:]
             + still(13, 20, (0.8, 0.0))[1:],
             "pode1": still(0, 20, (1.8, 0.9)), "pode2": still(0, 20, (1.8, 0.1))}
    events = [ev(0, "CLEAN_LAP_START", "lap 1"), ev(0, "CLEAN_SENT", "out to clean_start, holds []"),
              ev(10, "CLEAN_SENT", "line 0 to clean_line_0, holds []"),
              ev(13, "CLEAN_YIELD", "stops for pode1: x"), ev(19, "CLEAN_LAP_DONE", "lap 1 ...")]
    f = facts(truth, events)
    # 덮은 점: x 0.47(0.5 − 0.03)~0.83, 101점 가운데 37점
    assert f["line_coverage"]["0"] == pytest.approx(37 / 101, abs=0.011)


def test_lower_aisle_and_p3_line_coverage_use_the_scene_line_sets():
    cov = {k: 0.0 for k in range(14)}
    length = {k: 1.0 for k in range(14)}
    cov[12], cov[13], cov[9] = 0.5, 1.0, 1.0
    assert ym.weighted(cov, length, scenes.P3_LINES) == pytest.approx(0.75)
    assert ym.weighted(cov, length, scenes.LOWER_AISLE) == pytest.approx(2.5 / 5)


def test_parked_robot_movement_is_reported_in_p3park():
    truth = {"pode3": still(0, 30, (0.0, 0.0)), "pode1": still(0, 10, (0.64, 0.1))
             + straight(10, 12, (0.64, 0.1), (0.64, 0.2))[1:] + still(12, 30, (0.64, 0.2))[1:],
             "pode2": still(0, 30, (0.38, 0.1))}
    events = [ev(1, "CLEAN_LAP_START", "lap 1"), ev(25, "CLEAN_LAP_DONE", "lap 1 ...")]
    f = facts(truth, events, run="p3park_stage0_2")
    assert (f["scene"], f["cell"], f["parked"]) == ("p3park", "stage0", "pode1")
    assert f["parked_moved_m"] == pytest.approx(0.1, abs=1e-6)


# ---- 몸 틈 · 접촉 · 스침 ----
def test_body_gap_and_contacts_between_robots():
    # 정사각 0.1 m 둘, 중심 거리 0.3 -> 0.098 -> 0.3: 틈 최소 −0.002 => 0, 접촉 한 번
    truth = {"pode3": still(0, 20, (0.0, 0.5)),
             "pode1": straight(0, 10, (0.3, 0.5), (0.098, 0.5), yaw=0.0) + straight(10, 20, (0.098, 0.5),
                                                                                 (0.3, 0.5), yaw=0.0)[1:],
             "pode2": still(0, 20, (1.5, 0.5))}
    f = facts(truth, [])
    assert f["pair_min_gap"]["pode1-pode3"] == 0.0
    assert f["pair_contacts"]["pode1-pode3"] == 1 and f["contacts"] == 1
    # 먼 표본은 중심 거리 − 2 × 발자국 반경(아래 값, 실제 틈 1.4 m보다 작게 잡힌다)
    assert f["pair_min_gap"]["pode2-pode3"] == pytest.approx(1.5 - 2 * math.hypot(0.05, 0.05))


def test_poly_gap_exact_for_squares():
    a = ym.body_poly(0, 0, 0, SQUARE)
    b = ym.body_poly(0.13, 0, 0, SQUARE)
    assert ym.poly_gap(a, b) == pytest.approx(0.03)
    c = ym.body_poly(0.13, 0.13, 0, SQUARE)
    assert ym.poly_gap(a, c) == pytest.approx(math.hypot(0.03, 0.03))


def test_passes_outside_episodes_are_classified():
    # 운반 로봇이 청소 로봇 옆 0.3 m를 마주 보고 지나간다(비키기 사건 없음)
    truth = {"pode3": straight(0, 20, (0.0, 0.0), (1.0, 0.0)),
             "pode1": straight(0, 20, (1.0, 0.3), (0.0, 0.3)),
             "pode2": still(0, 20, (1.8, 0.9))}
    f = facts(truth, [])
    (p,) = f["passes"]
    assert p["transport"] == "pode1" and p["class"] == "opposite"
    assert p["min_center_m"] == pytest.approx(0.3, abs=0.01)
    assert f["passes_by_class"] == {"opposite": 1}


def test_a_close_approach_inside_an_episode_is_not_a_pass():
    truth, events = crossing_run()
    f = facts(truth, events)
    assert f["passes"] == []  # pode1의 스침은 비키기 사건 창 안이다


# ---- 버림 · 요약 ----
def test_body_gap_is_exact_up_to_a_useful_distance():
    # 정사각 둘, 중심 거리 0.35: 실제 틈 0.25(근삿값 0.35 − 2 × 0.0707 = 0.209가 아니다)
    truth = {"pode3": still(0, 5, (0.0, 0.5)), "pode1": still(0, 5, (0.35, 0.5)), "pode2": still(0, 5, (1.8, 0.1))}
    assert facts(truth, [])["pair_min_gap"]["pode1-pode3"] == pytest.approx(0.25)


def test_unpaired_samples_leave_contacts_unknown():
    truth = {"pode3": still(0, 10, (0.0, 0.5), hz=1.0),
             "pode1": [(t + 0.5, x + 0.3, y, yaw) for t, x, y, yaw in still(0, 10, (0.0, 0.5), hz=1.0)],
             "pode2": still(0, 10, (1.8, 0.1), hz=1.0)}
    f = facts(truth, [])
    assert f["pair_min_gap"]["pode1-pode3"] is None
    assert f["pair_contacts"]["pode1-pode3"] is None and f["contacts"] is None


def test_lap_without_cleaner_samples_leaves_stopped_ratio_and_coverage_unknown():
    truth = {"pode3": still(0, 5, (0.0, 0.0)), "pode1": still(0, 40, (1.8, 0.9)),
             "pode2": still(0, 40, (1.8, 0.1))}
    events = [ev(10, "CLEAN_LAP_START", "lap 1"), ev(10, "CLEAN_SENT", "line 0 to clean_line_0, holds []"),
              ev(30, "CLEAN_LAP_DONE", "lap 1 ...")]
    f = facts(truth, events)
    assert f["stopped_ratio"] is None
    assert f["coverage_truth"] is None and f["line_coverage"] is None


def test_episode_with_a_missing_transport_track_is_unknown_not_no_conflict():
    truth, events = crossing_run()
    del truth["pode1"]
    f = facts(truth, events)
    (e,) = f["episodes"]
    assert e["enter"] is None and e["stopped_s"] is not None
    assert f["episodes_no_conflict"] == 0 and f["episodes_unknown"] == 1


def test_episode_with_transport_samples_only_long_before_is_unknown():
    truth, events = crossing_run()
    truth["pode1"] = still(0, 2, (0.5, -1.0))  # 사건(5 s) 둘레에 표본 없음
    f = facts(truth, events)
    assert f["episodes"][0]["conflict_known"] is False
    assert f["episodes_no_conflict"] == 0 and f["episodes_unknown"] == 1


def test_run_min_body_gap_is_unknown_when_a_pair_is_unknown():
    truth = {"pode3": still(0, 10, (0.0, 0.5), hz=1.0),
             "pode1": [(t + 0.5, x + 0.3, y, yaw) for t, x, y, yaw in still(0, 10, (0.0, 0.5), hz=1.0)],
             "pode2": still(0, 10, (0.5, 0.5), hz=1.0)}
    f = facts(truth, [])
    assert f["pair_min_gap"]["pode2-pode3"] is not None
    assert f["min_body_gap"] is None


def test_stopped_time_needs_an_interval_inside_the_window():
    speed = [(0.0, 0.0), (10.0, 0.0)]
    assert ym.stopped_time(speed, 2.0, 5.0) == pytest.approx(3.0)
    assert ym.stopped_time([(9.0, 0.0)], 8.0, 10.0) is None  # 표본 하나, 이을 다음 표본 없음
    assert ym.stopped_time(speed, 11.0, 12.0) is None


def test_resume_delay_is_unknown_when_the_last_transport_is_not_observed():
    truth, events = crossing_run()
    truth["pode2"] = straight(0, 20, (0.6, -1.0), (0.6, 1.0))  # 창 끝(40 s) 둘레에 표본 없음
    events.insert(3, ev(12, "CLEAN_LINE_WAIT", "line 0: pode2's base passes near"))
    (e,) = facts(truth, events)["episodes"]
    assert e["exit"] is None and e["resume_delay"] is None


def test_check_reasons_survive_a_cut_last_line(tmp_path):
    run = tmp_path / "fleet8_baseline_1"
    run.mkdir()
    (run / "end_watch.jsonl").write_text('{"t": 1, "ev": "start"}\n{"t": 30, "ev": "ev', encoding="utf-8")
    (run / "MEMSTOP").touch()
    assert "stopped for low memory (MEMSTOP)" in ym.pre_discard(run)


def test_check_reasons_before_reading_the_bag(tmp_path):
    run = tmp_path / "fleet8_baseline_1"
    run.mkdir()
    assert ym.pre_discard(run) == ["run did not end normally (end_watch: None)"]
    (run / "end_watch.jsonl").write_text('{"t": 1, "ev": "start"}\n{"t": 300, "ev": "end", "why": "laps_end"}\n',
                                         encoding="utf-8")
    assert ym.pre_discard(run) == []
    (run / "MEMSTOP").touch()
    assert ym.pre_discard(run) == ["stopped for low memory (MEMSTOP)"]


def test_class_uses_the_whole_open_conflict_span():
    # 운반 로봇이 7 s에 줄 0에서 0.15 m 곁에 와 서고(겹침 구역 안), 90 s부터 줄 위를 +x로 지난다(끝까지 안 떠남)
    truth = {"pode3": still(0, 120, (0.2, 0.0)),
             "pode1": straight(0, 7, (0.5, 1.0), (0.5, 0.15)) + still(7, 90, (0.5, 0.15), -math.pi / 2)[1:]
             + straight(90, 95, (0.5, 0.15), (0.9, 0.0))[1:] + straight(95, 120, (0.9, 0.0), (1.0, 0.0))[1:],
             "pode2": still(0, 120, (1.8, 0.9))}
    events = [ev(0, "CLEAN_SENT", "line 0 to clean_line_0, holds []"),
              ev(5, "CLEAN_YIELD", "stops for pode1: its way meets pode1's way")]
    (e,) = facts(truth, events)["episodes"]
    assert e["exit"] is None
    assert e["closest_t"] > 90 and e["class"] == "same"


def test_passes_exclude_every_episode_window_and_keep_the_part_outside():
    # pode1이 청소 로봇 곁 0.3 m에 0~20 s 서 있다. pode2에 대한 비키기 사건이 5~10 s:
    # 스침은 0~5 s 앞과 10~20 s 뒤 둘로 남는다
    truth = {"pode3": still(0, 20, (0.0, 0.0)), "pode1": still(0, 20, (0.0, 0.3)),
             "pode2": still(0, 20, (1.8, 0.9))}
    events = [ev(5, "CLEAN_YIELD", "stops for pode2: pode2 closes in (0.29 m)"),
              ev(10, "CLEAN_SENT", "line 0 to clean_line_0, holds []")]
    f = facts(truth, events)
    spans = [(p["transport"], round(p["start"], 2), round(p["end"], 2)) for p in f["passes"]]
    assert spans == [("pode1", 0.0, 4.95), ("pode1", 10.05, 20.0)]


def test_solid_gap_against_walls_and_sim_shelves():
    gap = ym.solid_gap_fn()
    # 몸 뒤 끝은 −0.076 m: x 0.05에 +x 방향이면 벽(x 0)에 파고든다, x 0.086이면 0.01 m 틈
    assert gap(0.05, 0.5, 0.0) == 0.0
    assert gap(0.086, 0.5, 0.0) == pytest.approx(0.010, abs=1e-6)
    # 시뮬 진열대 (0.704, 0.364)-(1.014, 0.404) 바로 아래, 몸 옆(0.056 m)과 0.02 m
    assert gap(0.85, 0.364 - 0.056 - 0.02, 0.0) == pytest.approx(0.02, abs=1e-6)
    # 진열대에서 중심이 0.12 m 밖이면 중심 틈 − 발자국 반경(실제 틈보다 작은 값): 위 진열대 0.154 − 0.0845
    assert gap(1.0, 0.6, 0.0) == pytest.approx(0.754 - 0.6 - math.hypot(0.076, 0.037), abs=1e-6)


def test_discard_below_rtf_min():
    assert ym.discard({"rtf": 0.89, "end_why": "laps_end"}) and ym.discard({"rtf": None, "end_why": "laps_end"})
    assert ym.discard({"rtf": 0.9, "end_why": "laps_end"}) == []


def test_discard_runs_that_did_not_end_normally_but_keep_the_time_limit():
    assert ym.discard({"rtf": 1.0, "end_why": "limit"}) == []  # 900 s에 못 끝냄은 결과다(교착 등)
    assert ym.discard({"rtf": 1.0, "end_why": "interrupted"})
    assert ym.discard({"rtf": 1.0, "end_why": None})  # end_watch 끝 기록 없음(launch가 먼저 죽음)
    assert ym.discard({"rtf": 1.0, "end_why": "laps_end", "memstop": True})


def test_end_watch_waits_after_both_conditions():
    # 바퀴 끝 100 s, 여덟째 출고 110 s: 113 s에야 끝낸다
    assert end_watch.end_due(100.0, 110.0, 8, 8, 111.0) is None
    assert end_watch.end_due(100.0, 110.0, 8, 8, 113.0) == "laps_end"
    assert end_watch.end_due(100.0, None, 0, 0, 103.0) == "laps_end"
    assert end_watch.end_due(None, 50.0, 8, 8, 899.0) is None
    assert end_watch.end_due(None, 50.0, 8, 8, scenes.LIMIT_S) == "limit"
    assert end_watch.end_due(100.0, 90.0, 8, 7, 200.0) is None  # 출고가 모자람


def test_summary_table_has_a_row_per_run_and_a_cell_row():
    truth, events = crossing_run()
    fs = [facts(truth, events, run=f"fleet8_baseline_{i}") for i in (1, 2)]
    md = ym.summary_md(fs, [("fleet8_baseline_3", ["real-time factor 0.5 < 0.9"])])
    assert md.count("| fleet8_baseline_") == 2
    assert "버린 판: fleet8_baseline_3" in md
    assert "| fleet8 | baseline | 2 | 2 |" in md


# ---- 장면 · 칸 ----
def test_parse_run_and_cell_params():
    assert scenes.parse_run("fleet8_stage0_12") == ("fleet8", "stage0", 12)
    for bad in ("fleet8_stage0", "nope_stage0_1", "fleet8__1", "fleet8_a_b_1"):
        with pytest.raises(KeyError):
            scenes.parse_run(bad)
    p = scenes.cell_params("stage0")
    assert p["clean_hold_check"] == "ahead" and p["clean_base_check"] == "ahead"
    assert p["clean_max_laps"] == "1"
    p = scenes.cell_params("g9b1", "clean_hold_check=ahead clean_new_flag=true")
    assert p["clean_new_flag"] == "true"
    with pytest.raises(KeyError):
        scenes.cell_params("g9b1")
    with pytest.raises(ValueError):
        scenes.cell_params("baseline", "oops")


def test_cells_are_valid_fleet_params():
    from fleet_core.common.params import load_params
    import yaml
    src = REPO / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_params.yaml"
    base = yaml.safe_load(src.read_text(encoding="utf-8"))
    for cell in scenes.CELLS:
        data = {**base, **{k: yaml.safe_load(v) for k, v in scenes.cell_params(cell).items()}}
        assert set(data) == set(base)  # 칸은 있는 키만 바꾼다
        tmp = HERE / f"_tmp_{cell}.yaml"
        tmp.write_text(yaml.safe_dump(data), encoding="utf-8")
        try:
            load_params(tmp)
        finally:
            tmp.unlink()


def test_end_watch_plan_names_the_end_rule():
    assert "8 ORDER_SHIPPED" in " ".join(end_watch.plan("fleet8_baseline_1"))
    assert "ORDER_SHIPPED" not in " ".join(end_watch.plan("p3park_baseline_1"))


def test_p3park_scenario_parks_pode1_at_p3_without_orders():
    import yaml
    data = yaml.safe_load((HERE / "v7_p3_parked.yaml").read_text(encoding="utf-8"))
    assert data["orders"] == [] and data["robots"]["pode1"]["start"] == "P-3"
    assert data["robots"]["pode3"]["start"] == "P-1"


# ---- run_yield.sh (Gazebo 없이 함수만) ----
def bash_lib(script, tmp_path):
    env_py = sys.executable.replace("\\", "/")
    cmd = f"export PY='{env_py}' RUN_YIELD_LIB=1; source '{(HERE / 'run_yield.sh').as_posix()}'; {script}"
    return subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, cwd=tmp_path)


def test_write_params_sets_the_cell_values(tmp_path):
    src = REPO / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_params.yaml"
    out = tmp_path / "p.yaml"
    r = bash_lib(f"PARAMS_SRC='{src.as_posix()}' write_params '{out.as_posix()}' stage0 ''", tmp_path)
    assert r.returncode == 0, r.stdout + r.stderr
    text = out.read_text(encoding="utf-8")
    assert "\nclean_hold_check: ahead " in text and "\nclean_base_check: ahead " in text
    assert "\nclean_max_laps: 1 " in text


def test_names_free_refuses_an_existing_run_folder(tmp_path):
    (tmp_path / "fleet8_baseline_2").mkdir()
    r = bash_lib(f"R='{tmp_path.as_posix()}'; names_free fleet8_baseline_1 && echo free1; "
                 f"names_free fleet8_baseline_1 fleet8_baseline_2 || echo taken", tmp_path)
    assert "free1" in r.stdout and "taken" in r.stdout and "fleet8_baseline_2" in r.stdout


def test_write_params_refuses_a_key_missing_from_the_params_file(tmp_path):
    src = REPO / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_params.yaml"
    out = tmp_path / "p.yaml"
    r = bash_lib(f"PARAMS_SRC='{src.as_posix()}' write_params '{out.as_posix()}' g9b1 "
                 f"'clean_no_such_flag=true'", tmp_path)
    assert r.returncode != 0
    assert "clean_no_such_flag" in r.stdout + r.stderr
