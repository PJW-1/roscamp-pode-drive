"""clean_share_sweep의 순수 계산: 몸 틈, 옆 지나감, 끝 코드, 지문."""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from clean_share_sweep import (  # noqa: E402
    BODY_HALF_Y,
    BODY_X,
    body_gap,
    compare,
    fingerprint,
    local_minima,
    side_passes,
    verdict,
)

LENGTH = BODY_X[1] - BODY_X[0]  # 0.116


# ---- 몸 틈 ----
def test_side_by_side_bodies_leave_the_lateral_gap():
    assert body_gap((0.0, 0.0, 0.0), (0.0, 0.2, 0.0)) == pytest.approx(0.2 - 2 * BODY_HALF_Y)


def test_nose_to_tail_bodies_use_the_asymmetric_footprint():
    # 앞 로봇의 꼬리(-0.076)와 뒤 로봇의 코(+0.040)
    assert body_gap((0.3, 0.0, 0.0), (0.0, 0.0, 0.0)) == pytest.approx(0.3 - 0.076 - 0.040)
    # 마주 보면 코끼리: 0.3 - 0.040 - 0.040
    assert body_gap((0.3, 0.0, math.pi), (0.0, 0.0, 0.0)) == pytest.approx(0.22)


def test_touching_is_zero_and_overlap_is_negative():
    assert body_gap((0.0, 0.0, 0.0), (0.0, 2 * BODY_HALF_Y, 0.0)) == pytest.approx(0.0, abs=1e-12)
    assert body_gap((0.0, 0.0, 0.0), (0.0, 0.1, 0.0)) == pytest.approx(-(2 * BODY_HALF_Y - 0.1))
    assert body_gap((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) < -0.1


def test_rotated_corner_gap_is_corner_to_side():
    # 45도 돈 로봇의 모서리가 옆 로봇의 옆면을 향한다: 대각선 거리만큼 가깝다
    far = math.hypot(BODY_X[1], BODY_HALF_Y)
    gap = body_gap((0.0, 0.0, 0.0), (0.0, 0.3, math.atan2(BODY_HALF_Y, BODY_X[1]) - math.pi / 2))
    assert gap == pytest.approx(0.3 - BODY_HALF_Y - far, abs=1e-9)


def test_diagonal_gap_is_corner_to_corner():
    a, b = (0.0, 0.0, 0.0), (1.0, 1.0, 0.0)
    assert body_gap(a, b) == pytest.approx(math.hypot(1.0 - LENGTH, 1.0 - 2 * BODY_HALF_Y))


# ---- 옆 지나감 ----
DT = 0.1


def tracks(n=61, y_gap=0.2, carrier_v=0.1, cleaner_v=0.05, x0=0.1, y=0.4):
    """청소 로봇은 +x로, 운반 로봇은 -x로 엇갈려 지나간다. 가장 가까운 때는 가운데 걸음."""
    ts = [round(i * DT, 1) for i in range(n)]
    mid = (n - 1) * DT / 2
    cleaner = [(x0 + 0.2 + cleaner_v * (t - mid), y) for t in ts]
    carrier = [(x0 + 0.2 - carrier_v * (t - mid), y + y_gap) for t in ts]
    return ts, cleaner, carrier


def test_a_moving_carrier_passing_a_moving_cleaner_counts_once():
    ts, cleaner, carrier = tracks()
    got = side_passes(ts, cleaner, carrier, [], DT)
    assert len(got) == 1
    assert got[0]["t"] == 3.0 and got[0]["d"] == pytest.approx(0.2)


def test_a_clean_yield_for_that_carrier_within_two_seconds_hides_the_pass():
    ts, cleaner, carrier = tracks()
    assert side_passes(ts, cleaner, carrier, [1.0], DT) == []  # 3.0 - 2.0
    assert len(side_passes(ts, cleaner, carrier, [0.9], DT)) == 1


def test_far_slow_or_outside_passes_do_not_count():
    assert side_passes(*tracks(y_gap=0.41), [], DT) == []
    assert side_passes(*tracks(carrier_v=0.02), [], DT) == []
    assert side_passes(*tracks(cleaner_v=0.0), [], DT) == []
    assert side_passes(*tracks(x0=0.6), [], DT) == []  # 운반 로봇 중심 x 0.8: 서쪽 바닥 밖
    assert side_passes(*tracks(y=0.1, y_gap=0.05), [], DT) == []  # y 0.15: 바닥 아래


def test_plateaus_are_one_minimum_and_ends_are_none():
    assert local_minima([3, 2, 1, 1, 1, 2]) == [2]
    assert local_minima([1, 2, 3]) == []
    assert local_minima([3, 2, 1]) == []
    assert local_minima([3, 1, 3, 1, 3]) == [1, 3]
    assert local_minima([2, 1, 1, 0.5, 2]) == [3]


# ---- 끝 코드 ----
def run(**kw):
    return {"finished": True, "stalled_at": None, "touch_ticks": 0, "guard_stops": 0, **kw}


def test_verdict_needs_every_run_finished_without_stall_or_touch():
    assert verdict([run(), run()])
    assert not verdict([run(), run(finished=False)])
    assert not verdict([run(stalled_at=120.0, finished=False)])
    assert not verdict([run(touch_ticks=1)])


def test_verdict_fails_when_the_world_stops_more_bodies_than_with_it_off():
    off = [run(guard_stops=1), run()]
    assert verdict([run(), run(guard_stops=1)], off)
    assert not verdict([run(guard_stops=1), run(guard_stops=1)], off)


def test_main_exit_code_follows_the_on_condition(monkeypatch, tmp_path):
    import clean_share_sweep as css

    def fake(args):
        cond, _, seed = args
        bad = cond == css.ON and seed == 2
        guard = 1 if cond == css.ON and seed == 3 else 0
        return {"condition": cond, "seed": seed, "overrides": {}, "finished": not bad,
                "stalled_at": 50.0 if bad else None, "t_end": 100.0, "orders_done": 6,
                "orders_total": 6, "lap_done": True,
                "counts": dict.fromkeys(css.COUNT_CODES, 0),
                "min_centre": {"pode1": 0.3}, "min_body_gap": {"pode1": 0.1},
                "touch_ticks": 0, "guard_stops": guard, "side_passes": 0, "wall_s": 1.0,
                "fingerprint": {"codes": "a", "full": "b"}}

    class Pool:
        def __init__(self, **_):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_):
            return False

        def map(self, f, tasks):
            return [fake(t) for t in tasks]

    monkeypatch.setattr(css, "ProcessPoolExecutor", Pool)
    monkeypatch.setattr(css, "map_line", lambda *_: "map")
    assert css.main(["--seeds", "1", "2", "--on", "clean_share=true"]) == 1
    assert css.main(["--seeds", "1", "--on", "clean_share=true"]) == 0
    assert css.main(["--seeds", "3", "--on", "clean_share=true"]) == 1  # 세계가 더 세웠다
    assert css.main(["-c", "off", "--seeds", "1", "2"]) == 0
    # 켬 판에 clean_share=true가 없으면 거절한다(다른 키만 바꾸면 실제로는 꺼진 판이다)
    with pytest.raises(SystemExit):
        css.main(["--seeds", "1", "--on", "clean_share_width_m=0.5"])
    with pytest.raises(SystemExit):
        css.main(["--seeds", "1", "--on", "clean_share=false"])
    # 꺼짐 지문 모드도 json을 쓴다
    out = tmp_path / "before.json"
    assert css.main(["--compare-baseline", "--seeds", "1", "2", "--json", str(out)]) == 0
    assert [r["seed"] for r in json.loads(out.read_text(encoding="utf-8"))["runs"]] == [1, 2]
    # 켬 판만 돌려 guard_stops 비교를 건너뛸 수 없다
    with pytest.raises(SystemExit):
        css.main(["-c", "on", "--seeds", "3", "--on", "clean_share=true"])


# ---- 지문 ----
def test_fingerprint_sees_order_time_and_detail():
    ev = [(0.1, "pode1", "ZONE_WAIT", "x"), (0.2, "pode3", "CLEAN_YIELD", "for pode1")]
    base = fingerprint(ev, 10.0)
    assert fingerprint(list(ev), 10.0) == base
    assert fingerprint(ev[::-1], 10.0)["codes"] != base["codes"]
    assert fingerprint(ev, 10.1)["codes"] != base["codes"]
    changed = [ev[0], (0.2, "pode3", "CLEAN_YIELD", "for pode2")]
    assert fingerprint(changed, 10.0)["codes"] == base["codes"]
    assert fingerprint(changed, 10.0)["full"] != base["full"]


def test_compare_lists_only_changed_seeds():
    old = {"runs": [{"seed": 1, "fingerprint": {"codes": "a"}},
                    {"seed": 2, "fingerprint": {"codes": "b"}}]}
    now = [{"seed": 1, "fingerprint": {"codes": "a"}}, {"seed": 2, "fingerprint": {"codes": "c"}}]
    assert compare(now, old) == ["seed 2: {'codes': 'b'} -> {'codes': 'c'}"]


def test_compare_counts_a_baseline_seed_that_was_not_run():
    old = {"runs": [{"seed": 1, "fingerprint": {"codes": "a"}},
                    {"seed": 2, "fingerprint": {"codes": "b"}}]}
    now = [{"seed": 1, "fingerprint": {"codes": "a"}}]
    assert compare(now, old) == ["seed 2: {'codes': 'b'} -> None"]
