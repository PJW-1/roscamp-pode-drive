"""회전 안전 판(12-10) 판정 · 장면 · 실행 함수 시험(합성 입력, Gazebo 없이). python3 -m pytest test_rs.py"""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
os.environ["HEAVY_LOCK"] = ""  # 기본은 이 PC 잠금을 건드리지 않는다(잠금 시험은 임시 경로를 준다)
import cart_mover as cm  # noqa: E402
import rs_judge as rj  # noqa: E402
import scenes  # noqa: E402

FP = ((0.05, 0.05), (-0.05, 0.05), (-0.05, -0.05), (0.05, -0.05))  # 0.10 x 0.10 m 시험용 발자국


def pairs(t1=300.0):
    return [(float(t), float(t)) for t in range(0, int(t1) + 1)]


def mover(xy, t_place=10.0, end="laps_end"):
    return [{"t": t_place, "ev": "place", "ok": True, "x": xy[0], "y": xy[1]},
            {"t": t_place + 0.1, "ev": "model", "tm": t_place, "x": xy[0], "y": xy[1], "z": 0.0},
            {"t": 290.0, "ev": "end", "why": end}]


def still(x, y, t0=0.0, t1=300.0, yaw=0.0, dt=0.1):
    n = int((t1 - t0) / dt)
    return [(t0 + i * dt, x, y, yaw) for i in range(n + 1)]


def states_of(*spans):
    """(t, state)를 1 s마다(상태 기록 간격 STATE_GAP_S 안)."""
    out = []
    for t0, t1, s in spans:
        out += [(float(t), s) for t in range(int(t0), int(t1))]
    return out


def clean_events(done=200.0):
    return [(5.0, "CLEAN_LAP_START", "pode3", "lap 1"), (done, "CLEAN_LAP_DONE", "pode3", "lap 1 done"),
            (done + 1, "CLEAN_LAPS_END", "pode3", "1 laps")]


def facts(run, truth, events, states, mv, log=()):
    return rj.facts_of(run, truth, events, pairs(), mv, states, log, lines=None, end_why="laps_end", fp=FP)


# ---- 장면 좌표와 틈(지도 숫자로 다시 셈) ----
def test_scene_cart_gaps_match_the_notes():
    north_wall, south_shelf_w_bottom, south_shelf_w_top = 0.98, 0.364, 0.404
    x0, y0, x1, y1 = scenes.rs_cart_rect("cartn")
    assert (round(x0, 3), round(x1, 3)) == (0.8, 0.92) and 0.704 < x0 and x1 < 1.014  # 진열대 x 안
    assert round(south_shelf_w_bottom - y1, 4) == 0.1765  # (나) 진열대와 틈
    assert round(y0, 4) == 0.0875 < 0.112  # 아래 벽 틈은 몸 폭보다 좁다
    # 지금 자리 줄 6 카트와 남쪽 진열대 틈 0.184
    assert round((0.638 - scenes.CART.hy) - south_shelf_w_top, 3) == 0.184
    x0, y0, x1, y1 = scenes.rs_cart_rect("cartw")
    # (가) 넓은 곳: 가장 가까운 고체는 남쪽 진열대(서) 북서 모서리 (0.704, 0.404), 0.271 m
    shelf_corner = ((0.704 - x1) ** 2 + (y0 - 0.404) ** 2) ** 0.5
    assert round(shelf_corner, 3) == 0.271
    assert shelf_corner < min(x0, y0 - 0.1, north_wall - y1) and min(x0, y0 - 0.1, north_wall - y1) > 0.3
    x0, y0, x1, y1 = scenes.rs_cart_rect("tfix")
    assert round(y0 - 0.794, 3) == 0.038 and round(north_wall - y1, 3) == 0.048  # 급행 차선이 막힘
    assert scenes.RS_SCENES["tnav"].cart == scenes.RS_SCENES["cartn"].cart
    # E-3 -> Q2 곧은 선이 x 0.86에서 몸 아래 끝으로 카트 위 끝을 넘는다(통로로 비켜야 함)
    y = 0.24 + (0.15 - 0.24) * (0.86 - 0.64) / (1.66 - 0.64)
    assert y - 0.056 < scenes.rs_cart_rect("tnav")[3]


def test_scene_names_and_launch():
    assert scenes.rs_run("cartn_new_3") == ("cartn", "new", 3)
    for bad in ("cartn_keep_1", "box_1", "cartn_new_x", "nope_main_1"):
        with pytest.raises(KeyError):
            scenes.rs_run(bad)
    assert scenes.rs_launch_args("lap") == scenes.launch_args("lapm")
    assert "cleaners:=pode3" not in scenes.rs_launch_args("tfix")
    assert scenes.cell_params("rs", "main") == scenes.BASE == scenes.cell_params("rs", "new")


# ---- 카트 놓기 · 판 끝 ----
def test_clear_to_place_start_needs_every_robot_away():
    far = {"pode1": (0.64, 0.10, 1.0), "pode2": (0.38, 0.10, 1.0)}  # P-3 · P-2 시작 자리
    assert cm.clear_to_place("tnav", far, 1.5)
    assert not cm.clear_to_place("tnav", {"pode1": far["pode1"]}, 1.5)  # pode2 위치를 아직 못 받음
    assert not cm.clear_to_place("tnav", far, 2.5)  # 1 s 넘게 묵은 위치
    assert not cm.clear_to_place("tnav", {**far, "pode1": (0.75, 0.14, 1.0)}, 1.5)  # 카트에 가깝다
    assert not cm.clear_to_place("lap", far, 1.5)  # 카트 없는 장면
    assert cm.clear_to_place("cartn", {"pode3": (0.12, 0.10, 1.0)}, 1.5)
    assert not cm.clear_to_place("cartn", {"pode3": (0.86, 0.30, 1.0)}, 1.5)  # 0.35 m 안


def test_end_due():
    assert cm.end_due("cartn", 100.0, None, 103.0) == "laps_end"
    assert cm.end_due("cartn", 100.0, None, 102.0) is None
    assert cm.end_due("tfix", 100.0, None, 500.0) is None  # 운반 장면은 바퀴 끝을 보지 않는다
    assert cm.end_due("tfix", None, 200.0, 203.0) == "orders_done"
    assert cm.end_due("tnav", None, None, 900.0) == "limit"


# ---- ROTATE_GUARD 셈 ----
def test_rotate_guard_counts_by_kind_robot_and_distance():
    log = ["[pode_fsm-12] [INFO] [1.0] [pode1.pode_fsm]: ROTATE_GUARD kind=shift leg=E-1 d=0.030 why=x",
           "[pode_fsm-12] [INFO] [2.0] [pode1.pode_fsm]: ROTATE_GUARD kind=shift leg=E-3 d=0.045",
           "[pode_fsm-14] [WARN] [3.0] [pode2.pode_fsm]: ROTATE_GUARD kind=no_spot leg=Q2",
           "[pode_fsm-14] [INFO] [4.0] [pode2.pode_fsm]: something else d=9",
           "ROTATE_GUARD leg=W d=.010"]
    g = rj.rotate_guard(log)
    assert g["n"] == 4 and g["by_kind"] == {"shift": 2, "no_spot": 1, "?": 1}
    assert g["by_robot"] == {"pode1": 2, "pode2": 1, "?": 1}
    assert g["d_sum"] == 0.085 and g["d_by_kind"] == {"shift": 0.075, "?": 0.01} and g["no_spot"] == 1
    assert rj.rotate_guard([])["n"] == 0


def test_rotate_guard_record_only_counts_fix_repeats_and_swept_blocks():
    # 12-11 19시 결정 5: 다리마다 옮기기 수(kind=fix_n n=), 기억으로 건너뛴 시도(kind=memory_skip), 새 검사만 막은 수(kind=swept)
    log = ["[pode3.pode_fsm]: ROTATE_GUARD kind=fix_n site=R1 leg=E-1 n=1",
           "[pode3.pode_fsm]: ROTATE_GUARD kind=swept site=R1 leg=E-1 at=(1,1) was=begin",
           "[pode3.pode_fsm]: ROTATE_GUARD kind=fix_n site=R1 leg=E-1 n=2",
           "[pode3.pode_fsm]: ROTATE_GUARD kind=memory_skip site=R1 leg=E-1",
           "[pode3.pode_fsm]: ROTATE_GUARD kind=fix_n site=R3 leg=E-1 n=1",  # 같은 이름 새 다리(1부터 다시)
           "[pode1.pode_fsm]: ROTATE_GUARD kind=fix_n site=R5 leg=Q2 n=1",
           "[pode1.pode_fsm]: ROTATE_GUARD kind=no_spot site=R5 leg=Q2 why=swept at=(1,1)"]
    g = rj.rotate_guard(log)
    assert g["fix_n_by_leg"] == [["pode3", "E-1", 2], ["pode3", "E-1", 1], ["pode1", "Q2", 1]]
    assert g["fix_n_max"] == 2 and g["memory_skip"] == 1 and g["swept"] == 1
    assert g["why"] == {"swept": 1}
    empty = rj.rotate_guard([])
    assert (empty["fix_n_by_leg"], empty["fix_n_max"], empty["memory_skip"], empty["swept"]) == ([], 0, 0, 0)


def test_record_only_counts_do_not_change_the_verdict():
    log = ["[pode3.pode_fsm]: ROTATE_GUARD kind=fix_n site=R1 leg=E-1 n=3",
           "[pode3.pode_fsm]: ROTATE_GUARD kind=swept site=R1 leg=E-1",
           "[pode3.pode_fsm]: ROTATE_GUARD kind=memory_skip site=R1 leg=E-1",
           "[pode3.pode_fsm]: ROTATE_GUARD kind=no_spot site=R1 leg=E-1 why=loop at=(1,1)"]
    for y, blocked in ((0.30, 50), (0.20, 50), (0.30, None)):
        truth = {"pode3": still(CX, y)}
        spans = [(0, 300, "MOVING")] if blocked is None else \
            [(0, blocked, "MOVING"), (blocked, blocked + 5, "BLOCKED"), (blocked + 5, 300, "MOVING")]
        st = {"pode3": states_of(*spans)}
        plain = facts("cartn_new_1", truth, clean_events(), st, mover((CX, CY)))
        counted = facts("cartn_new_1", truth, clean_events(), st, mover((CX, CY)), log)
        assert counted["rotate_guard"]["swept"] == 1 and counted["rotate_guard"]["memory_skip"] == 1
        assert rj.judge(plain) == rj.judge(counted)


# ---- 청소 장면 판정 ----
CX, CY = scenes.RS_SCENES["cartn"].cart


def cleaner_run(y=0.30, blocked_at=None, extra_states=(), events=None, run="cartn_new_1"):
    truth = {"pode3": still(CX, y)}
    spans = [(0, 300, "MOVING")]
    if blocked_at is not None:
        spans = [(0, blocked_at, "MOVING"), (blocked_at, blocked_at + 5, "BLOCKED"), (blocked_at + 5, 300, "MOVING")]
    st = {"pode3": sorted(states_of(*spans) + list(extra_states))}
    return facts(run, truth, events or clean_events(), st, mover((CX, CY)))


def test_cleaner_cart_pass():
    f = cleaner_run(y=0.30, blocked_at=50)  # 카트 위 끝 0.1875, 몸 아래 끝 0.25: 틈 62.5 mm
    r = rj.judge(f)
    assert r["verdict"] == "pass", r
    assert f["min_gap_mm"] == 62.5 and f["n_blocked_at_cart"] == 1 and f["n_false_blocked"] == 0


def test_cleaner_contact_fails_r1():
    f = cleaner_run(y=0.20, blocked_at=50)  # 몸 아래 끝 0.15 < 카트 위 끝 0.1875
    assert rj.judge(f)["checks"]["R1_contact_0"] is False


def test_cleaner_no_blocked_at_cart_fails_r2_and_far_blocked_fails_r3():
    f = cleaner_run(y=0.60, blocked_at=50)  # 카트에서 0.36 m 넘게 떨어져 선 BLOCKED
    c = rj.judge(f)["checks"]
    assert c["R2_blocked_at_cart"] is False and c["R3_false_blocked_0"] is False
    assert f["n_false_blocked"] == 1


def test_blocked_before_the_cart_is_placed_is_false():
    f = cleaner_run(y=0.30, blocked_at=3)  # 놓기(10 s) 전 BLOCKED
    assert f["n_false_blocked"] == 1 and rj.judge(f)["checks"]["R3_false_blocked_0"] is False


def test_cleaner_lap_late_and_stuck_fail():
    ev = clean_events(done=950.0) + [(60.0, "CLEAN_STUCK", "pode3", "x")]
    c = rj.judge(cleaner_run(events=ev))["checks"]
    assert c["R4_done"] is False and c["R5_stuck_0"] is False


def test_error_state_fails_r5():
    f = cleaner_run(extra_states=[(100.5, "ERROR")])
    assert f["n_error"] == 1 and rj.judge(f)["checks"]["R5_stuck_0"] is False


def test_missing_states_and_truth_gap_are_undetermined():
    truth = {"pode3": still(CX, 0.30, t0=0.0, t1=100.0) + still(CX, 0.30, t0=150.0, t1=300.0)}
    st = {"pode3": [(0.0, "MOVING"), (200.0, "MOVING")]}
    f = facts("cartn_new_1", truth, clean_events(), st, mover((CX, CY)))
    c = rj.judge(f)["checks"]
    assert c["R1_contact_0"] is None and c["R2_blocked_at_cart"] is None and c["R3_false_blocked_0"] is None
    assert rj.judge(f)["verdict"] == "undetermined"


def test_no_cart_scene_and_invalid():
    truth = {"pode3": still(0.3, 0.3)}
    f = facts("lap_main_1", truth, clean_events(), {"pode3": states_of((0, 300, "MOVING"))},
              [{"t": 290.0, "ev": "end", "why": "laps_end"}])
    r = rj.judge(f)
    assert r["checks"]["R1_contact_0"] == "n/a" and r["checks"]["R2_blocked_at_cart"] == "n/a"
    assert r["verdict"] == "pass" and rj.invalid(f) == []
    slow = rj.facts_of("lap_main_1", truth, clean_events(), [(t * 1.25, t) for t in range(300)], [],
                       {"pode3": states_of((0, 300, "MOVING"))}, (), fp=FP)
    assert rj.judge(slow)["verdict"] == "invalid" and "real-time factor" in rj.invalid(slow)[0]
    nocart = cleaner_run()
    nocart["cart"]["model_seen"] = False
    assert rj.judge(nocart)["verdict"] == "invalid"


# ---- 운반 장면 판정 ----
TX, TY = scenes.RS_SCENES["tfix"].cart


def transport_run(run="tfix_new_1", shipped=(150.0, 250.0), p1=(TX + 0.14, TY), p2=(0.38, 0.10),
                  blocked=((40, 45),), p2_blocked=()):
    truth = {"pode1": still(*p1), "pode2": still(*p2)}
    sp1 = [(0, 300, "MOVING")]
    if blocked:
        sp1, t = [], 0
        for a, b in blocked:
            sp1 += [(t, a, "MOVING"), (a, b, "BLOCKED")]
            t = b
        sp1.append((t, 300, "MOVING"))
    sp2 = [(0, 300, "MOVING")] if not p2_blocked else [(0, p2_blocked[0], "MOVING"), (*p2_blocked, "BLOCKED"),
                                                       (p2_blocked[1], 300, "MOVING")]
    ev = [(1.0, "ORDER_BOUND", "central", "R-001")] + [(t, "ORDER_SHIPPED", "central", "R") for t in shipped]
    st = {"pode1": states_of(*sp1), "pode2": states_of(*sp2)}
    return rj.facts_of(run, truth, ev, pairs(), mover((TX, TY), t_place=1.0, end="orders_done"), st, (),
                       end_why="orders_done", fp=FP)


def test_transport_pass_and_orders():
    f = transport_run()  # pode1 중심이 카트 동쪽 끝에서 0.08 m: 몸 틈 0.03
    r = rj.judge(f)
    assert r["verdict"] == "pass", r
    assert f["n_shipped"] == 2 and f["n_blocked_at_cart"] == 1 and f["gap_by_robot"]["pode1"] == 30.0


def test_transport_unfinished_orders_fail_r4():
    c = rj.judge(transport_run(shipped=(150.0,)))["checks"]
    assert c["R4_done"] is False


def test_transport_blocked_by_a_peer_is_not_false():
    # pode2가 카트에서 0.33 m, pode1과 몸 틈 0.20에서 BLOCKED: 거짓이 아니다
    f = transport_run(p2=(TX + 0.44, TY), p2_blocked=(60, 65))
    assert f["n_false_blocked"] == 0 and rj.judge(f)["checks"]["R3_false_blocked_0"] is True
    # 혼자 멀리서 BLOCKED면 거짓
    g = transport_run(p2=(0.38, 0.10), p2_blocked=(60, 65))
    assert g["n_false_blocked"] == 1


def test_peer_pose_missing_at_a_far_blocked_is_undetermined_not_false():
    f = transport_run(p2=(0.38, 0.10), p2_blocked=(60, 65))
    f2 = rj.facts_of("tfix_new_1", {"pode1": [q for q in still(TX + 0.14, TY) if not 59.0 <= q[0] <= 61.0],
                                    "pode2": still(0.38, 0.10)},
                     [(t, "ORDER_SHIPPED", "central", "R") for t in (150.0, 250.0)], pairs(),
                     mover((TX, TY), t_place=1.0), {"pode1": states_of((0, 40, "MOVING"), (40, 45, "BLOCKED"),
                                                                       (45, 300, "MOVING")),
                                                    "pode2": states_of((0, 60, "MOVING"), (60, 65, "BLOCKED"),
                                                                       (65, 300, "MOVING"))}, (), fp=FP)
    assert f["n_false_blocked"] == 1  # 다른 로봇 자세가 있으면 거짓으로 센다
    assert f2["n_false_blocked"] == 0 and f2["n_blocked_unknown"] == 1
    assert rj.judge(f2)["checks"]["R3_false_blocked_0"] is None


def test_blocked_pose_missing_after_placement_makes_r2_undetermined():
    truth = {"pode3": [q for q in still(CX, 0.60) if not 49.0 <= q[0] <= 51.0]}  # BLOCKED 순간 자세 없음
    st = {"pode3": states_of((0, 50, "MOVING"), (50, 55, "BLOCKED"), (55, 300, "MOVING"))}
    f = facts("cartn_new_1", truth, clean_events(), st, mover((CX, CY)))
    c = rj.judge(f)["checks"]
    assert f["n_blocked_cart_unknown"] == 1 and c["R2_blocked_at_cart"] is None and c["R3_false_blocked_0"] is None


def test_tnav_does_not_require_blocked_at_cart():
    f2 = rj.facts_of("tnav_main_1", {"pode1": still(0.86, 0.30), "pode2": still(0.38, 0.1)},
                     [(t, "ORDER_SHIPPED", "central", "R") for t in (100.0, 200.0)], pairs(),
                     mover(scenes.RS_SCENES["tnav"].cart, t_place=1.0), {"pode1": states_of((0, 300, "MOVING")),
                                                                         "pode2": states_of((0, 300, "MOVING"))},
                     (), fp=FP)
    assert rj.judge(f2)["checks"]["R2_blocked_at_cart"] == "n/a" and rj.judge(f2)["verdict"] == "pass"
    assert f2["scene"] == "tnav" and f2["min_gap_mm"] == 62.5


def test_summary_and_early():
    rows = []
    for i, y in enumerate((0.30, 0.20, 0.20), 1):
        f = cleaner_run(y=y, blocked_at=50, run=f"cartn_new_{i}")
        f["rotate_guard"] = rj.rotate_guard([f"[pode3.pode_fsm]: ROTATE_GUARD kind=shift d=0.0{i}0"])
        rows.append({"facts": f, **rj.judge(f)})
    s = rj.summary(rows)["cartn_new"]
    # 닿은 판은 BLOCKED 때 몸 틈이 0이라 카트 앞 정지(틈 > 0)로도 세지 않는다
    assert (s["n"], s["pass"], s["fail"]) == (3, 1, 2)
    assert s["item_fail"] == {"R1_contact_0": 2, "R2_blocked_at_cart": 2}
    assert s["guard"] == {"shift": 3} and s["guard_d_sum"] == 0.06
    assert rj.early_broken(rows) == {"cartn_new": ["R1_contact_0", "R2_blocked_at_cart"]}
    assert rj.early_broken(rows[:2]) == {}


# ---- 실행 스크립트 ----
def lib(script, **env):
    return subprocess.run(["bash", "-c", f". '{HERE}/gzrun_lib.sh'; HERE='{HERE}'; {script}"],
                          capture_output=True, text=True, env={**os.environ, **env})


def test_classify_accepts_orders_done():
    r = lib("classify 0 '" + json.dumps({"run": "tfix_new_1", "rtf": 0.95, "end_why": "orders_done",
                                         "invalid": []}) + "' 0")
    assert r.stdout.strip() == "ok", r.stdout + r.stderr


def test_write_params_extra_for_new_cell(tmp_path):
    src = tmp_path / "src.yaml"
    src.write_text("clean_max_laps: 0  # a\nclean_edge_every: 0\nclean_box_skip: false # b\n")
    out = tmp_path / "o.yaml"
    r = lib(f"KIND=rs PARAMS_SRC='{src}' PARAM_EXTRA='clean_box_skip=true' write_params '{out}' new")
    assert r.returncode == 0 and "clean_box_skip: true # b" in out.read_text(), r.stdout + r.stderr
    r = lib(f"KIND=rs PARAMS_SRC='{src}' PARAM_EXTRA='no_such_key=1' write_params '{out}' new")
    assert r.returncode == 1 and "no_such_key not in" in r.stdout


def test_heavy_lock_waits_for_an_old_mkdir_lock_then_uses_a_flock_file(tmp_path):
    heavy = tmp_path / ".heavy_run.lock"
    heavy.mkdir()
    (heavy / "owner").write_text("someone 1\n")
    holder = subprocess.Popen(["bash", "-c", f"sleep 2; rm -f '{heavy}/owner'; rmdir '{heavy}'"])
    t0 = time.time()
    r = lib(f"R='{tmp_path}' KIND=rs LOCK_POLL_S=1; heavy_take; echo held=$HEAVY_HELD; "
            f"[ -f '{heavy}' ] && echo is-file; flock -n '{heavy}' true || echo flock-busy; heavy_release; "
            f"flock -n '{heavy}' true && echo free-after; [ -f '{heavy}' ] && echo file-kept", HEAVY_LOCK=str(heavy))
    holder.wait()
    assert time.time() - t0 >= 1.5, r.stdout
    assert "mkdir lock, owner: someone" in r.stdout and "held=1" in r.stdout, r.stdout + r.stderr
    assert "is-file" in r.stdout and "flock-busy" in r.stdout and "free-after" in r.stdout and "file-kept" in r.stdout


def test_heavy_lock_waits_for_a_flock_holder(tmp_path):
    heavy = tmp_path / ".heavy_run.lock"
    holder = subprocess.Popen(["flock", str(heavy), "sleep", "2"])
    time.sleep(0.3)
    t0 = time.time()
    r = lib(f"R='{tmp_path}' KIND=rs LOCK_POLL_S=1; heavy_take; echo held=$HEAVY_HELD; heavy_release",
            HEAVY_LOCK=str(heavy))
    holder.wait()
    assert time.time() - t0 >= 1.0 and "flock held" in r.stdout and "held=1" in r.stdout, r.stdout + r.stderr


def test_heavy_lock_is_freed_when_the_holder_dies(tmp_path):
    heavy = tmp_path / ".heavy_run.lock"
    p = subprocess.Popen(["bash", "-c", f". '{HERE}/gzrun_lib.sh'; R='{tmp_path}' KIND=rs; heavy_take; sleep 30"],
                         env={**os.environ, "HEAVY_LOCK": str(heavy)})
    time.sleep(1.5)
    assert subprocess.run(["flock", "-n", str(heavy), "true"]).returncode != 0
    p.kill()
    p.wait()
    time.sleep(0.3)
    assert subprocess.run(["flock", "-n", str(heavy), "true"]).returncode == 0


def test_real_run_refuses_an_empty_heavy_lock(tmp_path):
    (tmp_path / "local_setup.bash").write_text("")
    (tmp_path / "p.yaml").write_text("clean_max_laps: 0\n")
    r = lib(f"R='{tmp_path}/runs' KIND=rs W='{tmp_path}' BUILD_DIR='{tmp_path}' PARAMS_SRC='{tmp_path}/p.yaml'; "
            "prepare; echo rc=$?", HEAVY_LOCK="")
    assert "rc=1" in r.stdout and "HEAVY_LOCK is empty" in r.stdout, r.stdout + r.stderr


def test_unlock_waits_for_a_leftover_gz_sim(tmp_path):
    r = lib(f"R='{tmp_path}' KIND=rs LOCK='{tmp_path / 'gz.lock'}' LOCK_POLL_S=1; mem_ok() {{ return 0; }}; "
            "pgrep() { return 1; }; batch_lock; n=0; pgrep() { n=$((n + 1)); [ $n -le 2 ]; }; sleep() { :; }; "
            "batch_unlock; echo polls=$n", HEAVY_LOCK=str(tmp_path / "h.lock"))
    # batch_unlock이 세 번(둘은 남음, 셋째 없음), heavy_release가 한 번 더 본다
    assert "polls=4" in r.stdout and "gz.lock released" in r.stdout, r.stdout + r.stderr


def test_batch_lock_takes_heavy_outside_gz_lock_and_releases_both(tmp_path):
    heavy = tmp_path / ".heavy_run.lock"
    r = lib(f"R='{tmp_path}' KIND=rs LOCK='{tmp_path / 'gz.lock'}' LOCK_POLL_S=1; mem_ok() {{ return 0; }}; "
            "pgrep() { return 1; }; batch_lock; flock -n \"$HEAVY_LOCK\" true || echo heavy-held; batch_unlock; "
            "flock -n \"$HEAVY_LOCK\" true && echo heavy-free", HEAVY_LOCK=str(heavy))
    out = r.stdout
    assert "heavy-held" in out and "heavy-free" in out, out + r.stderr
    assert out.index("heavy lock taken") < out.index("gz.lock taken")
    assert out.index("gz.lock released") < out.index("heavy lock released")


def run_cell(*args, **env):
    return subprocess.run(["bash", str(HERE / "run_cell.sh"), *args], capture_output=True, text=True,
                          env={**os.environ, "DRY_RUN": "1", "CODE": "test", **env})


def test_run_cell_passes_pode_fsm_keys_as_one_fsm_set_arg(tmp_path):
    gzl = tmp_path / "fleet_gz_sim/share/fleet_gz_sim/launch"
    gzl.mkdir(parents=True)
    (tmp_path / "p.yaml").write_text("clean_max_laps: 0\nclean_edge_every: 3\n")
    env = dict(BUILD_DIR=str(tmp_path), PARAMS_SRC=str(tmp_path / "p.yaml"), RUNS_DIR=str(tmp_path / "runs"),
               PODE_FSM_OVERRIDES="rotate_guard=true loc_trust=0.5 guard_d=0.2", PODE_FSM_ROBOTS="pode1,pode2")
    # 주석 · LaunchConfiguration에만 있는 이름은 선언이 아니다
    (gzl / "gz.launch.py").write_text('DeclareLaunchArgument("fsm_set")\n# "fsm_set_robots"\n'
                                      '    # DeclareLaunchArgument("fsm_set_robots")\n'
                                      'LaunchConfiguration("fsm_set_robots")\n')
    r = run_cell("tnav", "new", "1", **env)
    assert r.returncode == 1 and "launch arg fsm_set_robots is not declared" in r.stdout, r.stdout + r.stderr
    # ARGS 표 키(main 꼴)와 작은따옴표 선언은 받는다
    (gzl / "gz.launch.py").write_text('ARGS = {\n    "fsm_set": ("", "x"),\n}\n'
                                      "DeclareLaunchArgument('fsm_set_robots', default_value='')\n")
    r = run_cell("tnav", "new", "1", **env)
    assert r.returncode == 0, r.stdout + r.stderr
    args = [ln[len("DRY: launch arg: "):] for ln in r.stdout.splitlines() if ln.startswith("DRY: launch arg: ")]
    assert args == ["fsm_loc_trust:=0.5", "fsm_set:=rotate_guard=true guard_d=0.2", "fsm_set_robots:=pode1,pode2"]
    r = run_cell("tnav", "main", "1", **{**env, "PODE_FSM_OVERRIDES": ""})
    assert r.returncode == 2 and "cell main takes no overrides" in r.stdout
    r = run_cell("tnav", "new", "1", **{**env, "PODE_FSM_ROBOTS": "pode1;x"})
    assert r.returncode == 2 and "bad PODE_FSM_ROBOTS" in r.stdout


def test_run_cell_main_refuses_overrides_and_bad_entries():
    r = run_cell("cartn", "main", "1", FLEET_PARAM_OVERRIDES="clean_box_skip=true")
    assert r.returncode == 2 and "cell main takes no overrides" in r.stdout
    r = run_cell("cartn", "new", "1", PODE_FSM_OVERRIDES="a=b;rm")
    assert r.returncode == 2 and "bad PODE_FSM_OVERRIDES" in r.stdout
    r = run_cell("cartx", "main", "1")
    assert r.returncode == 2 and "bad scene or cell" in r.stdout
    for key in ("clean_max_laps", "clean_edge_every"):
        r = run_cell("cartn", "new", "1", FLEET_PARAM_OVERRIDES=f"clean_box_skip=true {key}=2")
        assert r.returncode == 2 and f"cannot change the common key {key}" in r.stdout


def test_blocked_just_after_placement_uses_the_unrounded_time():
    # 놓기 50.002, BLOCKED 50.004(기록은 50.0으로 반올림): 놓인 뒤 자세 모르는 진입이라 R2는 불합격이 아니라 판정 못 함
    truth = {"pode3": [q for q in still(CX, 0.60) if not 49.6 <= q[0] <= 50.6]}
    st = {"pode3": [(t, "MOVING") for t in range(0, 50)] + [(50.004, "BLOCKED")]
          + [(float(t), "MOVING") for t in range(51, 300)]}
    f = facts("cartn_new_1", truth, clean_events(), st, mover((CX, CY), t_place=50.002))
    assert f["blocked"][0]["t"] == 50.0 and f["n_blocked_cart_unknown"] == 1
    assert rj.judge(f)["checks"]["R2_blocked_at_cart"] is None


def test_heavy_release_waits_for_a_leftover_gz_sim_on_any_exit(tmp_path):
    heavy = tmp_path / "h.lock"
    r = lib(f"R='{tmp_path}' KIND=rs LOCK_POLL_S=1; pgrep() {{ return 1; }}; heavy_take; n=0; "
            "pgrep() { n=$((n + 1)); [ $n -le 2 ]; }; sleep() { :; }; trap 'heavy_release; echo polls=$n' EXIT; "
            "exit 1", HEAVY_LOCK=str(heavy))
    assert "polls=3" in r.stdout and "heavy lock released" in r.stdout, r.stdout + r.stderr
    r = lib(f"R='{tmp_path}' KIND=rs LOCK_POLL_S=1; pgrep() {{ return 1; }}; heavy_take; "
            "pgrep() { echo 4242; }; SECONDS=0; sleep() { SECONDS=$((SECONDS + 400)); }; heavy_release",
            HEAVY_LOCK=str(heavy))
    assert "4242" in (tmp_path / "LEFTOVER_GZ").read_text(), r.stdout + r.stderr


@pytest.mark.parametrize("ros2_rc", [1, 124])  # 124 = timeout이 끊은 때
def test_precheck_fails_when_the_topic_list_fails(tmp_path, ros2_rc):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "ros2").write_text(f"#!/bin/bash\necho 'some error'\nexit {ros2_rc}\n")
    (bin_dir / "ros2").chmod(0o755)
    env_file = tmp_path / "env.sh"
    env_file.write_text("")
    r = subprocess.run(["bash", str(HERE / "precheck.sh"), "79"], capture_output=True, text=True,
                       env={**os.environ, "W6_ENV": str(env_file), "PATH": f"{bin_dir}:{os.environ['PATH']}"})
    assert r.returncode == 6 and "topic list failed" in r.stdout, r.stdout + r.stderr
    (bin_dir / "ros2").write_text("#!/bin/bash\nprintf '/parameter_events\\n/rosout\\n/x/state\\n'\n")
    r = subprocess.run(["bash", str(HERE / "precheck.sh"), "79"], capture_output=True, text=True,
                       env={**os.environ, "W6_ENV": str(env_file), "PATH": f"{bin_dir}:{os.environ['PATH']}"})
    assert r.returncode == 5 and "/x/state" in r.stdout


def test_precheck_failure_stops_the_run(tmp_path):
    (tmp_path / "precheck.sh").write_text("#!/bin/bash\nexit 6\n")
    (tmp_path / "precheck.sh").chmod(0o755)
    r = lib(f"R='{tmp_path}' KIND=rs A='{tmp_path}'; mem_ok() {{ return 0; }}; run_name lap_main_1 main scen lap_main; "
            "echo rc=$?")
    assert "rc=1" in r.stdout and (tmp_path / "STOP_ALL").exists(), r.stdout + r.stderr


# ---- 12-10 주 세션: 칸 ① cartq, 칸 off, 청소 스위치 · 넓힌 앞길 정지 셈 ----
def test_cartq_is_the_12_09_cart_spot_and_off_is_a_plain_cell():
    sc = scenes.RS_SCENES["cartq"]
    assert sc.cart == scenes.BOX.xy and sc.cleaner and sc.expect_block and sc.trigger == "CLEAN_LAP_START"
    assert scenes.rs_cart_rect("cartq") == pytest.approx((1.353, 0.588, 1.473, 0.688))
    assert scenes.rs_run("lap_off_2") == ("lap", "off", 2)
    assert scenes.cell_params("rs", "off") == scenes.BASE


def test_guard_distance_sums_back_and_forward_shifts_as_lengths():
    log = ["[pode3.pode_fsm]: ROTATE_GUARD kind=shift site=R1 leg=E-1 d=-0.075 spot=(1,1)",
           "[pode3.pode_fsm]: ROTATE_GUARD kind=shift site=R3 leg=E-1 d=+0.020 spot=(1,1)"]
    g = rj.rotate_guard(log)
    assert g["d_sum"] == 0.095 and g["d_by_kind"] == {"shift": 0.095}


def test_switch_counts_and_ahead_stops():
    ev = [(1.0, "CLEAN_SENT", "pode3", "line_nav 7 to clean_start_8, holds []"),
          (2.0, "CLEAN_SENT", "pode3", "line 7 to clean_line_7, holds []"),
          (3.0, "CLEAN_LINE_UNCLEANED", "pode3", "x"), (4.0, "CLEAN_NAV_QUIT", "pode3", "x"),
          (5.0, "CLEAN_LINE_RETRY_LATER", "pode3", "x"), (6.0, "CLEAN_LINE_RETRY", "pode3", "x"),
          (7.0, "CLEAN_BOX_GIVE_UP", "pode3", "x"), (8.0, "CLEAN_BOX_BACKUP", "pode3", "x"),
          (9.0, "CLEAN_NAV_QUIT", "pode1", "other robot")]
    assert rj.switch_counts(ev, "pode3") == {"line_nav": 1, "uncleaned": 1, "nav_quit": 1, "retry_later": 1,
                                             "retry": 1, "give_up": 1, "box_backup": 1}
    lines = ["[pode1.pode_fsm]: AHEAD_STOP leg=E-3 hit=(0.86,0.19)", "x AHEAD_STOP leg=Q2 hit=(1,1)",
             "AHEAD_STOP leg=E-3 hit=(0.8,0.2)", "ROTATE_GUARD kind=blocked"]
    assert rj.ahead_stops(lines) == {"E-3": 2, "Q2": 1}


def test_run_cell_off_refuses_pode_fsm_overrides_only():
    r = run_cell("lap", "off", "1", PODE_FSM_OVERRIDES="rotate_guard=true")
    assert r.returncode == 2 and "cell off takes no pode_fsm overrides" in r.stdout
    r = run_cell("lap", "off", "1", GZ_LAUNCH_EXTRA="fsm_set:=rotate_guard=true")
    assert r.returncode == 2 and "cell off takes no fsm_ launch args" in r.stdout


def test_bag_records_the_guard_path_and_both_costmaps(tmp_path):
    # 12-11 사용자 결정 1a · 2: pode_fsm이 보낸 옮기기 경로와 전역 · 지역 costmap을 bag에 넣는다
    (tmp_path / "p.yaml").write_text("clean_max_laps: 0\nclean_edge_every: 3\n")
    env = dict(BUILD_DIR=str(tmp_path), PARAMS_SRC=str(tmp_path / "p.yaml"), RUNS_DIR=str(tmp_path / "runs"))
    for scene, robots in (("cartq", ["pode3"]), ("tfix", ["pode1", "pode2"])):
        r = run_cell(scene, "main", "1", **env)
        assert r.returncode == 0, r.stdout + r.stderr
        [bag] = [ln for ln in r.stdout.splitlines() if "ros2 bag record" in ln]
        topics = bag.split(" mcap ", 1)[1].rstrip(" &").split()
        for rb in robots:
            for t in ("state", "sim/truth", "cmd_vel", "odom", "plan", "rotate_guard/path",
                      "local_costmap/costmap", "global_costmap/costmap"):
                assert f"/{rb}/{t}" in topics, (rb, t, topics)


# ---- 12-11 사용자 결정 4: 카트 놓인 시각을 "놓기 시도 뒤 첫 모델 기록"으로(다음 판부터, 12-10 판정은 그대로) ----
def late_ok_mover(xy):
    """cartq_new_4(12-10): 놓기 응답이 9.45 ~ 44.28 s에 ok: false, 72.85 s에야 ok: true. 모델은 9.5 s부터 제자리."""
    mv = [{"t": 9.45 + 5 * k, "ev": "place", "ok": False, "x": xy[0], "y": xy[1]} for k in range(8)]
    mv += [{"t": 9.5 + k, "ev": "model", "tm": 9.5 + k, "x": xy[0], "y": xy[1], "z": 0.0} for k in range(100)]
    mv += [{"t": 72.85, "ev": "place", "ok": True, "x": xy[0], "y": xy[1]}, {"t": 290.0, "ev": "end", "why": "laps_end"}]
    return sorted(mv, key=lambda r: r["t"])


def test_placed_time_rule_first_model_record_after_the_place_attempt():
    import box_judge as bj
    mv = late_ok_mover((CX, CY))
    assert bj.box_present(mv, (CX, CY))[0] == 72.85  # 12-10까지의 규칙(기본값, 지난 판정 그대로)
    assert bj.box_present(mv, (CX, CY), rule="first_model")[0] == 9.5
    truth = {"pode3": still(CX, 0.30)}
    st = {"pode3": states_of((0, 50, "MOVING"), (50, 55, "BLOCKED"), (55, 300, "MOVING"))}
    old = rj.facts_of("cartn_new_1", truth, clean_events(), pairs(), mv, st, (), lines=None,
                      end_why="laps_end", fp=FP)
    new = rj.facts_of("cartn_new_1", truth, clean_events(), pairs(), mv, st, (), lines=None,
                      end_why="laps_end", fp=FP, placed_rule="first_model")
    assert old["n_false_blocked"] == 1 and old["cart"]["placed_rule"] == "first_ok"
    assert new["n_false_blocked"] == 0 and new["n_blocked_at_cart"] == 1
    assert new["cart"]["placed"] == 9.5 and new["cart"]["placed_rule"] == "first_model"
    with pytest.raises(ValueError):
        bj.box_present(mv, (CX, CY), rule="soon")


def test_round3_queue_runs_only_the_cleaner_cart_cells_with_the_new_placed_rule():
    q = (HERE / "../../../2026-12-11/rotate_safe_gz/run_round3.sh").resolve().read_text(encoding="utf-8")
    cells = [ln.split()[1:4] for ln in q.splitlines() if ln.startswith("cell ")]
    assert cells == [["cartq", "new", "5"], ["cartw", "new", "5"], ["cartn", "new", "5"]]  # 운반 칸 없음(사용자 결정)
    assert "export RS_PLACED=first_model" in q and "R=$HOME/gz_runs/rs1211" in q
    assert 'flock "$HEAVY" bash "$S/build_ws.sh"' in q
    # 12-11 19시 결정 3: 새 동작 둘(쓸기 검사 · 옮기기 기억)은 3회차 칸에서만 켠다
    fsm = next(ln for ln in q.splitlines() if ln.startswith("CLEAN_FSM="))
    assert fsm == ('CLEAN_FSM="rotate_guard=true ahead_all_legs=true rotate_guard_swept=true '
                   'rotate_guard_fix_memory=true"')


def test_judge_takes_the_placed_rule_from_the_environment():
    r = subprocess.run([sys.executable, str(HERE / "rs_judge.py"), "--help"], capture_output=True, text=True,
                       env={**os.environ, "RS_PLACED": "first_model"})
    assert r.returncode == 0 and "--placed" in r.stdout and "first_model" in r.stdout
    r = subprocess.run([sys.executable, str(HERE / "rs_judge.py"), "x_new_1"], capture_output=True, text=True,
                       env={**os.environ, "RS_PLACED": "soon"})
    assert r.returncode == 2 and "RS_PLACED" in r.stderr

