"""판정 도구 · 실행 스크립트 함수 시험(합성 입력, Gazebo 없이). python3 -m pytest test_judges.py"""
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
# 시험은 이 PC의 무거운 작업 잠금(gzrun_lib HEAVY_LOCK)을 건드리지 않는다(12-10 집 PC로 옮기며 더함)
os.environ["HEAVY_LOCK"] = ""
import box_judge as bj  # noqa: E402
import end_watch  # noqa: E402
import gz_common as gc  # noqa: E402
import narrow_judge as nj  # noqa: E402
import scenes  # noqa: E402

# 시험용 발자국: 0.10 x 0.10 m 정사각형(fleet_core 없이)
FP = ((0.05, 0.05), (-0.05, 0.05), (-0.05, -0.05), (0.05, -0.05))
C = "pode3"
BX, BY = scenes.BOX.xy


def pairs(t1=200.0, rate=1.0):
    return [(t / rate, t) for t in range(0, int(t1) + 1)]


def line_ev(t, k):
    return (t, "CLEAN_SENT", C, f"line {k} to Q2, holds ['Q2']")


def unc(t, k):
    return (t, "CLEAN_LINE_UNCLEANED", C,
            f"line {k} (1.200, 0.638)-(1.900, 0.638), 0.45 m left uncleaned: blocked 5 s, box at ({BX:.3f}, {BY:.3f})")


def lap_done(t, extra=""):
    return (t, "CLEAN_LAP_DONE", C, f"lap 1 in {t:.1f} s: 13/14 lines, 0 deferrals, skipped [], 0 gaps, "
                                    f"covered 0.912 of the clean grid, at P-1{extra}")


def mover(err=0.0, place=True):
    rows = [{"t": 1.0, "ev": "trigger", "code": "CLEAN_LAP_START"}]
    if place:
        rows += [{"t": 2.0, "ev": "place", "ok": True, "x": BX, "y": BY},
                 {"t": 2.1, "ev": "model", "tm": 2.1, "x": BX + err, "y": BY, "z": 0.125}]
    return rows


def far_truth(t1=200):
    return {C: [(float(t), 0.3, 0.3, 0.0) for t in range(t1 + 1)]}


def box_events(t_done=150.0, resend=False, stuck=False, new=True):
    ev = [(1.0, "CLEAN_LAP_START", C, "lap 1 from P-1"), line_ev(10, 6),
          (30.0, "BLOCKED_WAIT", C, "stands before something on the way to Q2")]
    if new:
        ev += [unc(35.0, 6), (35.0, "CLEAN_BOX_BACKUP", C,
                              f"backs up 0.05 m from the box at ({BX:.3f}, {BY:.3f}) to (1.300, 0.638)")]
    ev.append(line_ev(40, 7))
    if resend:
        ev.append(line_ev(60, 6))
    if stuck:
        ev.append((70.0, "CLEAN_STUCK", C, "cannot back off the edge"))
    ev += [lap_done(t_done, ", uncleaned [6]" if new else ""),
           (t_done, "CLEAN_LAPS_END", C, "1 laps done, stays at P-1")]
    return ev


def box_facts(**kw):
    truth = kw.pop("truth", far_truth())
    ev = kw.pop("events", None) or box_events(**{k: kw.pop(k) for k in list(kw) if k in
                                                ("t_done", "resend", "stuck", "new")})
    return bj.facts_of("box_1", truth, ev, kw.pop("pairs", pairs()), kw.pop("mover", mover()), fp=FP,
                       end_why="laps_end")


# ---- 상자 판 ----
def test_box_pass_with_new_events():
    f = box_facts()
    j = bj.judge(f)
    assert j["verdict"] == "pass", j
    assert f["n_uncleaned"] == 1 and f["n_box_backup"] == 1 and f["met_box"]
    assert f["lap_uncleaned"] == [6] and f["coverage_reported"] == 0.912
    assert f["min_gap_mm"] > 0


def test_box_main_behaviour_without_new_events_is_judged():
    f = box_facts(new=False)
    j = bj.judge(f)
    assert j["verdict"] == "pass"
    assert f["n_uncleaned"] == 0 and f["n_box_backup"] == 0 and f["met_box"]  # BLOCKED_WAIT로 만남
    assert f["lap_uncleaned"] == []


def test_box_resent_uncleaned_line_fails_b3():
    j = bj.judge(box_facts(resend=True))
    assert j["checks"]["B3_rest_to_end"] is False and j["verdict"] == "fail"


def test_box_resend_after_lap_done_is_not_counted():
    ev = box_events()
    ev.append(line_ev(160, 6))  # 다음 바퀴
    j = bj.judge(box_facts(events=ev))
    assert j["checks"]["B3_rest_to_end"] is True


def test_box_unreadable_uncleaned_detail_is_undetermined():
    ev = box_events()
    ev.insert(3, (36.0, "CLEAN_LINE_UNCLEANED", C, "line 6 left uncleaned"))
    f = box_facts(events=ev)
    assert f["uncleaned_bad_detail"] == ["line 6 left uncleaned"]
    assert bj.judge(f)["checks"]["B3_rest_to_end"] is None


def test_box_lap_after_limit_and_stuck_fail():
    j = bj.judge(box_facts(t_done=901.0, stuck=True))
    assert j["checks"]["B3_rest_to_end"] is False
    assert j["checks"]["B2_stuck_0"] is False


def test_box_contact_fails_b1():
    truth = far_truth()
    truth[C] = [(float(t), BX - 0.30 + 0.01 * t, BY, 0.0) for t in range(60)]
    f = box_facts(truth=truth)
    assert f["min_gap"] <= 0 or f["box_inside"]
    assert bj.judge(f)["checks"]["B1_contact_0"] is False


def test_box_touching_close_but_positive_gap_passes_b1():
    truth = {C: [(float(t), BX - 0.04 - 0.05 - 0.002, BY, 0.0) for t in range(5, 100)]}
    f = box_facts(truth=truth)
    assert f["min_gap_mm"] == pytest.approx(2.0, abs=0.2)
    assert bj.judge(f)["checks"]["B1_contact_0"] is True


def test_box_invalid_rtf_and_pose():
    assert bj.judge(box_facts(pairs=pairs(rate=0.5)))["verdict"] == "invalid"
    assert bj.judge(box_facts(mover=mover(err=0.02)))["verdict"] == "invalid"
    assert bj.judge(box_facts(mover=mover(place=False)))["verdict"] == "invalid"
    assert bj.invalid(box_facts()) == []


def test_box_no_events_is_undetermined():
    f = bj.facts_of("box_1", far_truth(), [], pairs(), mover(), fp=FP)
    j = bj.judge(f)
    assert j["checks"]["B2_stuck_0"] is None and j["verdict"] == "undetermined"


def test_box_model_before_place_try_is_ignored():
    m = [{"t": 0.5, "ev": "model", "tm": 0.5, "x": 0.0, "y": 0.0, "z": 0.1}, *mover()]
    placed, _, seen, err, pose = bj.box_present(m, (BX, BY))
    assert placed == 2.0 and seen and err == 0.0 and pose == (BX, BY)


# ---- 좁은 곳 판 ----
def narrow_truth(t1=300, gap=1.0):
    return {"pode1": [(float(t), 0.3, 0.3, 0.0) for t in range(t1 + 1)],
            "pode2": [(float(t), 0.3, 0.3 + gap, 0.0) for t in range(t1 + 1)],
            C: [(float(t), 0.3 + gap, 0.3, 0.0) for t in range(t1 + 1)]}


def narrow_events(shipped=8, deadlock=False, t_done=250.0):
    ev = [(1.0, "CLEAN_LAP_START", C, "lap 1 from P-1"),
          (20.0, "CLEAN_KEEP_LINE", C, "keeps line 3 to leave pode1's way: no place to yield"),
          (40.0, "CLEAN_HOLD", C, "holds for pode2: no place to yield (refused (base held))")]
    if deadlock:
        ev += [(80.0, "CLEAN_DEADLOCK", C, "pode2 and it stood still 20 s while meeting, goes home"),
               (80.0, "CLEAN_HOME", C, "goes home to P-1: deadlock")]
    ev += [(100.0 + i, "ORDER_SHIPPED", "fleet", f"order {i}") for i in range(shipped)]
    ev += [lap_done(t_done), (t_done, "CLEAN_LAPS_END", C, "1 laps done")]
    return ev


def nf(run, **kw):
    return nj.facts_of(run, kw.pop("truth", narrow_truth()), kw.pop("events", None) or narrow_events(**kw),
                       pairs(300), fp=FP, end_why="laps_end", solid=lambda x, y, yaw: 0.5)


def test_narrow_facts_and_pass():
    f = nf("fleet8_keep_1")
    assert f["contacts"] == 0 and f["n_keep_line"] == 1 and f["n_hold"] == 1 and f["n_deadlock"] == 0
    assert f["finished_in_limit"] and f["shipped"] == 8 and f["min_body_gap_mm"] == pytest.approx(858.6)  # 멀면 중심 거리 − 2 × 반경(G9b)
    c, v, _ = nj.judge_scene("fleet8", [f], [nf("fleet8_main_1")])
    assert v == "pass" and c == {"N1_contact_0": True, "N2_deadlock_0": True, "N3_shipped_ge_main": True}


def test_narrow_transport_wait_is_recorded_per_run_and_per_scene():
    ev = narrow_events() + [(50.0, "ZONE_WAIT", "pode1", "waits for O_IN"),
                            (55.0, "ZONE_WAIT", "pode1", "has waited 5 s for O_IN"),
                            (62.5, "ZONE_GRANTED", "pode1", "AISLE to O_IN"),
                            (70.0, "ZONE_GRANTED", "pode2", "AISLE to W"),
                            (240.0, "ZONE_WAIT", "pode2", "waits for N_W")]
    ev.sort(key=lambda e: e[0])
    f = nf("fleet8_keep_1", events=ev)
    # pode1 12.5 s(받을 때까지) + pode2 10 s(끝까지 못 받음, 마지막 사건 250 s까지)
    assert f["transport_wait_s"] == pytest.approx(22.5) and nj.row_of(f)["transport_wait_s"] == 22.5
    base = nf("fleet8_main_1")
    assert base["transport_wait_s"] == 0.0
    c, v, lines = nj.judge_scene("fleet8", [f], [base])
    assert v == "pass"  # 적기만 한다
    assert "적기만, CLEAN_HOLD 수 평균: 시험 1.0 기준 1.0" in lines
    assert "적기만, 운반 대기 합 s(사건 사이, 부풀 수 있음) 평균: 시험 22.5 기준 0.0" in lines


def test_narrow_main_behaviour_without_new_events_is_judged():
    ev = [e for e in narrow_events() if e[1] not in ("CLEAN_KEEP_LINE", "CLEAN_HOLD")]
    f = nf("fleet8_main_1", events=ev)
    assert f["n_keep_line"] == 0 and f["n_hold"] == 0
    c, v, _ = nj.judge_scene("fleet8", [f], [f])
    assert v == "pass"


def test_narrow_deadlock_and_late_finish_fail_n2():
    c, v, _ = nj.judge_scene("fleet8", [nf("fleet8_keep_1", deadlock=True)], [nf("fleet8_main_1")])
    assert c["N2_deadlock_0"] is False and v == "fail"
    late = nf("fleet8_keep_1", shipped=7)  # 주문을 다 못 끝냄
    assert late["finished_in_limit"] is False
    c, v, _ = nj.judge_scene("fleet8", [late], [nf("fleet8_main_1")])
    assert c["N2_deadlock_0"] is False and c["N3_shipped_ge_main"] is False


def test_narrow_contact_and_unknown():
    close = nf("fleet8_keep_1", truth=narrow_truth(gap=0.09))
    assert close["contacts"] >= 1
    assert nj.judge_scene("fleet8", [close], [close])[0]["N1_contact_0"] is False
    t = narrow_truth()
    t["pode2"] = []
    unknown = nf("fleet8_keep_1", truth=t)
    c, v, _ = nj.judge_scene("fleet8", [unknown], [nf("fleet8_main_1")])
    assert c["N1_contact_0"] is None and v == "undetermined"


def test_narrow_n3_needs_base_and_p3park_is_na():
    c, v, _ = nj.judge_scene("fleet8", [nf("fleet8_keep_1")], [])
    assert c["N3_shipped_ge_main"] is None and v == "undetermined"
    p = nf("p3park_keep_1", shipped=0)
    assert p["finished_in_limit"] is True
    c, v, _ = nj.judge_scene("p3park", [p], [])
    assert c["N3_shipped_ge_main"] == "n/a" and v == "pass"


def test_narrow_n3_unknown_when_base_events_missing():
    base = nj.facts_of("fleet8_main_1", narrow_truth(), [], pairs(300), fp=FP, end_why="laps_end")
    assert base["events_missing"] and base["shipped"] == 0
    c, v, _ = nj.judge_scene("fleet8", [nf("fleet8_keep_1")], [base])
    assert c["N3_shipped_ge_main"] is None and v == "undetermined"


def test_narrow_discard():
    f = nf("fleet8_keep_1")
    assert nj.discard(f) == []
    assert nj.discard({**f, "rtf": 0.8})[0].startswith("real-time factor")
    assert nj.discard({**f, "end_why": "interrupted"})
    assert nj.discard({**f, "memstop": True})


def test_old_run_names_parse():
    assert scenes.parse_run("fleet8_baseline_3") == ("fleet8", "baseline", 3)
    with pytest.raises(KeyError):
        scenes.box_run("v1_1")


# ---- 사건 문구 ----
def test_event_patterns_match_confirmed_wording():
    k, x0, y0, x1, y1, length, px, py, x, y, d, s = 6, 1.2, 0.638, 1.9, 0.638, 0.45, 1.413, 0.638, 1.3, 0.6, 0.05, 20
    assert gc.UNCLEANED.match(f"line {k} ({x0:.3f}, {y0:.3f})-({x1:.3f}, {y1:.3f}), {length:.2f} m left "
                              f"uncleaned: blocked twice, box at ({px:.3f}, {py:.3f})")
    assert gc.BOX_BACKUP.match(f"backs up {d:.2f} m from the box at ({px:.3f}, {py:.3f}) to ({x:.3f}, {y:.3f})")
    assert gc.KEEP_LINE.match("keeps line 3 to leave pode1's way: no free place")
    assert gc.HOLD.match("holds for pode1: no free place (all held)")
    assert gc.DEADLOCK.match(f"pode2 and it stood still {s:.0f} s while meeting, goes home")
    assert gc.lap_done_note(lap_done(1.0, ", uncleaned [6, 7]")[3]) == (0.912, [6, 7])
    assert gc.lap_done_note(lap_done(1.0)[3]) == (0.912, [])


def test_lap_done_wording_matches_main_cleaning_py():
    src = (HERE / "../../../../pc/fleet_core/fleet_core/traffic/zone/cleaning.py").resolve().read_text()
    # 이 브랜치는 못 닦은 줄의 닦은 앞부분도 덮음에 넣는다(segs). 문구는 COVERED · LAP_UNCLEANED와 맞아야 한다
    assert 'f"{plan.covered(segs):.3f} of the clean grid, "' in src
    assert 'left = f", uncleaned {sorted(job.uncleaned)}" if job.uncleaned else ""' in src
    assert gc.LAP_UNCLEANED.search("lap 1 in 9.0 s: covered 0.900 of the clean grid, at P-1, uncleaned [3, 5]")


def test_end_due():
    assert end_watch.end_due(100.0, 120.0, 8, 8, 122.0) is None
    assert end_watch.end_due(100.0, 120.0, 8, 8, 123.0) == "laps_end"
    assert end_watch.end_due(100.0, None, 0, 0, 103.0) == "laps_end"
    assert end_watch.end_due(None, None, 8, 3, 900.0) == "limit"


# ---- 실행 스크립트 함수 ----
def lib(script):
    return subprocess.run(["bash", "-c", f". '{HERE}/gzrun_lib.sh'; HERE='{HERE}'; {script}"],
                          capture_output=True, text=True)


def params_file(tmp_path, with_new=True):
    p = tmp_path / "src.yaml"
    body = "clean_max_laps: 0             # 바퀴\nclean_edge_every: 0 # 가장자리\n"
    if with_new:
        body += ("clean_box_skip: false  # 규칙 1\nclean_box_clear_m: 0.076\n"
                 "clean_keep_line: false # 규칙 2\nclean_deadlock_s: 20.0\n")
    p.write_text(body)
    return p


def test_write_params_box_and_keep(tmp_path):
    src = params_file(tmp_path)
    out = tmp_path / "box.yaml"
    r = lib(f"KIND=box PARAMS_SRC='{src}' write_params '{out}' box")
    assert r.returncode == 0, r.stdout + r.stderr
    text = out.read_text()
    assert "clean_max_laps: 1             # 바퀴" in text and "clean_box_skip: true  # 규칙 1" in text
    assert "clean_keep_line: false" in text and "clean_box_clear_m: 0.076" in text
    out2 = tmp_path / "keep.yaml"
    assert lib(f"KIND=narrow PARAMS_SRC='{src}' write_params '{out2}' keep").returncode == 0
    assert "clean_keep_line: true # 규칙 2" in out2.read_text() and "clean_box_skip: false" in out2.read_text()


def test_write_params_stops_on_missing_key(tmp_path):
    src = params_file(tmp_path, with_new=False)
    r = lib(f"KIND=box PARAMS_SRC='{src}' write_params '{tmp_path / 'o.yaml'}' box")
    assert r.returncode == 1 and "clean_box_skip not in" in r.stdout


@pytest.mark.parametrize("rc,check,memstop,want", [
    (0, {"run": "box_1", "rtf": 0.98, "end_why": "laps_end", "invalid": []}, "0", "ok"),
    (3, {"run": "box_1", "rtf": 0.7, "end_why": "laps_end", "invalid": ["real-time factor 0.7 < 0.9"]}, "0",
     "rtf 0.7"),
    (3, {"run": "box_1", "rtf": 0.98, "end_why": "laps_end",
         "invalid": ["box pose not recorded or off by None m"]}, "0", "fail box_pose"),
    (3, {"run": "box_1", "rtf": 0.7, "end_why": "laps_end",
         "invalid": ["real-time factor 0.7 < 0.9", "box pose not recorded or off by None m"]}, "0",
     "rtf 0.7"),
    (0, {"run": "box_1", "rtf": 0.98, "end_why": "interrupted", "invalid": []}, "0", "fail end"),
    (0, {"run": "box_1", "rtf": 0.98, "end_why": "laps_end", "invalid": []}, "1", "fail memstop"),
    (3, {"run": "f", "rtf": 0.95, "discard": ["run did not end normally (end_watch: None)"]}, "0", "fail end"),
    (0, {"run": "f", "rtf": 0.95, "discard": []}, "0", "ok"),
    (1, {}, "0", "fail analyze"),
])
def test_classify(rc, check, memstop, want):
    r = lib(f"classify {rc} '{json.dumps(check)}' {memstop}")
    assert r.stdout.strip() == want, r.stdout + r.stderr


FAKE_JUDGE = """import json, sys
from pathlib import Path
q = Path(sys.argv[0]).with_suffix(".queue")
rows = json.loads(q.read_text())
rc, out = rows.pop(0)
q.write_text(json.dumps(rows))
print(json.dumps(out))
sys.exit(rc)
"""


def run_name_with(tmp_path, answers, setup_ok=True):
    """run_name을 가짜 판(one) · 가짜 판정 도구로 돌린다. (결과, 판 폴더 목록)."""
    judge = tmp_path / "judge.py"
    judge.write_text(FAKE_JUDGE)
    judge.with_suffix(".queue").write_text(json.dumps(answers))
    runs = tmp_path / "runs"
    runs.mkdir(exist_ok=True)
    one = 'one() { mkdir -p "$R/$1"; }' if setup_ok else "one() { return 1; }"
    r = lib(f"R='{runs}' JUDGE='{judge}' KIND=box; pre_run() {{ return 0; }}; {one}; "
            f"run_name box_1 box scen box_box; echo rc=$?")
    return r, sorted(p.name for p in runs.iterdir())


def ok_row():
    return [0, {"run": "box_1", "rtf": 0.98, "end_why": "laps_end", "invalid": []}]


def rtf_row():
    return [3, {"run": "box_1", "rtf": 0.7, "end_why": "laps_end",
                "invalid": ["real-time factor 0.7 < 0.9"]}]


def test_run_name_reruns_invalid_then_ok(tmp_path):
    r, names = run_name_with(tmp_path, [rtf_row(), ok_row()])
    assert "rc=0" in r.stdout, r.stdout + r.stderr
    assert names == ["box_1", "box_1.invalid_1", "wrapper.log"]
    assert (tmp_path / "runs" / "box_1" / "DONE").exists()


def test_run_name_invalid_three_times_is_undetermined(tmp_path):
    r, names = run_name_with(tmp_path, [rtf_row(), rtf_row(), rtf_row()])
    assert "rc=3" in r.stdout and "undetermined" in r.stdout
    assert "box_1" not in names and "STOP_box_box" not in names


def test_run_name_same_failure_twice_stops_cell(tmp_path):
    r, names = run_name_with(tmp_path, [], setup_ok=False)
    assert "rc=3" in r.stdout and "same failure twice" in r.stdout
    assert "STOP_box_box" in names
    r2 = lib(f"R='{tmp_path / 'runs'}' KIND=box; run_name box_2 box scen box_box; echo rc=$?")
    assert "rc=0" in r2.stdout and "skipped" in r2.stdout


def test_run_name_skips_finished_folder(tmp_path):
    (tmp_path / "runs" / "box_1").mkdir(parents=True)
    (tmp_path / "runs" / "box_1" / "DONE").write_text("x")
    r, _ = run_name_with(tmp_path, [])
    assert "rc=0" in r.stdout and "exists, skip" in r.stdout


def test_run_name_reruns_unfinished_folder(tmp_path):
    (tmp_path / "runs" / "box_1").mkdir(parents=True)
    r, names = run_name_with(tmp_path, [ok_row()])
    assert "rc=0" in r.stdout and "unfinished folder moved aside" in r.stdout
    assert any(n.startswith("box_1.aborted_") for n in names) and "box_1" in names



# ---- gz.lock 장면 단위 잠금 · gz sim 찾기(12-09 오후) ----
@pytest.mark.parametrize("args,hit", [
    ("gz sim -r -s -v 2 /x/world.sdf", True),
    ("gz sim", True),
    ("/bin/bash -c source snap.sh && pgrep -f \"gz sim\" > /dev/null", False),
    ("bash -c for _ in 1; do pgrep -f '^gz sim( |$)'; done", False),
    ("gz simulator", False),
])
def test_gz_pattern_matches_only_real_gz_sim(args, hit):
    r = lib(f"printf '%s\\n' \"{args}\" | grep -qE \"$GZ_RE\"; echo rc=$?")
    assert ("rc=0" in r.stdout) == hit, r.stdout + r.stderr


def lock_lib(tmp_path, script):
    # LOCK은 source 뒤에 바꾼다(lib가 실제 gz.lock으로 정한다). 메모리는 된다고 둔다
    lock = tmp_path / "gz.lock"
    return lib(f"R='{tmp_path}' KIND=box LOCK='{lock}' LOCK_POLL_S=1; mem_ok() {{ return 0; }}; {script}"), lock


def test_batch_lock_waits_holding_nothing_while_another_holds(tmp_path):
    lock = tmp_path / "gz.lock"
    holder = subprocess.Popen(["flock", str(lock), "sleep", "3"])
    time.sleep(0.5)
    t0 = time.time()
    r, _ = lock_lib(tmp_path, "pgrep() { return 1; }; batch_lock; echo held=$GZ_LOCK_HELD; "
                              "flock -n \"$LOCK\" true && echo outside-got-it; batch_unlock; "
                              "flock -n \"$LOCK\" true && echo free-after-unlock")
    holder.wait()
    assert time.time() - t0 >= 2, r.stdout
    assert "holding nothing" in r.stdout and "gz.lock taken" in r.stdout, r.stdout + r.stderr
    assert "outside-got-it" not in r.stdout and "free-after-unlock" in r.stdout


def test_batch_lock_lets_go_while_another_gz_sim_runs(tmp_path):
    # 잠금을 얻어도 남의 gz sim이 돌면 놓고 기다린다: 기다리는 동안 밖에서 잠금을 얻을 수 있어야 한다
    r, _ = lock_lib(tmp_path, "n=0; pgrep() { n=$((n + 1)); [ $n -le 2 ]; }; "
                              "sleep() { flock -n \"$LOCK\" true && echo free-while-waiting; }; "
                              "batch_lock; echo calls=$n")
    assert r.stdout.count("free-while-waiting") == 2 and "calls=3" in r.stdout, r.stdout + r.stderr
    assert "gz.lock taken" in r.stdout


def test_batch_lock_waits_for_memory_holding_nothing(tmp_path):
    r, _ = lock_lib(tmp_path, "m=0; mem_ok() { m=$((m + 1)); [ $m -gt 2 ]; }; pgrep() { return 1; }; "
                              "sleep() { flock -n \"$LOCK\" true && echo free-while-waiting; }; "
                              "batch_lock; echo mem=$m")
    assert r.stdout.count("free-while-waiting") == 2 and "mem=3" in r.stdout, r.stdout + r.stderr


def test_batch_lock_ignores_held_mark_from_a_non_parent(tmp_path):
    r, _ = lock_lib(tmp_path, "pgrep() { return 1; }; GZ_LOCK_HELD=1; batch_lock; "
                              "[ \"$GZ_LOCK_HELD\" = \"$BASHPID\" ] && echo own")
    assert "gz.lock taken" in r.stdout and "own" in r.stdout, r.stdout + r.stderr


def child_script(tmp_path, body):
    lock = tmp_path / "gz.lock"
    return (f". '{HERE}/gzrun_lib.sh'; R='{tmp_path}' KIND=box LOCK='{lock}' LOCK_POLL_S=1; "
            f"mem_ok() {{ return 0; }}; pgrep() {{ return 1; }}; {body}")


def test_child_uses_parent_lock_and_does_not_release_it(tmp_path):
    child = child_script(tmp_path, "batch_lock; echo child-ok; batch_unlock; "
                                   "flock -n \\\"$LOCK\\\" true && echo released-by-child")
    r, _ = lock_lib(tmp_path, f"pgrep() {{ return 1; }}; batch_lock; bash -c \"{child}\"; "
                              "flock -n \"$LOCK\" true && echo outside-got-it; echo done")
    assert "child-ok" in r.stdout and "done" in r.stdout, r.stdout + r.stderr
    assert "released-by-child" not in r.stdout and "outside-got-it" not in r.stdout
    assert r.stdout.count("gz.lock taken") == 1


def test_child_with_the_mark_but_no_lock_fd_takes_the_lock_itself(tmp_path):
    # 환경 변수만 맞추고 잠금 fd가 없으면 건너뛰지 않는다: 남이 쥔 동안 기다린다
    lock = tmp_path / "gz.lock"
    holder = subprocess.Popen(["flock", str(lock), "sleep", "3"])
    time.sleep(0.5)
    child = child_script(tmp_path, "batch_lock; echo child-has-it")
    t0 = time.time()
    r, _ = lock_lib(tmp_path, f"export GZ_LOCK_HELD=$BASHPID; bash -c \"{child}\"")
    holder.wait()
    assert time.time() - t0 >= 2 and "child-has-it" in r.stdout, r.stdout + r.stderr
    assert "holding nothing" in r.stdout and "gz.lock taken" in r.stdout


def test_lock_pause_lets_go_and_takes_again(tmp_path):
    r, _ = lock_lib(tmp_path, "pgrep() { return 1; }; batch_lock; m=0; mem_ok() { m=$((m + 1)); [ $m -gt 1 ]; }; "
                              "sleep() { flock -n \"$LOCK\" true && echo free-while-waiting; }; "
                              "lock_pause '[box_1] test:'; flock -n \"$LOCK\" true || echo held-again")
    assert "free-while-waiting" in r.stdout and "held-again" in r.stdout, r.stdout + r.stderr
    assert "released while waiting" in r.stdout and "taken again" in r.stdout


def test_pre_run_memory_wait_lets_go_and_precheck_gets_no_lock_fd(tmp_path):
    (tmp_path / "precheck.sh").write_text("#!/bin/bash\n[ -e /proc/$$/fd/9 ] && echo PRECHECK-HAS-FD9\nexit 0\n")
    (tmp_path / "precheck.sh").chmod(0o755)
    # pre_run이 한 번, 기다리며 한 번 메모리 부족을 본다
    r, _ = lock_lib(tmp_path, f"pgrep() {{ return 1; }}; batch_lock; A='{tmp_path}'; m=0; "
                              "mem_ok() { m=$((m + 1)); [ $m -gt 2 ]; }; "
                              "sleep() { flock -n \"$LOCK\" true && echo free-while-waiting; }; "
                              "pre_run box_1; echo rc=$?")
    log = (tmp_path / "wrapper.log").read_text()
    assert "rc=0" in r.stdout and "free-while-waiting" in r.stdout, r.stdout + r.stderr
    assert "PRECHECK-HAS-FD9" not in log and "precheck rc=0" in log


def test_lock_pause_with_a_limit_gives_up_without_the_lock(tmp_path):
    # 앞 판의 gz sim이 2분 넘게 남는 경우와 같은 꼴: 상한을 넘으면 1, 잠금은 쥐지 않은 채
    r, _ = lock_lib(tmp_path, "pgrep() { return 1; }; batch_lock; pgrep() { return 0; }; "
                              "lock_pause '[box_1] another gz sim runs:' 2; echo rc=$?; "
                              "flock -n \"$LOCK\" true && echo not-held")
    assert "rc=1" in r.stdout and "still not free after 2 s" in r.stdout, r.stdout + r.stderr
    assert "not-held" in r.stdout


def test_parent_regains_the_lock_a_child_let_go_of(tmp_path):
    # 자식이 잠금을 놓고 기다리다 끝났고 그 사이 남이 쥐었다: 부모는 남이 놓을 때까지 쥐지 않고 기다린 뒤 다시 쥔다
    lock = tmp_path / "gz.lock"
    child = f"flock -u 9; (flock -n '{lock}' sleep 2 &); sleep 0.3"
    t0 = time.time()
    r, _ = lock_lib(tmp_path, f"pgrep() {{ return 1; }}; batch_lock; bash -c \"{child}\"; "
                              "lock_regain '[narrow fleet8]'; echo regained; "
                              "flock -n \"$LOCK\" true && echo outside-got-it")
    assert time.time() - t0 >= 1.5 and "regained" in r.stdout, r.stdout + r.stderr
    assert "released while waiting" in r.stdout and "taken again" in r.stdout
    assert "outside-got-it" not in r.stdout


def test_child_retakes_a_lost_parent_lock_on_the_same_fd(tmp_path):
    lock = tmp_path / "gz.lock"
    child = child_script(tmp_path, "batch_lock; echo child-ok")
    r, _ = lock_lib(tmp_path, f"pgrep() {{ return 1; }}; batch_lock; flock -u 9; "
                              f"(flock -n '{lock}' sleep 2 &); sleep 0.3; bash -c \"{child}\"; "
                              "flock -n \"$LOCK\" true && echo outside-got-it; echo done")
    assert "child-ok" in r.stdout and "taken again" in r.stdout, r.stdout + r.stderr
    assert "outside-got-it" not in r.stdout
    assert len(re.findall(r"gz\.lock taken \d", r.stdout)) == 1  # 자식은 새로 쥐지 않고 같은 fd로 다시 쥔다


def test_one_refuses_without_the_scene_lock(tmp_path):
    src = params_file(tmp_path)
    for mark in ("unset GZ_LOCK_HELD", "export GZ_LOCK_HELD=$BASHPID"):
        r = lib(f"R='{tmp_path}' KIND=box PARAMS_SRC='{src}' LOCK='{tmp_path / 'gz.lock'}'; {mark}; "
                "one box_1 box scen; echo rc=$?")
        assert "rc=1" in r.stdout and "gz.lock not held" in r.stdout, (mark, r.stdout + r.stderr)


# ---- 판 수 · 장면 · RTF 검사(주 세션 12-09 검토 반영) ----
def test_narrow_scene_with_fewer_valid_test_runs_is_undetermined_unless_failed():
    keep = [nf(f"fleet8_keep_{i}") for i in range(1, 4)]
    c, v, lines = nj.judge_scene("fleet8", keep, [nf("fleet8_main_1")], need=5)
    assert v == "undetermined" and any("3 < 5" in x for x in lines)
    bad = keep + [nf("fleet8_keep_4", deadlock=True)]
    assert nj.judge_scene("fleet8", bad, [nf("fleet8_main_1")], need=5)[1] == "fail"
    five = [nf(f"fleet8_keep_{i}") for i in range(1, 6)]
    assert nj.judge_scene("fleet8", five, [nf("fleet8_main_1")], need=5)[1] == "pass"


def _narrow_main(monkeypatch, tmp_path, names, *args):
    facts = {n: nf(n, shipped=0) if n.startswith("p3park") else nf(n) for n in names}
    monkeypatch.setattr(nj, "load", lambda run: facts[run.name])
    out = tmp_path / "summary.md"
    monkeypatch.setattr(sys, "argv", ["narrow_judge.py", *[str(tmp_path / n) for n in names],
                                      "--summary", str(out), *args])
    try:
        nj.main()
        rc = 0
    except SystemExit as e:
        rc = e.code
    return rc, out.read_text()


def test_narrow_tried_scene_without_valid_runs_is_undetermined(monkeypatch, tmp_path):
    names = [f"fleet8_keep_{i}" for i in range(1, 6)] + ["fleet8_main_1", "fleet8_main_2"]
    rc, text = _narrow_main(monkeypatch, tmp_path, names, "--scenes", "fleet8,p3park")
    assert rc == 4 and "## p3park: undetermined" in text and "## fleet8: pass" in text
    rc, text = _narrow_main(monkeypatch, tmp_path, names, "--scenes", "fleet8")
    assert rc in (0, None) and "p3park" not in text


def test_narrow_check_measures_rtf_even_after_an_abnormal_end(monkeypatch, tmp_path, capsys):
    run = tmp_path / "fleet8_keep_1"
    run.mkdir()
    f = {**nf("fleet8_keep_1"), "rtf": 0.7, "end_why": "interrupted"}
    monkeypatch.setattr(nj, "load", lambda r: f)
    monkeypatch.setattr(gc, "end_record", lambda r: "interrupted")
    monkeypatch.setattr(sys, "argv", ["narrow_judge.py", str(run), "--check"])
    with pytest.raises(SystemExit) as e:
        nj.main()
    assert e.value.code == 3
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert out["rtf"] == 0.7 and any(w.startswith("real-time factor") for w in out["discard"])


def test_narrow_check_without_a_readable_bag_keeps_the_end_reason(monkeypatch, tmp_path, capsys):
    run = tmp_path / "fleet8_keep_1"
    run.mkdir()

    def broken(r):
        raise OSError("no bag")
    monkeypatch.setattr(nj, "load", broken)
    monkeypatch.setattr(gc, "end_record", lambda r: "interrupted")
    monkeypatch.setattr(sys, "argv", ["narrow_judge.py", str(run), "--check"])
    with pytest.raises(SystemExit) as e:
        nj.main()
    assert e.value.code == 3
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert out["rtf"] is None and any("did not end normally" in w for w in out["discard"])


def test_box_overall_needs_five_valid_passing_runs(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(bj, "load", lambda run: box_facts())

    def run(n):
        monkeypatch.setattr(sys, "argv", ["box_judge.py", *[str(tmp_path / f"box_{i}")
                                                            for i in range(1, n + 1)]])
        try:
            bj.main()
            rc = 0
        except SystemExit as e:
            rc = e.code
        return rc, json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    rc, overall = run(4)
    assert rc == 3 and overall["overall"] == "undetermined" and overall["valid"] == 4
    rc, overall = run(5)
    assert rc == 0 and overall["overall"] == "pass"
    monkeypatch.setattr(bj, "load", lambda r: box_facts(stuck=True))
    rc, overall = run(2)
    assert rc == 4 and overall["overall"] == "fail"



# ---- 세 번째 검토 반영: 판 수는 명령 줄로 못 줄임, 같은 판 두 번, 확인된 실패 우선, 일찍 멈춤 ----
def test_judges_take_no_run_count_option(monkeypatch, tmp_path):
    for mod, name in ((bj, "box_judge.py"), (nj, "narrow_judge.py")):
        monkeypatch.setattr(sys, "argv", [name, str(tmp_path / "box_1"), "--need", "1"])
        with pytest.raises(SystemExit) as e:
            mod.main()
        assert e.value.code == 2


def test_the_same_run_twice_is_an_input_error(monkeypatch, tmp_path):
    monkeypatch.setattr(bj, "load", lambda run: box_facts())
    monkeypatch.setattr(nj, "load", lambda run: nf(run.name))
    for mod, n in ((bj, "box_1"), (nj, "fleet8_keep_1")):
        monkeypatch.setattr(sys, "argv", ["j.py", *[str(tmp_path / n)] * 5])
        with pytest.raises(SystemExit) as e:
            mod.main()
        assert e.value.code == 2


def test_box_overall_does_not_count_invalid_runs_as_failures():
    ok = {"verdict": "pass", "checks": {}}
    assert bj.overall_of([ok] * 4 + [{"verdict": "invalid", "checks": {}}]) == ("undetermined", 4)
    assert bj.overall_of([ok] * 5 + [{"verdict": "invalid", "checks": {}}]) == ("pass", 5)
    assert bj.overall_of([ok] * 5 + [{"verdict": "undetermined", "checks": {}}])[0] == "undetermined"
    assert bj.overall_of([ok] * 4 + [{"verdict": "fail", "checks": {}}])[0] == "fail"


def test_unmeasured_rtf_is_not_a_low_rtf():
    f = box_facts()
    why = bj.invalid({**f, "rtf": None})
    assert why and not any(w.startswith("real-time factor") for w in why)
    g = nf("fleet8_keep_1")
    why = nj.discard({**g, "rtf": None})
    assert why and not any(w.startswith("real-time factor") for w in why)


def test_a_known_failure_is_not_hidden_by_missing_data_in_another_run():
    t = narrow_truth()
    t["pode2"] = []
    unknown = nf("fleet8_keep_1", truth=t)
    close = nf("fleet8_keep_2", truth=narrow_truth(gap=0.09))
    c, v, _ = nj.judge_scene("fleet8", [unknown, close], [nf("fleet8_main_1")])
    assert c["N1_contact_0"] is False and v == "fail"
    no_events = nj.facts_of("fleet8_keep_3", narrow_truth(), [], pairs(300), fp=FP, end_why="laps_end")
    dead = nf("fleet8_keep_4", deadlock=True)
    c, v, _ = nj.judge_scene("fleet8", [no_events, dead], [nf("fleet8_main_1")])
    assert c["N2_deadlock_0"] is False and v == "fail"


def test_n3_needs_two_main_runs():
    keep = [nf(f"fleet8_keep_{i}") for i in range(1, 6)]
    c, v, _ = nj.judge_scene("fleet8", keep, [nf("fleet8_main_1")], need=5, base_need=2)
    assert c["N3_shipped_ge_main"] is None and v == "undetermined"
    c, v, _ = nj.judge_scene("fleet8", keep, [nf("fleet8_main_1"), nf("fleet8_main_2")],
                             need=5, base_need=2)
    assert v == "pass"


def _early(monkeypatch, tmp_path, mod, facts):
    monkeypatch.setattr(mod, "load", lambda run: facts[run.name])
    monkeypatch.setattr(sys, "argv", ["j.py", *[str(tmp_path / n) for n in facts], "--early"])
    with pytest.raises(SystemExit) as e:
        mod.main()
    return e.value.code


def test_box_early_stop_on_the_same_item_failing_twice(monkeypatch, tmp_path):
    one = {"box_1": box_facts(stuck=True), "box_2": box_facts()}
    assert _early(monkeypatch, tmp_path, bj, one) == 0
    two = {"box_1": box_facts(stuck=True), "box_2": box_facts(stuck=True)}
    assert _early(monkeypatch, tmp_path, bj, two) == 5


def test_narrow_early_stop_on_the_same_item_failing_twice_in_keep_runs(monkeypatch, tmp_path):
    close = narrow_truth(gap=0.09)
    one = {"fleet8_keep_1": nf("fleet8_keep_1", truth=close), "fleet8_keep_2": nf("fleet8_keep_2"),
           "fleet8_main_1": nf("fleet8_main_1", truth=close)}
    assert _early(monkeypatch, tmp_path, nj, one) == 0
    two = {"fleet8_keep_1": nf("fleet8_keep_1", truth=close),
           "fleet8_keep_2": nf("fleet8_keep_2", truth=close)}
    assert _early(monkeypatch, tmp_path, nj, two) == 5
    mixed = {"fleet8_keep_1": nf("fleet8_keep_1", truth=close),
             "fleet8_keep_2": nf("fleet8_keep_2", deadlock=True)}
    assert _early(monkeypatch, tmp_path, nj, mixed) == 0


# ---- 앞길 정지 판(ahead_judge) ----
import ahead_judge as aj  # noqa: E402 - 위 모듈들과 같은 경로


def near_truth(x_stop=1.20, t1=200.0, step=0.1, skip=None):
    """줄 6을 동쪽으로 오다 x_stop에서 섬(몸 앞 0.05 m, 상자 서쪽 면 1.373). skip=(a, b)면 그 사이 기록 없음."""
    n = int(t1 / step)
    return {C: [(k * step, min(1.0 + 0.01 * k * step, x_stop), BY, 0.0) for k in range(n + 1)
                if not (skip and skip[0] < k * step < skip[1])]}


def states_of(spans, t1=200.0, step=0.2, skip=None):
    """spans [(시작, 상태)]를 5 Hz 상태 기록으로. skip=(a, b)면 그 사이 기록 없음."""
    out = []
    for k in range(int(t1 / step) + 1):
        t = k * step
        if skip and skip[0] < t < skip[1]:
            continue
        out.append((t, [st for t0, st in spans if t0 <= t][-1]))
    return out


BLOCK_AT_BOX = [(0.0, "MOVING"), (32.0, "BLOCKED"), (36.0, "IDLE"), (40.0, "MOVING")]


def ahead_facts(cell="boxa", spans=None, states=None, events=None, truth=None, **kw):
    ev = events if events is not None else box_events(**kw)
    st = states if states is not None else states_of(spans or BLOCK_AT_BOX)
    return aj.facts_of(f"{cell}_1", cell, truth or near_truth(), ev, pairs(),
                       mover(place=cell not in scenes.NO_BOX_CELLS),
                       st, fp=FP, end_why="laps_end")


def lap_events(t_done=150.0, extra=()):
    return [(1.0, "CLEAN_LAP_START", C, "lap 1 from P-1"), line_ev(10, 6), *extra,
            lap_done(t_done), (t_done, "CLEAN_LAPS_END", C, "1 laps done, stays at P-1")]


def test_ahead_boxa_pass():
    f = ahead_facts()
    r = aj.judge(f)
    assert r["verdict"] == "pass", r["checks"]
    assert set(r["checks"]) == {"V_valid", *aj.EARLY["boxa"]}
    assert f["blocked_gap"] == pytest.approx(1.373 - 1.25, abs=0.002)


def test_ahead_blocked_gap_is_exact_not_the_far_approximation():
    # 중심 틈 0.31 m: box_gap 근삿값(중심 틈 − 반경 0.071)은 0.239로 0.25 밑, 실제 몸 틈은 0.26 m
    f = ahead_facts(truth=near_truth(x_stop=1.063))
    assert f["blocked_gap"] > aj.BOX_NEAR_M
    assert aj.judge(f)["checks"]["A2_blocked_at_box"] is False


def test_ahead_boxa_blocked_far_from_the_box_fails_a2():
    truth = {C: [(k * 0.1, 0.3, 0.3, 0.0) for k in range(2001)]}
    assert aj.judge(ahead_facts(truth=truth))["checks"]["A2_blocked_at_box"] is False


def test_ahead_boxa_no_blocked_after_the_box_fails_a2_and_no_state_is_undetermined():
    early = [(0.0, "BLOCKED"), (0.9, "MOVING")]
    assert aj.judge(ahead_facts(spans=early))["checks"]["A2_blocked_at_box"] is False
    assert aj.judge(ahead_facts(states=[]))["checks"]["A2_blocked_at_box"] is None


def test_ahead_state_or_truth_gaps_are_undetermined():
    holed = ahead_facts(states=states_of(BLOCK_AT_BOX, skip=(31.0, 38.0)))
    assert aj.judge(holed)["checks"]["A2_blocked_at_box"] is None
    lap = ahead_facts("lapa", states=states_of([(0.0, "MOVING")], skip=(50.0, 53.0)), events=lap_events())
    assert aj.judge(lap)["checks"]["L1_false_blocked_0"] is None
    blind = ahead_facts(truth=near_truth(skip=(20.0, 21.0)))
    assert aj.judge(blind)["checks"]["A1_contact_0"] is None


def test_ahead_boxa_only_the_box_line_may_be_skipped():
    no6 = [e if e[1] != "CLEAN_LINE_UNCLEANED" else unc(35.0, 7) for e in box_events()]
    assert aj.judge(ahead_facts(events=no6))["checks"]["A3_line_skipped"] is False
    for extra in (unc(36.0, 7),  # 상자 곁 줄이라도 다른 줄이면 불합격(사용자 지시 "그 줄은 건너뛰고 남은 줄 끝까지")
                  (36.0, "CLEAN_LINE_UNCLEANED", C, "line 2 (0.138, 0.488)-(0.613, 0.488), 0.40 m left uncleaned:"
                   " blocked 2 s, box at (0.300, 0.488)")):
        ev = box_events()
        ev.insert(5, extra)
        assert aj.judge(ahead_facts(events=ev))["checks"]["A3_line_skipped"] is False


def test_ahead_boxa_resend_late_lap_and_stuck_fail():
    c = aj.judge(ahead_facts(resend=True, stuck=True))["checks"]
    assert c["A4_rest_to_end"] is False and c["A5_stuck_0"] is False
    late = ahead_facts(t_done=950.0, truth=near_truth(t1=960.0), states=states_of(BLOCK_AT_BOX, t1=960.0))
    assert aj.judge(late)["checks"]["A4_rest_to_end"] is False


def test_ahead_boxa_contact_fails_a1():
    assert aj.judge(ahead_facts(truth=near_truth(x_stop=1.33)))["checks"]["A1_contact_0"] is False


def test_ahead_lap_cells():
    moving = [(0.0, "MOVING")]
    ok = ahead_facts("lapa", spans=moving, events=lap_events())
    assert aj.judge(ok)["verdict"] == "pass"
    bad = ahead_facts("lapa", spans=[*moving, (50.0, "BLOCKED"), (52.0, "MOVING")], events=lap_events())
    assert aj.judge(bad)["checks"]["L1_false_blocked_0"] is False
    unc_only = ahead_facts("lapa", spans=moving, events=lap_events(extra=[unc(35.0, 6)]))
    assert aj.judge(unc_only)["checks"]["L1_false_blocked_0"] is False
    ref = aj.judge(ahead_facts("lapm", spans=[*moving, (50.0, "BLOCKED")], events=lap_events()))
    assert ref["verdict"] == "pass" and "L1_false_blocked_0" not in ref["checks"]
    late = aj.judge(ahead_facts("lapm", states=states_of(moving, t1=960.0), truth=near_truth(t1=960.0),
                                events=lap_events(t_done=950.0)))
    assert late["checks"]["L2_lap_done"] is False


def _row(cell, verdict, cov=0.9):
    return {"facts": {"cell": cell, "coverage_truth": cov}, "verdict": verdict, "checks": {}}


def test_ahead_overall():
    a = [_row("boxa", "pass")] * 5
    assert aj.overall_of(a)["G-A"] == ("pass", 5)
    assert aj.overall_of(a[:4])["G-A"][0] == "undetermined"
    assert aj.overall_of([*a[:4], _row("boxa", "fail")])["G-A"][0] == "fail"
    assert aj.overall_of([*a, _row("boxa", "invalid")])["G-A"] == ("pass", 5)
    lap = [_row("lapa", "pass", 0.90)] * 5 + [_row("lapm", "pass", 0.90)] * 3
    assert aj.overall_of(lap)["G-L"][0] == "pass"
    low = [_row("lapa", "pass", 0.899)] * 5 + [_row("lapm", "pass", 0.90)] * 3
    assert aj.overall_of(low)["G-L"][0] == "fail"
    short = [_row("lapa", "pass")] * 5 + [_row("lapm", "pass")] * 2 + [_row("lapm", "fail")]
    assert aj.overall_of(short)["G-L"][0] == "undetermined"
    assert "G-L" not in aj.overall_of(a) and "G-A" not in aj.overall_of(lap)
    assert aj.overall_of(a, full=True)["G-L"][0] == "undetermined"
    assert aj.overall_of(lap, full=True)["G-A"][0] == "undetermined"


def test_ahead_max_gap_counts_the_window_edges():
    assert aj.max_gap([1.0, 2.0], 0.0, 5.0) == 3.0
    assert aj.max_gap([], 0.0, 5.0) == float("inf")  # 기록이 없으면 끊긴 것으로 본다
    assert aj.max_gap([1.0, 1.5, 3.0]) == 1.5


def test_ahead_early_is_per_cell():
    rows = [{"facts": {"cell": "lapa"}, "checks": {"L1_false_blocked_0": False}},
            {"facts": {"cell": "lapm"}, "checks": {"L1_false_blocked_0": False}}]
    assert aj.early_broken(rows) == {}
    assert aj.early_broken(rows[:1] * 2) == {"lapa": ["L1_false_blocked_0"]}


def test_ahead_cells_launch_and_box():
    assert scenes.launch_args("boxa")[-1] == "cleaner_ahead_stop:=true"
    assert "cleaner_ahead_stop:=true" not in scenes.launch_args("lapm")
    assert scenes.launch_args("box") == scenes.LAUNCH_ARGS
    assert scenes.cell_params("box", "lapm") == scenes.BASE
    assert scenes.cell_params("box", "lapa")["clean_box_skip"] == "true"


def test_ahead_truth_ending_early_without_a_remove_record_is_undetermined():
    mv = [*mover(), {"t": 153.0, "ev": "end", "why": "laps_end"}]
    f = aj.facts_of("boxa_1", "boxa", near_truth(t1=100.0), box_events(), pairs(), mv, states_of(BLOCK_AT_BOX),
                    fp=FP, end_why="laps_end")
    assert aj.judge(f)["checks"]["A1_contact_0"] is None


def test_ahead_an_observed_failure_stays_a_failure_despite_data_gaps():
    hit = ahead_facts(truth=near_truth(x_stop=1.33, skip=(20.0, 21.0)))
    assert aj.judge(hit)["checks"]["A1_contact_0"] is False
    spans = [(0.0, "MOVING"), (50.0, "BLOCKED"), (52.0, "MOVING")]
    lap = ahead_facts("lapa", states=states_of(spans, skip=(80.0, 83.0)), events=lap_events())
    assert aj.judge(lap)["checks"]["L1_false_blocked_0"] is False
    no_ev = ahead_facts("lapa", spans=spans, events=[])
    assert aj.judge(no_ev)["checks"]["L1_false_blocked_0"] is False


# ---- 1단계 칸(boxf · lapf, 기준 문서 5절) ----
def done_ev(t, k):
    return (t, "CLEAN_LINE_DONE", C, f"line {k} ({k + 1}/14)")


def boxf_events(skipped=(6, 7), missing=(), t_done=150.0):
    """줄 0~13 가운데 skipped는 못 닦음, missing은 끝 기록 없음, 나머지는 CLEAN_LINE_DONE."""
    ev = [(1.0, "CLEAN_LAP_START", C, "lap 1 from P-1"), line_ev(10, 6),
          (30.0, "BLOCKED_WAIT", C, "stands before something on the way to Q2")]
    ev += [unc(35.0 + k, k) for k in skipped]
    ev += [done_ev(50.0 + k, k) for k in range(14) if k not in skipped and k not in missing]
    ev += [lap_done(t_done, f", uncleaned {list(skipped)}"), (t_done, "CLEAN_LAPS_END", C, "1 laps done, stays at P-1")]
    return ev


def test_stage1_cells_box_and_launch():
    assert scenes.box_for("boxf") is scenes.CART and scenes.box_for("boxa") is scenes.BOX
    assert (2 * scenes.CART.half, 2 * scenes.CART.hy) == pytest.approx((0.12, 0.10))
    assert scenes.CART.height > 0.125 and scenes.CART.xy == scenes.BOX.xy
    for cell in ("boxf", "lapf"):
        args = scenes.launch_args(cell)
        assert "cleaner_ahead_stop:=true" in args and "cleaner_ahead_footprint:=true" in args
        p = scenes.cell_params("box", cell)
        assert p["clean_box_skip"] == "true" and p["clean_box_nav"] == "true" and p["clean_box_stuck_max"] == "3"
    assert "lapf" in scenes.NO_BOX_CELLS and "boxf" not in scenes.NO_BOX_CELLS
    assert "cleaner_ahead_footprint:=true" not in scenes.launch_args("boxa")


def test_stage1_mover_places_the_cart_size():
    import board_mover as bm
    assert "<size>0.12 0.1 0.25</size>" in bm.sdf(scenes.CART)
    assert "<size>0.08 0.08 0.25</size>" in bm.sdf(scenes.BOX)
    assert "box 0.12 x 0.1 x 0.25 m" in bm.plan("boxf_1")[1]


def test_stage1_boxf_pass_uses_the_cart_faces():
    f = ahead_facts("boxf", events=boxf_events())
    r = aj.judge(f)
    assert r["verdict"] == "pass", r["checks"]
    # 카트 서쪽 면 1.353, 몸 앞 1.25
    assert f["blocked_gap"] == pytest.approx(1.353 - 1.25, abs=0.002)
    assert aj.judge(ahead_facts("boxf", events=boxf_events(skipped=(6,))))["verdict"] == "pass"


def test_stage1_boxf_only_lines_6_and_7_may_be_skipped():
    for skipped in ((7,), (6, 8), (6, 7, 2)):
        c = aj.judge(ahead_facts("boxf", events=boxf_events(skipped=skipped)))["checks"]
        assert c["A3_line_skipped"] is False, skipped
    # boxa는 그대로 줄 6만
    ev = box_events()
    ev.insert(5, unc(36.0, 7))
    assert aj.judge(ahead_facts(events=ev))["checks"]["A3_line_skipped"] is False


def test_stage1_boxf_every_other_line_must_be_done():
    c = aj.judge(ahead_facts("boxf", events=boxf_events(missing=(9,))))["checks"]
    assert c["A4_rest_to_end"] is False and c["A3_line_skipped"] is True


def test_stage1_boxf_contact_with_the_cart_fails_a1():
    # x 1.31에서 몸 앞 1.36: 옛 상자(서쪽 면 1.373)에는 안 닿지만 카트(1.353)에는 닿는다
    assert aj.judge(ahead_facts("boxf", events=boxf_events(),
                                truth=near_truth(x_stop=1.31)))["checks"]["A1_contact_0"] is False
    assert aj.judge(ahead_facts(truth=near_truth(x_stop=1.31)))["checks"]["A1_contact_0"] is True


def test_stage1_lapf_is_judged_like_lapa():
    moving = [(0.0, "MOVING")]
    assert aj.judge(ahead_facts("lapf", spans=moving, events=lap_events()))["verdict"] == "pass"
    bad = ahead_facts("lapf", spans=[*moving, (50.0, "BLOCKED"), (52.0, "MOVING")], events=lap_events())
    assert aj.judge(bad)["checks"]["L1_false_blocked_0"] is False


def test_stage1_overall_groups():
    f = [_row("boxf", "pass")] * 5
    lap = [_row("lapf", "pass", 0.90)] * 5 + [_row("lapm", "pass", 0.90)] * 3
    g = ("G-F", "G-LF")
    out = aj.overall_of([*f, *lap], groups=g)
    assert out["G-F"] == ("pass", 5) and out["G-LF"][0] == "pass"
    assert "G-A" not in out and "G-L" not in out
    assert aj.overall_of([*f, *lap], full=True, groups=g).keys() == {"G-F", "G-LF"}
    low = [_row("lapf", "pass", 0.899)] * 5 + [_row("lapm", "pass", 0.90)] * 3
    assert aj.overall_of(low, groups=g)["G-LF"][0] == "fail"
    assert aj.overall_of(f[:4], full=True, groups=g)["G-LF"][0] == "undetermined"
    # 옛 묶음(기본 groups)은 lapm만으로 G-LF를 부르지 않는다
    old = [_row("lapa", "pass", 0.90)] * 5 + [_row("lapm", "pass", 0.90)] * 3
    assert "G-LF" not in aj.overall_of(old)


def test_stage1_overall_counts_only_the_chosen_groups():
    # 옛 boxa 판이 섞여 들어와도 고르지 않은 G-A는 종합에 넣지 않는다
    mixed = [_row("boxf", "pass")] * 5 + [_row("boxa", "fail")] + [_row("lapf", "pass", 0.9)] * 5 \
        + [_row("lapm", "pass", 0.9)] * 3 + [_row("lapa", "undetermined")]
    out = aj.overall_of(mixed, full=True, groups=("G-F", "G-LF"))
    assert out.keys() == {"G-F", "G-LF"} and out["G-F"][0] == "pass" and out["G-LF"][0] == "pass"


# ---- 1단계 고침 2 칸(boxr · lapr, 기준 문서 6절): 결함 고침 + 바퀴 끝 재시도 ----
def test_stage1b_cells_add_the_retry_key():
    assert scenes.box_for("boxr") is scenes.CART
    for cell in ("boxr", "lapr"):
        assert "cleaner_ahead_footprint:=true" in scenes.launch_args(cell)
        p = scenes.cell_params("box", cell)
        assert p["clean_box_retry"] == "true" and p["clean_box_nav"] == "true" and p["clean_box_stuck_max"] == "3"
    assert "clean_box_retry" not in scenes.cell_params("box", "boxf")
    assert "lapr" in scenes.NO_BOX_CELLS and "boxr" not in scenes.NO_BOX_CELLS
    assert "clean_box_retry" in scenes.NEW_KEYS


def test_stage1b_boxr_is_judged_like_boxf():
    assert aj.judge(ahead_facts("boxr", events=boxf_events()))["verdict"] == "pass"
    for skipped in ((7,), (6, 8)):
        c = aj.judge(ahead_facts("boxr", events=boxf_events(skipped=skipped)))["checks"]
        assert c["A3_line_skipped"] is False, skipped
    assert aj.judge(ahead_facts("boxr", events=boxf_events(missing=(9,))))["checks"]["A4_rest_to_end"] is False


def test_stage1b_a_line_cleaned_by_the_lap_end_retry_is_not_skipped():
    # 줄 8: 시작점 전에 막혀 미뤘다가(CLEAN_LINE_RETRY_LATER) 바퀴 끝에 닦았다(CLEAN_LINE_DONE)
    ev = boxf_events()
    ev.insert(5, (40.0, "CLEAN_LINE_RETRY_LATER", C,
                  "line 8: blocked for 2 s on the way to its start, box at (1.363, 0.588), "
                  "tries again at the end of the lap"))
    ev.insert(-2, (140.0, "CLEAN_LINE_RETRY", C, "line 8: tries again from (0.700, 0.240) by a Nav2 goal to its start"))
    f = ahead_facts("boxr", events=ev)
    assert f["uncleaned_lines"] == [6, 7] and 8 in f["done_lines"]
    assert aj.judge(f)["verdict"] == "pass"


def test_stage1b_retry_uncleaned_details_parse():
    for why in ("Nav2 goal to the line start failed (NAV_FAILED) after the lap-end retry",
                "blocked for 2 s after the lap-end retry", "the lap ended before its lap-end retry"):
        d = f"line 8 (1.163, 0.537)-(0.663, 0.537), 0.50 m left uncleaned: {why}, box at (1.363, 0.588)"
        [u] = gc.uncleaned_lines([(1.0, "CLEAN_LINE_UNCLEANED", C, d)], C)
        assert u["line"] == 8 and u["box"] == pytest.approx((1.363, 0.588)), why


def test_stage1b_lapr_and_groups():
    moving = [(0.0, "MOVING")]
    assert aj.judge(ahead_facts("lapr", spans=moving, events=lap_events()))["verdict"] == "pass"
    bad = ahead_facts("lapr", spans=[*moving, (50.0, "BLOCKED"), (52.0, "MOVING")], events=lap_events())
    assert aj.judge(bad)["checks"]["L1_false_blocked_0"] is False
    rows = [_row("boxr", "pass")] * 5 + [_row("lapr", "pass", 0.9)] * 5 + [_row("lapm", "pass", 0.9)] * 3 \
        + [_row("boxf", "fail")] * 2
    out = aj.overall_of(rows, full=True, groups=("G-R", "G-LR"))
    assert out.keys() == {"G-R", "G-LR"} and out["G-R"] == ("pass", 5) and out["G-LR"][0] == "pass"


# ---- 2단계 줄 복귀 칸(boxj, 기준 문서 7절): 1단계 고침 2 값 + 줄 복귀 ----
def test_stage2_cell_adds_the_rejoin_key():
    assert scenes.box_for("boxj") is scenes.CART
    assert "cleaner_ahead_footprint:=true" in scenes.launch_args("boxj")
    p = scenes.cell_params("box", "boxj")
    assert p["clean_box_rejoin"] == "true" and p["clean_box_retry"] == "true" and p["clean_box_nav"] == "true"
    assert "clean_box_rejoin" not in scenes.cell_params("box", "boxr")
    assert "boxj" not in scenes.NO_BOX_CELLS and "clean_box_rejoin" in scenes.NEW_KEYS


def _rejoin_ev(k, lo, hi, t):
    return [(t, "CLEAN_REJOIN", C, f"line {k}: rejoins at ({hi:.3f}, 0.638) by a Nav2 goal, clear on the "
                                   "robot's costmap, box at (1.353, 0.638)"),
            (t, "CLEAN_LINE_SKIPPED", C, f"line {k} ({lo:.3f}, 0.638)-({hi:.3f}, 0.638), {hi - lo:.2f} m "
                                         "skipped around the box, box at (1.353, 0.638)")]


def test_stage2_a_rejoined_box_line_is_not_required_to_be_uncleaned():
    ev = boxf_events(skipped=(7,))
    ev[3:3] = _rejoin_ev(6, 1.30, 1.58, 34.0)
    f = ahead_facts("boxj", events=ev)
    assert f["uncleaned_lines"] == [7] and 6 in f["done_lines"]
    assert f["skipped_parts"] == [(6, pytest.approx(0.28))] and f["n_rejoin"] == 1
    assert aj.judge(f)["verdict"] == "pass"
    assert aj.judge(ahead_facts("boxj", events=boxf_events(skipped=())))["verdict"] == "pass"
    # boxr는 그대로 상자 줄을 못 닦음으로 적어야 한다
    assert aj.judge(ahead_facts("boxr", events=ev))["checks"]["A3_line_skipped"] is False


def test_stage2_boxj_keeps_the_other_items():
    for skipped in ((8,), (6, 8)):
        c = aj.judge(ahead_facts("boxj", events=boxf_events(skipped=skipped)))["checks"]
        assert c["A3_line_skipped"] is False, skipped
    assert aj.judge(ahead_facts("boxj", events=boxf_events(missing=(9,))))["checks"]["A4_rest_to_end"] is False
    assert set(aj.EARLY["boxj"]) == set(aj.BOX_KEYS)


def test_stage2_group():
    rows = [_row("boxj", "pass")] * 5 + [_row("boxr", "fail")] * 2
    out = aj.overall_of(rows, full=True, groups=("G-J",))
    assert out == {"G-J": ("pass", 5)}


# ---- 상자 놓기 신호: 바퀴 시작 사건을 놓쳐도 첫 나가기 다리로 놓는다(2단계 판부터) ----
def test_board_mover_triggers_on_the_lap_start_or_the_first_out_leg():
    import board_mover as bm
    t = scenes.CART.trigger
    assert bm.is_trigger(t, C, "lap 1, 14 lines (0 gaps)", t)
    assert bm.is_trigger("CLEAN_SENT", C, "out to clean_start, holds ['P-1', 'E-1']", t)
    assert not bm.is_trigger("CLEAN_SENT", C, "line 0 to clean_line_0, holds []", t)
    assert not bm.is_trigger("CLEAN_SENT", "pode1", "out to clean_start, holds []", t)


# ---- 1단계 고침 3 칸(boxq · lapq, 기준 문서 8절): 1단계 고침 2 값 + Nav2 다리 바로 버림 ----
def test_stage1c_cells_add_the_nav_quit_key():
    assert scenes.box_for("boxq") is scenes.CART
    for cell in ("boxq", "lapq"):
        assert "cleaner_ahead_footprint:=true" in scenes.launch_args(cell)
        p = scenes.cell_params("box", cell)
        assert p["clean_box_nav_quit"] == "true" and p["clean_box_retry"] == "true"
        assert p["clean_box_nav"] == "true" and p["clean_box_stuck_max"] == "3"
        assert "clean_box_rejoin" not in p or p["clean_box_rejoin"] != "true"
    assert "clean_box_nav_quit" not in scenes.cell_params("box", "boxr")
    assert "lapq" in scenes.NO_BOX_CELLS and "boxq" not in scenes.NO_BOX_CELLS
    assert "clean_box_nav_quit" in scenes.NEW_KEYS


def test_stage1c_boxq_is_judged_like_boxr():
    assert aj.judge(ahead_facts("boxq", events=boxf_events()))["verdict"] == "pass"
    for skipped in ((7,), (6, 8), (6, 7, 9)):
        c = aj.judge(ahead_facts("boxq", events=boxf_events(skipped=skipped)))["checks"]
        assert c["A3_line_skipped"] is False, skipped
    assert aj.judge(ahead_facts("boxq", events=boxf_events(missing=(9,))))["checks"]["A4_rest_to_end"] is False


def test_stage1c_lapq_and_groups():
    moving = [(0.0, "MOVING")]
    assert aj.judge(ahead_facts("lapq", spans=moving, events=lap_events()))["verdict"] == "pass"
    bad = ahead_facts("lapq", spans=[*moving, (50.0, "BLOCKED"), (52.0, "MOVING")], events=lap_events())
    assert aj.judge(bad)["checks"]["L1_false_blocked_0"] is False
    rows = [_row("boxq", "pass")] * 5 + [_row("lapq", "pass", 0.9)] * 5 + [_row("lapm", "pass", 0.9)] * 3 \
        + [_row("boxr", "fail")] * 2 + [_row("lapr", "pass", 0.1)] * 5
    out = aj.overall_of(rows, full=True, groups=("G-Q", "G-LQ"))
    assert out.keys() == {"G-Q", "G-LQ"} and out["G-Q"] == ("pass", 5) and out["G-LQ"][0] == "pass"
    # 덮음 허용 오차 0.005(G-LQ만, 판 전 사용자 결정)

    def lq(cov):
        rows = [_row("lapq", "pass", cov)] * 5 + [_row("lapm", "pass", 0.9)] * 3
        return aj.overall_of(rows, full=True, groups=("G-LQ",))["G-LQ"][0]
    assert lq(0.896) == "pass" and lq(0.8952) == "pass" and lq(0.894) == "fail" and lq(0.89) == "fail"
    lr = [_row("lapr", "pass", 0.899)] * 5 + [_row("lapm", "pass", 0.9)] * 3
    assert aj.overall_of(lr, full=True, groups=("G-LR",))["G-LR"][0] == "fail"  # G-LR는 오차 없음 그대로
