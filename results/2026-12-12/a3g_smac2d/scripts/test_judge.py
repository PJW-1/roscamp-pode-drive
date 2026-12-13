"""A3g + NavFn / Smac 2D 판정 도구 시험(가짜 판 행 · 가짜 구간 기록).
  python3 -m pytest -q results/2026-12-12/a3g_smac2d/scripts/test_judge.py"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import judge as jd  # noqa: E402

N, S = jd.NAVFN, jd.SMAC


# ---- 판 행으로 judge()만 ----
def row(ok=True, body=0.02, blocked=0, cart=None, corner=0.05, turns=0, time=20.0, cart_missing=False):
    return {"ok": ok, "cart_missing": cart_missing, "contact": None if body is None else body <= 0.0, "body_min_m": body, "blocked": blocked,
            "cart_min_m": cart, "corner_min_m": corner, "turns_in_drive": turns, "time_s": time,
            "stops_over_0p5": 0, "collisions": 0, "ahead_n": 0, "turn_s": 0.0, "clear_v": None, "clear_n": 0}


def base():
    """후보가 되는 칸 열두 개: Smac 2D는 회전 0 · 19 s, NavFn은 회전 1 · 20 s."""
    cells = {}
    for sc in jd.SCENES:
        cart = 0.05 if sc in ("e3q2_cart_aisle", "e3q2_cart_side", "tb_drop") else None
        cells[(sc, N)] = {"state": "done", "rows": [row(cart=cart, turns=1) for _ in range(5)], "info": {}}
        cells[(sc, S)] = {"state": "done", "rows": [row(cart=cart, time=19.0) for _ in range(5)], "info": {}}
    return cells


def verdict(cells):
    return jd.judge(cells)["verdict"]


def test_base_is_candidate():
    res = jd.judge(base())
    assert (res["verdict"], res["code"], res["c1"], res["c2"], res["c3"]) == ("후보", 0, True, True, True)
    assert res["turns"] == {N: 6 * 5, S: 0}


def test_contact_at_exactly_zero_fails_safety():
    c = base()
    c[("me_q2", S)]["rows"][2] = row(body=0.0, time=19.0)
    res = jd.judge(c)
    assert (res["verdict"], res["c1"]) == ("후보 아님", False)
    c[("me_q2", S)]["rows"][2] = row(body=0.0001, time=19.0)  # 5 mm 안이어도 0보다 크면 접촉 아님
    assert verdict(c) == "후보"


def test_safety_failures_and_navfn_failures_only_recorded():
    for bad in (row(ok=False, time=19.0), row(blocked=1, time=19.0)):
        c = base()
        c[("oo_oi", S)]["rows"][0] = bad
        assert verdict(c) == "후보 아님"
    c = base()  # NavFn 칸의 접촉 · 실패 · 10 s 멈춤은 기록만
    c[("oo_oi", N)]["rows"][0] = row(body=-0.01, turns=1)
    c[("oo_oi", N)]["rows"][1] = row(ok=False, turns=1, blocked=2)
    assert verdict(c) == "후보"


@pytest.mark.parametrize("key", ["corner", "cart"])
def test_distance_tolerance_edge(key):
    c = base()
    c[("e3q2_cart_side", N)]["rows"][0] = row(turns=1, **{"cart": 0.05, "corner": 0.05, key: 0.020})
    c[("e3q2_cart_side", S)]["rows"][3] = row(time=19.0, **{"cart": 0.05, "corner": 0.05, key: 0.015})
    assert verdict(c) == "후보"  # 0.015 = 0.020 − 0.005, 경계는 채움
    for low in (0.0149, 0.0149999995):  # 0.005를 조금이라도 넘게 줄면 미달(허용 오차 없음)
        c[("e3q2_cart_side", S)]["rows"][3] = row(time=19.0, **{"cart": 0.05, "corner": 0.05, key: low})
        res = jd.judge(c)
        assert (res["verdict"], res["safety"]["e3q2_cart_side"]["ok"]) == ("후보 아님", False)


def test_turns_strictly_fewer():
    c = base()
    for sc in jd.SCENES:
        c[(sc, S)]["rows"] = [row(time=19.0, turns=1, cart=r["cart_min_m"]) for r in c[(sc, S)]["rows"]]
    res = jd.judge(c)
    assert (res["verdict"], res["c2"]) == ("후보 아님", False)  # 30 = 30은 못 채움
    c[("me_q2", S)]["rows"][0] = row(time=19.0, turns=0)
    assert verdict(c) == "후보"


def test_time_sum_less_or_equal():
    c = base()
    for sc in jd.SCENES:
        c[(sc, S)]["rows"] = [row(time=20.0, cart=r["cart_min_m"]) for r in c[(sc, S)]["rows"]]
    assert verdict(c) == "후보"  # 같으면 채움
    c[("tb_drop", S)]["rows"][0] = row(time=20.5, cart=0.05)
    res = jd.judge(c)
    assert (res["verdict"], res["c3"]) == ("후보 아님", False)
    # 실패한 NavFn 판의 시간은 평균에 들지 않는다
    c = base()
    c[("me_q2", N)]["rows"][0] = row(ok=False, time=5.0, turns=1)
    assert jd.judge(c)["times"][N] == pytest.approx(6 * 20.0)


def test_missing_compute_ms_is_undecidable():
    c = base()
    c[("oi_me", N)]["rows"][4] = row(turns=None)
    res = jd.judge(c)
    assert (res["verdict"], res["code"], res["c2"]) == ("판정 불가", 2, None)


def test_navfn_without_success_is_undecidable():
    c = base()
    c[("oi_me", N)]["rows"] = [row(ok=False, turns=1) for _ in range(5)]
    res = jd.judge(c)
    assert (res["verdict"], res["c1"], res["c3"]) == ("판정 불가", True, None)


def test_short_cells_and_early_stop():
    c = base()  # NavFn 칸 유효 4판: 판정 불가
    c[("me_q2", N)]["rows"].pop()
    assert verdict(c) == "판정 불가"
    c = base()  # 조기 종료한 NavFn 칸, 유효 판 3개가 실패: 판정 불가(다시 돌지 않음)
    c[("me_q2", N)] = {"state": "early", "rows": [row(ok=False, turns=1)] * 3, "info": {}}
    assert jd.judge(c)["code"] == 2
    assert [x["run"] for x in jd.reruns(c)] == [None]
    c = base()  # 조기 종료한 NavFn 칸, 유효 판에 실패 없음(실패는 모두 무효 판): 모자란 판을 _r1로
    c[("me_q2", N)] = {"state": "early", "rows": [row(turns=1)], "info": {"invalid": [0, 1, 2]}}
    assert jd.judge(c)["code"] == 2
    assert [(x["run"], x["n"]) for x in jd.reruns(c)] == [("me_q2__navfn_r1", 4)]
    c = base()  # 조기 종료한 Smac 2D 칸, 유효 판 실패: 1번 실패 → 후보 아님, 다시 돌지 않음
    c[("me_q2", S)] = {"state": "early", "rows": [row(ok=False, time=19.0)] * 3, "info": {}}
    res = jd.judge(c)
    assert (res["verdict"], res["c1"]) == ("후보 아님", False)
    assert "실패 3판" in res["safety"]["me_q2"]["fails"]
    assert [x["run"] for x in jd.reruns(c)] == [None]
    c = base()  # 조기 종료한 Smac 2D 칸, 실패가 모두 무효 판: 판정 불가, 모자란 판을 다시
    c[("me_q2", S)] = {"state": "early", "rows": [], "info": {"invalid": [0, 1, 2]}}
    assert verdict(c) == "판정 불가"
    assert [(x["run"], x["n"]) for x in jd.reruns(c)] == [("me_q2__smac2d_r1", 5)]
    c = base()  # Smac 2D 칸 유효 4판(실패 없음): 판정 불가
    c[("me_q2", S)]["rows"].pop()
    assert verdict(c) == "판정 불가"


def test_missing_cart_track_is_undecidable():
    c = base()
    c[("tb_drop", N)]["rows"][1] = row(turns=1, cart=None, cart_missing=True)
    res = jd.judge(c)
    assert res["verdict"] == "판정 불가" and any("카트 궤적" in x for x in res["undecidable"])


def test_navfn_missing_cart_track_does_not_confirm_a_cart_distance_failure():
    c = base()  # 카트 궤적이 없는 NavFn 판의 카트 거리는 모른다: 나머지 4판 최솟값으로 미달을 확정하지 않는다
    c[("tb_drop", N)]["rows"][1] = row(turns=1, cart=None, cart_missing=True)
    c[("tb_drop", S)]["rows"][0] = row(time=19.0, cart=0.04)
    res = jd.judge(c)
    assert (res["verdict"], res["safety"]["tb_drop"]["ok"]) == ("판정 불가", None)


def test_navfn_short_distance_failure_is_not_final():
    c = base()  # NavFn 칸이 4판이면 NavFn 최솟값이 더 내려갈 수 있어 거리 미달은 확정이 아니다
    c[("me_q2", N)]["rows"].pop()
    c[("me_q2", S)]["rows"][0] = row(time=19.0, corner=0.01)
    res = jd.judge(c)
    assert (res["verdict"], res["safety"]["me_q2"]["ok"]) == ("판정 불가", None)


# ---- 가짜 구간 기록으로 폴더부터 끝 코드까지 ----
DT = 0.05


def fake_rec(scene, rep, turns=0, v=0.1, wall_scale=1.0, t0=10.0):
    """출발에서 goal까지 곧게 v로 간다(MPPI 명령). turns번 가운데쯤에서 1 s 제자리 회전(compute_ms 없음)."""
    cfg = jd.mv.load(jd.SCENE_DIR / f"{scene}.yaml")
    st, gl = cfg["start"], cfg["goal"]
    dist = math.hypot(gl["x"] - st["x"], gl["y"] - st["y"])
    ux, uy = (gl["x"] - st["x"]) / dist, (gl["y"] - st["y"]) / dist
    n_drive = round(dist / v / DT)
    cmd, compute, truth = [], [], []
    t, x, y = t0, st["x"], st["y"]
    for k in range(n_drive):
        rot = turns and k in [round(n_drive * (i + 1) / (turns + 1)) for i in range(turns)]
        if rot:
            for _ in range(20):
                cmd.append([t, 0.0, 1.0])
                truth.append([t, x, y, 0.0])
                t += DT
            cmd.append([t, v, 0.0])  # 회전 조각을 끊는 MPPI 명령
            compute.append([t - 0.005, jd.A3G, 10.0])
        cmd.append([t, v, 0.0])
        compute.append([t - 0.005, jd.A3G, 10.0])
        truth.append([t, x, y, 0.0])
        x, y, t = x + ux * v * DT, y + uy * v * DT, t + DT
    truth.append([t, gl["x"], gl["y"], 0.0])
    names = cfg["scenarios"][scene]
    movers = [[r[0]] + [[5.0 + i, 5.0, 0.0] for i in range(len(names))] for r in truth] if names else []
    path = [[st["x"], st["y"]], [gl["x"], gl["y"]]]
    return {"scenario": scene, "controller": jd.A3G, "repeat": rep, "status": "SUCCEEDED", "t_start": t0,
            "t_end": t, "wall_s": (t - t0) * wall_scale, "wall_t0": 1000.0, "truth": truth, "cmd": cmd,
            "compute": compute, "kept": [[t0 + 0.01, path]], "scan_min": [[r[0], 0.12] for r in truth],
            "plans": [[t0, path]], "movers": movers, "movers_names": names, "goal": gl, "start_cfg": st,
            "start_pose": [st["x"], st["y"], math.radians(st["yaw_deg"])], "leg": "", "retried": False,
            "pose_errors": 0, "start_ok": True}


def write_cell(root, cell, recs, flag="DONE"):
    d = root / cell / "legs"
    d.mkdir(parents=True)
    for r in recs:
        (d / f"{r['scenario']}_{r['controller']}_{r['repeat']}.json").write_text(json.dumps(r), encoding="utf-8")
    if flag:
        (root / cell / flag).touch()


@pytest.fixture
def open_arena(monkeypatch):
    """진열대 · 벽 없음, 모서리 하나는 멀리: 곧은 가짜 길이 닿지 않게."""
    monkeypatch.setattr(jd.mt, "arena_rects", lambda *a: [])
    monkeypatch.setattr(jd.gz, "shelf_corners", lambda *a: [(3.0, 3.0)])


def make_root(root, skip=()):
    for sc in jd.SCENES:
        for k in jd.SETTINGS:
            if (sc, k) in skip:
                continue
            write_cell(root, jd.cell_name(sc, k), [fake_rec(sc, r, turns=1 if k == N else 0) for r in range(5)])


def test_folder_candidate_and_outputs(tmp_path, open_arena, capsys):
    make_root(tmp_path / "sim")
    out = tmp_path / "out"
    assert jd.main(["--root", str(tmp_path / "sim"), "--out", str(out)]) == 0
    js = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    assert js["verdict"] == "후보" and js["turns"] == {N: 30, S: 0} and len(js["legs"]) == 60
    leg = js["legs"][0]
    assert leg["contact"] is False and leg["clear_n"] > 0 and leg["clear_v"] == pytest.approx(0.1)
    assert "전체 판정: **후보**" in (out / "summary.md").read_text(encoding="utf-8")
    capsys.readouterr()
    assert jd.main(["--root", str(tmp_path / "sim"), "--cell", "me_q2__navfn"]) == 0
    assert "me_q2__navfn: 상태 done, 유효 5판" in capsys.readouterr().out


def test_folder_invalid_and_missing_legs_filled_from_r1(tmp_path, open_arena, capsys):
    root = tmp_path / "sim"
    cell = "e3q2_cart_aisle__smac2d"
    make_root(root, skip={("e3q2_cart_aisle", S)})
    recs = [fake_rec("e3q2_cart_aisle", r) for r in range(4)]  # 4번 판은 기록이 없음(가드 멈춤 꼴)
    recs[2]["wall_s"] = (recs[2]["t_end"] - recs[2]["t_start"]) / 0.85  # 실시간 비 0.85 < 0.9
    recs[1]["wall_s"] = None  # 실시간 비를 셀 수 없음
    recs[3]["truth"] = recs[3]["truth"][:-40]  # 참 자세가 구간 끝을 덮지 못함
    write_cell(root, cell, recs, flag=None)
    out = tmp_path / "out"
    assert jd.main(["--root", str(root), "--out", str(out)]) == 2
    js = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    assert js["cells"][cell]["n"] == 1
    assert [(x["run"], x["n"]) for x in js["reruns"]] == [(f"{cell}_r1", 4)]
    assert f"RERUN {cell}_r1 4" in capsys.readouterr().out
    r1 = [fake_rec("e3q2_cart_aisle", r) for r in range(5)]
    r1[0]["wall_s"] *= 2  # _r1의 무효 판은 건너뛰고 다음 유효 판으로 채운다
    write_cell(root, f"{cell}_r1", r1)
    assert jd.main(["--root", str(root), "--out", str(out)]) == 0
    rows, _ = jd.cell_rows(root, "e3q2_cart_aisle", S)
    assert [(r["repeat"], r["source"]) for r in rows] == [(0, cell)] + [(k, f"{cell}_r1") for k in (1, 2, 3, 4)]


def test_folder_early_stop_and_missing_compute(tmp_path, open_arena):
    root = tmp_path / "sim"
    make_root(root)
    out = tmp_path / "out"
    # compute_ms가 없는 유효 판 하나: 판정 불가
    p = root / "oo_oi__navfn" / "legs" / f"oo_oi_{jd.A3G}_3.json"
    r = json.loads(p.read_text(encoding="utf-8"))
    r["compute"] = []
    p.write_text(json.dumps(r), encoding="utf-8")
    assert jd.main(["--root", str(root), "--out", str(out)]) == 2
    p.write_text(json.dumps(fake_rec("oo_oi", 3, turns=1)), encoding="utf-8")
    assert jd.main(["--root", str(root), "--out", str(out)]) == 0
    # 조기 종료한 Smac 2D 칸(앞 3판 같은 실패, 유효 판): 후보 아님
    d = root / "oo_oi__smac2d"
    for k in (3, 4):
        (d / "legs" / f"oo_oi_{jd.A3G}_{k}.json").unlink()
    for k in range(3):
        q = d / "legs" / f"oo_oi_{jd.A3G}_{k}.json"
        r = json.loads(q.read_text(encoding="utf-8"))
        r["status"] = "ABORTED"
        q.write_text(json.dumps(r), encoding="utf-8")
    (d / "DONE").unlink()
    (d / "EARLY_STOP").touch()
    assert jd.main(["--root", str(root), "--out", str(out)]) == 1


def test_folder_cart_track_outside_the_leg_counts_as_missing(tmp_path, open_arena):
    root = tmp_path / "sim"
    make_root(root)
    out = tmp_path / "out"
    p = root / "tb_drop__smac2d" / "legs" / f"tb_drop_{jd.A3G}_2.json"
    r = json.loads(p.read_text(encoding="utf-8"))
    r["movers"] = [[r["t_start"] - 1.0] + r["movers"][0][1:]]  # 카트 위치가 구간 앞 한 점뿐
    p.write_text(json.dumps(r), encoding="utf-8")
    assert jd.main(["--root", str(root), "--out", str(out)]) == 2
    rows, _ = jd.cell_rows(root, "tb_drop", S)
    assert rows[2]["cart_missing"] and rows[2]["cart_min_m"] is None and rows[2]["contact"] is None
    assert rows[2]["body_min_m"] is None  # 몸 거리도 빈 구간의 카트 자리를 빌려 쓴 값이라 모른다
    md = (out / "summary.md").read_text(encoding="utf-8")
    assert "| tb_drop | A3g + Smac 2D | 끝남 | 5 | 5 | 0 (모름 1) |" in md  # 접촉 0판으로만 보이지 않게
    assert "0.050 (궤적 없는 판 1)" not in md and "(궤적 없는 판 1)" in md
    r["movers"] = [m for m in fake_rec("tb_drop", 2)["movers"] if m[0] < r["t_end"] - 1.0]  # 구간 끝 1 s가 빔
    p.write_text(json.dumps(r), encoding="utf-8")
    assert jd.main(["--root", str(root), "--out", str(out)]) == 2
    p.write_text(json.dumps(fake_rec("tb_drop", 2)), encoding="utf-8")
    assert jd.main(["--root", str(root), "--out", str(out)]) == 0
