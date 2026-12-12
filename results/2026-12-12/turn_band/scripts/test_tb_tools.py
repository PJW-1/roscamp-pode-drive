"""감속 회전 구간 판 도구 시험(가짜 구간 기록). python3 -m pytest -q results/2026-12-12/turn_band/scripts"""
from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tb_check  # noqa: E402
import tb_judge as tj  # noqa: E402

DT = 0.05
GOAL = {"x": 1.645, "y": 0.55, "yaw_deg": 0}


def fake_rec(ctl, rep, segs, t0=10.0, x0=0.49, y=0.55):
    """segs: [(초, v, w, mppi 여부, 경로 도착 여부)]. 로봇은 y에서 동쪽으로 v만큼 간다(방향은 무시)."""
    cmd, compute, truth, kept, movers = [], [], [], [], []
    t, x = t0, x0
    path = [[x0, y], [GOAL["x"], y]]
    kept.append([t0 + 0.01, path])
    for dur, v, w, mppi, arrive in segs:
        if arrive:
            kept.append([t - 0.1, path])
        for _ in range(round(dur / DT)):
            cmd.append([t, v, w])
            if mppi:
                compute.append([t - 0.005, ctl, 10.0])
            truth.append([t, x, y, 0.0])
            movers.append([t, [0.9, 1.4, 0.0]])
            x += v * DT
            t += DT
    truth.append([t, x, y, 0.0])
    return {"scenario": "tb_drop", "controller": ctl, "repeat": rep, "status": "SUCCEEDED", "t_start": t0,
            "t_end": t, "wall_s": t - t0, "truth": truth, "cmd": cmd, "compute": compute, "kept": kept,
            "scan_min": [[r[0], 0.3] for r in truth], "plans": [[t0, path]], "movers": movers,
            "movers_names": ["tb_cart"], "goal": GOAL, "start_pose": [x0, y, 0.0], "leg": "", "retried": False}


DRIVE = 1.155 / 0.1  # 0.49 → 1.645 at 0.1 m/s
START_TURN = (0.5, 0.0, 1.0, False, False)


def a3g_segs():
    # 출발 회전, 주행, 가던 중 회전(새 경로 뒤) 1 s, 주행, 0.8 s 멈춤, 남은 주행, 도착 회전(goal 안)
    return [START_TURN, (4.0, 0.1, 0.0, True, False), (1.0, 0.0, 1.0, False, True),
            (3.0, 0.1, 0.0, True, False), (0.8, 0.0, 0.0, True, False), (DRIVE - 7.0, 0.1, 0.0, True, False),
            (0.5, 0.0, 1.0, False, False)]


def tb_segs():
    return [START_TURN, (DRIVE, 0.1, 0.0, True, False)]


def test_in_drive_turns_skip_start_and_goal():
    assert tj.in_drive_turns(fake_rec(tj.A3G, 0, a3g_segs())) == 1
    assert tj.in_drive_turns(fake_rec(tj.TB, 0, tb_segs())) == 0
    # 경로 도착과 묶이지 않은 회전(other, 구간의 제자리 회전 꼴)도 센다
    segs = [START_TURN, (3.0, 0.1, 0.0, True, False), (0.6, 0.0, -1.0, False, False), (DRIVE - 3.0, 0.1, 0.0, True, False)]
    assert tj.in_drive_turns(fake_rec(tj.TB, 0, segs)) == 1
    # 구간 명령(v > 0, compute_ms 없음)은 제자리 회전이 아니다
    segs = [START_TURN, (3.0, 0.1, 0.0, True, False), (1.0, 0.06, 1.0, False, False), (DRIVE - 3.6, 0.1, 0.0, True, False)]
    assert tj.in_drive_turns(fake_rec(tj.TB, 0, segs)) == 0


def test_in_drive_turns_unknown_without_compute():
    r = fake_rec(tj.A3G, 0, a3g_segs())
    r["compute"] = []
    assert tj.in_drive_turns(r) is None


def test_long_stops_threshold_and_arrival():
    assert tj.long_stops(fake_rec(tj.A3G, 0, a3g_segs()), 0.3, 0.10) == 1
    short = [START_TURN, (4.0, 0.1, 0.0, True, False), (0.4, 0.0, 0.0, True, False), (DRIVE - 4.0, 0.1, 0.0, True, False)]
    assert tj.long_stops(fake_rec(tj.A3G, 0, short), 0.3, 0.10) == 0
    slow_w = [START_TURN, (4.0, 0.1, 0.0, True, False), (0.8, 0.0, 0.2, True, False), (DRIVE - 4.0, 0.1, 0.0, True, False)]
    assert tj.long_stops(fake_rec(tj.A3G, 0, slow_w), 0.3, 0.10) == 1  # |w| < turn_wz면 멈춤
    at_goal = [START_TURN, (DRIVE, 0.1, 0.0, True, False), (2.0, 0.0, 0.0, True, False)]
    assert tj.long_stops(fake_rec(tj.A3G, 0, at_goal), 0.3, 0.10) == 0
    # 첫 움직임 전 0 명령은 세지 않는다
    wait = [(2.0, 0.0, 0.0, True, False), (DRIVE, 0.1, 0.0, True, False)]
    assert tj.long_stops(fake_rec(tj.A3G, 0, wait), 0.3, 0.10) == 0


def stats(**kw):
    s = {"n": 5, "ok": 5, "turns": 6, "stops": 3, "collisions": 0, "gap_min": 0.03, "time_mean": 20.0}
    s.update(kw)
    return s


def test_judge_rules():
    items, grade = tj.judge(stats(), stats(turns=2, stops=1, time_mean=19.0))
    assert grade == "통과", items
    _, grade = tj.judge(stats(), stats(turns=6, stops=1))  # 회전이 적지 않음
    assert grade == "미달"
    _, grade = tj.judge(stats(), stats(turns=2, stops=1, collisions=1))
    assert grade == "미달"
    _, grade = tj.judge(stats(), stats(turns=2, stops=1, gap_min=0.0249))  # 0.03 − 0.005 아래
    assert grade == "미달"
    _, grade = tj.judge(stats(), stats(turns=2, stops=1, gap_min=0.025))
    assert grade == "통과"
    _, grade = tj.judge(stats(), stats(turns=2, stops=1, time_mean=20.01))
    assert grade == "미달"
    _, grade = tj.judge(stats(), stats(turns=2, stops=1, ok=4))  # 조임: 성공 5/5
    assert grade == "미달"
    items, grade = tj.judge(stats(turns=0), stats(turns=0, stops=1))
    assert grade == "판정 못 함" and "회전을 만들지 못함" in items["가던 중 제자리 회전 < A3g"][1]
    items, grade = tj.judge(stats(stops=0), stats(turns=2, stops=0))
    assert grade == "판정 못 함" and items["0.5 s 넘는 멈춤 < A3g"][0] is None
    _, grade = tj.judge(stats(n=4), stats(turns=2, stops=1))
    assert grade == "판정 못 함"
    _, grade = tj.judge(stats(stops=0), stats(turns=2, stops=0, collisions=1))  # 본 실패가 먼저
    assert grade == "미달"


def write_cell(root: Path, recs):
    d = root / tj.CELL / "legs"
    d.mkdir(parents=True)
    for r in recs:
        (d / f"tb_drop_{r['controller']}_{r['repeat']}.json").write_text(json.dumps(r), encoding="utf-8")


def test_end_to_end_fake_cell(tmp_path):
    recs = [fake_rec(tj.A3G, k, a3g_segs()) for k in range(5)] + [fake_rec(tj.TB, k, tb_segs()) for k in range(5)]
    write_cell(tmp_path / "sim", recs)
    out = tmp_path / "judge"
    assert tj.main(["--root", str(tmp_path / "sim"), "--out", str(out)]) == 0
    s = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    assert s["A3g"]["turns"] == 5 and s["TB"]["turns"] == 0
    assert s["A3g"]["stops"] == 5 and s["TB"]["stops"] == 0
    assert s["TB"]["ok"] == 5 and s["TB"]["collisions"] == 0
    assert s["grade"] == "통과", s["items"]
    assert "등급: 통과" in (out / "summary.md").read_text(encoding="utf-8")


def test_end_to_end_slow_leg_needs_supplement(tmp_path):
    recs = [fake_rec(tj.A3G, k, a3g_segs()) for k in range(5)] + [fake_rec(tj.TB, k, tb_segs()) for k in range(5)]
    recs[-1]["wall_s"] *= 2  # 실시간 비 0.5: 빠지고 보충 칸이 없어 TB 4판
    write_cell(tmp_path / "sim", recs)
    out = tmp_path / "judge"
    tj.main(["--root", str(tmp_path / "sim"), "--out", str(out)])
    s = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    assert s["TB"]["n"] == 4 and s["grade"] == "판정 못 함"


def test_unknown_rtf_leg_is_not_valid(tmp_path):
    recs = [fake_rec(tj.A3G, k, a3g_segs()) for k in range(5)] + [fake_rec(tj.TB, k, tb_segs()) for k in range(5)]
    del recs[-1]["wall_s"]  # 실시간 비를 모름: 유효 판(≥ 0.9)으로 치지 않는다
    write_cell(tmp_path / "sim", recs)
    out = tmp_path / "judge"
    tj.main(["--root", str(tmp_path / "sim"), "--out", str(out)])
    s = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    assert s["TB"]["n"] == 4 and s["grade"] == "판정 못 함"


def test_scene_drop_cart():
    cfg = tj.mv.load(tj.SCENE)
    m = cfg["movers"]["tb_cart"]
    assert m.once and m.start_x == 0.62 and m.speed > 0
    # 놓인 자세: movers.pose_at은 마지막 구간 방향을 상자 yaw로 쓴다. yaw 0이어야 x 0.12 · y 0.10 그대로
    x, y, yaw = tj.mv.pose_at(m, 1e9)
    assert abs(yaw) < 1e-9
    assert abs((y - m.size[1] / 2) - 0.404 - 0.191) < 1e-3  # 남쪽 틈 0.191 m(12-10 실물 19 cm)
    assert 0.754 - (y + m.size[1] / 2) < 0.112  # 북쪽 틈은 몸 폭보다 좁다(못 지남)
    assert m.path[0][1] > 0.98  # 처음에는 경기장 밖
    assert cfg["scenarios"] == {"tb_drop": ["tb_cart"]}
    assert "cart_seen_wait_s" not in cfg  # 움직이는 장애물뿐이라 기다리지 않는다


def test_plan_line():
    lines = [ln for ln in (HERE.parent / "plan_tb.txt").read_text(encoding="utf-8").splitlines()
             if ln and not ln.startswith("#")]
    assert len(lines) == 1
    assert lines[0].split()[:3] == ["TB_drop", "results/2026-12-12/turn_band/scenes/tb_drop.yaml", "tb_drop"]
    assert f'"{tj.A3G} {tj.TB}" 5 sim/fleet_gz_sim/nav_overrides/mppi_turnband.yaml' in lines[0]


def test_override_matches_a3g(tmp_path):
    assert tb_check.override_errors() == []
    bad = yaml.safe_load((tb_check.OVR / "mppi_turnband.yaml").read_text(encoding="utf-8"))
    bad["controller_server"]["ros__parameters"][tb_check.TB]["vx_max"] = 0.2
    p = tmp_path / "bad.yaml"
    p.write_text(yaml.safe_dump(bad), encoding="utf-8")
    assert any("outside the four" in e for e in tb_check.override_errors(p))
    bad["controller_server"]["ros__parameters"][tb_check.TB]["vx_max"] = 0.12
    bad["controller_server"]["ros__parameters"][tb_check.TB]["angular_dist_threshold"] = 0.5
    p.write_text(yaml.safe_dump(bad), encoding="utf-8")
    assert tb_check.override_errors(p)


def test_override_has_no_yaml_aliases():
    # 12-12 04:55 판: 별칭(&id001)이 있는 덮어쓰기는 gz.launch.py가 safe_dump로 다시 쓰며 별칭을 남기고,
    # rcl이 "Will not support aliasing"으로 Nav2 노드를 모두 거절했다
    assert tb_check.alias_errors(tb_check.OVR / "mppi_turnband.yaml") == []
    assert tb_check.override_errors() == []


def test_alias_is_reported(tmp_path):
    p = tmp_path / "alias.yaml"
    p.write_text("a: &x {b: 1}\nc: *x\n", encoding="utf-8")
    assert any("alias" in e for e in tb_check.alias_errors(p))
    q = tmp_path / "plain.yaml"
    q.write_text("a: {b: 1}\nc: {b: 1}\n", encoding="utf-8")
    assert tb_check.alias_errors(q) == []


def test_install_check(tmp_path):
    assert len(tb_check.install_errors(tmp_path)) == 2
    share = tmp_path / "pode_turn_band" / "share" / "pode_turn_band"
    lib = tmp_path / "pode_turn_band" / "lib"
    share.mkdir(parents=True)
    lib.mkdir(parents=True)
    (share / "turn_band_plugin.xml").write_text("x")
    (lib / "libpode_turn_band_plugin.so").write_text("x")
    assert tb_check.install_errors(tmp_path) == []
    shutil.rmtree(lib)
