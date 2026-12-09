"""tt74_order.sh 시험: DRY=1로 주문 순서와 넘기는 값, 가짜 order_g.sh로 운영자 답 · 멈춤 처리. 로봇 · ROS에 닿지 않는다.
  python3 -m pytest -q results/2026-12-08/tt74_real/scripts/test_tt74_order.py
"""
import csv
import os
import shutil
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent


def _dry(**extra):
    env = {"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "DRY": "1", **extra}
    run = subprocess.run(["bash", str(HERE / "tt74_order.sh")], env=env, capture_output=True, text=True, timeout=60)
    return run, run.stdout.splitlines()


RG, GR = ["RPP", "G", "G", "RPP"], ["G", "RPP", "RPP", "G"]


@pytest.mark.parametrize("stack, seq, regen", [("A1", RG, "0"), ("B1", GR, "1"), ("B2", RG, "1"), ("A2", GR, "0")])
def test_dry_four_abba_orders_follow_2_4_and_pass_the_stack_values(stack, seq, regen):
    run, lines = _dry(STACK=stack, TAG=f"t_{stack}", SSH_MUX="1", OVER_SLOW_STOP="1", DOCK_STUB="1")
    assert run.returncode == 0, run.stdout + run.stderr
    heads = [ln for ln in lines if ln.startswith("== 주문 ")]
    assert heads == [f"== 주문 {k + 1}: controller {c}, TAG t_{stack}_o{k + 1}_{c}. 로봇이 P-1에 서면 Ctrl+C"
                     for k, c in enumerate(seq)]
    starts = [ln for ln in lines if "./start.sh" in ln]
    assert starts == [f"[robot] DOCK_STUB=1 MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN={regen} ./start.sh pode2 0.12 0.10 1.5708"] * 4
    want = "True" if regen == "1" else "False"
    assert sum(f"regenerate_noises (기대 {want})" in ln for ln in lines) == 8
    sels = [ln for ln in lines if ln.startswith("고름: ")]
    assert sels == [f"고름: {'FollowPathMPPI_G' if c == 'G' else 'FollowPathGoal'}" for c in seq]
    assert sum("central 주문판이 비었나" in ln for ln in lines) == 4
    assert lines[-1] == f"t_{stack} 끝: 주문 4건"


@pytest.mark.parametrize("extra", [{"STACK": "X"}, {"STACK": "A1", "DOCK_STUB": "0"}, {"STACK": "A1", "SSH_MUX": "3"}])
def test_bad_values_are_refused(extra):
    run, _ = _dry(**extra)
    assert run.returncode == 2 and "[robot]" not in run.stdout


STUB = r"""#!/bin/bash
# 가짜 order_g.sh: 받은 값을 적고, FAKE_STOP_TAG면 판 기록에 멈춤 줄을 남긴다
echo "CTL=$CTL TAG=$TAG SETTLE=$MPPI_G_SETTLE REGEN=$MPPI_G_REGEN MUX=$SSH_MUX OSS=$OVER_SLOW_STOP" >> "$FAKE/calls.log"
echo "GUARD=${ORDER_GUARD_S:-} LINK=${LINK_WATCH:-}" >> "$FAKE/guard.log"
runs="$(dirname "$(dirname "$(readlink -f "$0")")")/runs"
mkdir -p "$runs"
# G 주문이면 order_g.sh처럼 robot/launch_<TAG>.log에 정착 요약 줄을 남긴다(FAKE_SETTLE_TAG면 FAKE_SETTLE 값, FAKE_NO_LOG_TAG면 없음)
robot="$(dirname "$runs")/robot"
mkdir -p "$robot"
if [ "$CTL" = G ] && [ "$TAG" != "${FAKE_NO_LOG_TAG:-}" ]; then
  st="settles=10 timeouts=0"; [ "$TAG" = "${FAKE_SETTLE_TAG:-}" ] && st=$FAKE_SETTLE
  echo "[component_container-1] [WARN] [1765000000.1] [pode2.controller_server]: delay_comp_settle FollowPathMPPI_G: handoffs=10 $st blocked=0 wait_s_mean=0.2" > "$robot/launch_$TAG.log"
fi
if [ "$TAG" = "${FAKE_STOP_TAG:-}" ]; then echo "멈춤: MPPI 호출이 50 ms를 넘었다" >> "$runs/run_$TAG.log"; exit 130; fi
exit 130
"""


def _fake(tmp_path, answers, **extra):
    sdir = tmp_path / "tt74_real" / "scripts"
    sdir.mkdir(parents=True)
    shutil.copy(HERE / "tt74_order.sh", sdir)
    (sdir / "order_g.sh").write_text(STUB)
    inp = tmp_path / "in.txt"
    inp.write_text("".join(a + "\n" for a in answers))
    env = {"PATH": "/usr/bin:/bin", "HOME": str(tmp_path), "FAKE": str(tmp_path), "TT74_INPUT": str(inp),
           "STACK": "B1", "TAG": "t", **extra}
    run = subprocess.run(["bash", str(sdir / "tt74_order.sh")], env=env, capture_output=True, text=True, timeout=60)
    return run, tmp_path / "tt74_real" / "runs"


def test_fake_four_orders_record_answers_and_notes(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", "S2 진열대에 스침", "", "y", "n", "y", "", "y", "y", "y", "", "y",
                                    "y", "y", ""])
    assert run.returncode == 0, run.stdout + run.stderr
    calls = (tmp_path / "calls.log").read_text().splitlines()
    assert calls == [f"CTL={c} TAG=t_o{k}_{c} SETTLE=1 REGEN=1 MUX=1 OSS=1" for k, c in enumerate(GR, 1)]
    # 주문마다 로봇 쪽 주문 시간 제한과 PC 쪽 연결 감시를 켠다
    assert (tmp_path / "guard.log").read_text().splitlines() == ["GUARD=900 LINK=1"] * 4
    rows = list(csv.DictReader((runs / "orders_t.csv").open(encoding="utf-8")))
    assert [(r["order"], r["controller"], r["rc"], r["stopped"], r["shipped_at_p1"], r["board_empty"]) for r in rows] \
        == [("1", "G", "130", "0", "y", "y"), ("2", "RPP", "130", "0", "n", "y"),
            ("3", "RPP", "130", "0", "y", "y"), ("4", "G", "130", "0", "y", "y")]
    notes = list(csv.DictReader((runs / "notes_t.csv").open(encoding="utf-8")))
    assert [(n["legs"], n["code"]) for n in notes] == [("t_o1_G", "S2")]


def test_fake_stop_in_the_first_order_skips_the_second(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", ""], FAKE_STOP_TAG="t_o1_G")
    assert run.returncode == 1
    assert len((tmp_path / "calls.log").read_text().splitlines()) == 1
    assert "남은 주문을 돌지 않는다" in (runs / "run_t.log").read_text(encoding="utf-8")


def test_fake_stop_in_the_third_order_skips_the_fourth(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", "", "y", "y", "y", "", "y", "y", "y", ""], STACK="A1",
                      FAKE_STOP_TAG="t_o3_G")
    assert run.returncode == 1
    tags = [c.split()[1] for c in (tmp_path / "calls.log").read_text().splitlines()]
    assert tags == ["TAG=t_o1_RPP", "TAG=t_o2_G", "TAG=t_o3_G"]


def test_fake_board_not_empty_stops(tmp_path):
    run, runs = _fake(tmp_path, ["y", "n", ""])
    assert run.returncode == 1 and len((tmp_path / "calls.log").read_text().splitlines()) == 1


# ---- 12-05 실행서 검토: Ctrl+C는 삼키므로 다음 주문 앞에서 운영자에게 묻는다 ----
def test_operator_no_before_the_next_order_stops_the_run(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", "S2 사람과 닿음", "", "n"])
    assert run.returncode == 1
    assert len((tmp_path / "calls.log").read_text().splitlines()) == 1
    log = (runs / "run_t.log").read_text(encoding="utf-8")
    assert "멈춤: 운영자가 주문 2 앞에서 그만뒀다. 남은 주문은 TAG=t_r로" in log


def test_dry_asks_before_orders_2_to_4_only():
    run, lines = _dry(STACK="A1")
    assert run.returncode == 0
    asks = [ln for ln in lines if "을 시작할까(n이면 판을 멈춘다)" in ln]
    assert [a.split("주문 ")[1].split("을")[0] for a in asks] == ["2(G)", "3(G)", "4(RPP)"]


# ---- 12-05 Codex 3회차: 남은 주문부터(FROM_ORDER), G 주문 뒤 정착 시간 초과 확인 ----
def test_dry_from_order_runs_the_rest_of_the_abba_table():
    run, lines = _dry(STACK="A1", TAG="t_A1_r", FROM_ORDER="3")
    assert run.returncode == 0, run.stdout + run.stderr
    heads = [ln for ln in lines if ln.startswith("== 주문 ")]
    assert heads == ["== 주문 3: controller G, TAG t_A1_r_o3_G. 로봇이 P-1에 서면 Ctrl+C",
                     "== 주문 4: controller RPP, TAG t_A1_r_o4_RPP. 로봇이 P-1에 서면 Ctrl+C"]
    asks = [ln for ln in lines if "을 시작할까(n이면 판을 멈춘다)" in ln]
    assert [a.split("주문 ")[1].split("을")[0] for a in asks] == ["4(RPP)"]  # 이 판의 첫 주문 앞에는 묻지 않는다
    assert lines[-1] == "t_A1_r 끝: 주문 2건"


def test_dry_from_order_default_is_order_1():
    assert _dry(STACK="B1", TAG="t")[0].stdout == _dry(STACK="B1", TAG="t", FROM_ORDER="1")[0].stdout


@pytest.mark.parametrize("v", ["0", "5", "x", ""])
def test_bad_from_order_is_refused(v):
    run, _ = _dry(STACK="A1", FROM_ORDER=v)
    assert run.returncode == 2 and "bad FROM_ORDER" in run.stdout and "[robot]" not in run.stdout


def test_fake_from_order_2_runs_orders_2_to_4_with_their_numbers(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", "", "y", "y", "y", "", "y", "y", "y", ""], TAG="t_r", FROM_ORDER="2")
    assert run.returncode == 0, run.stdout + run.stderr
    calls = (tmp_path / "calls.log").read_text().splitlines()
    assert calls == [f"CTL={c} TAG=t_r_o{k}_{c} SETTLE=1 REGEN=1 MUX=1 OSS=1" for k, c in list(enumerate(GR, 1))[1:]]
    rows = list(csv.DictReader((runs / "orders_t_r.csv").open(encoding="utf-8")))
    assert [(r["order"], r["controller"], r["order_tag"]) for r in rows] == \
        [("2", "RPP", "t_r_o2_RPP"), ("3", "RPP", "t_r_o3_RPP"), ("4", "G", "t_r_o4_G")]


def test_operator_no_says_which_order_to_resume_from(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", "", "y", "y", "y", "", "n"])
    assert run.returncode == 1
    assert "남은 주문은 TAG=t_r로(FROM_ORDER=3)" in (runs / "run_t.log").read_text(encoding="utf-8")


def test_fake_settle_timeouts_over_half_stop_before_the_next_order(tmp_path):
    # B1: 주문 1이 G. timeouts 6 > settles 10의 절반
    run, runs = _fake(tmp_path, ["y", "y", ""], FAKE_SETTLE_TAG="t_o1_G", FAKE_SETTLE="settles=10 timeouts=6")
    assert run.returncode == 1
    assert len((tmp_path / "calls.log").read_text().splitlines()) == 1
    log = (runs / "run_t.log").read_text(encoding="utf-8")
    assert "정착 시간 초과" in log and "timeouts=6" in log and "settles=10" in log
    # 그 주문의 운영자 답은 남긴다
    assert len(list(csv.DictReader((runs / "orders_t.csv").open(encoding="utf-8")))) == 1


def test_fake_settle_timeouts_exactly_half_go_on(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", "", "y", "y", "y", "", "y", "y", "y", "", "y", "y", "y", ""],
                      FAKE_SETTLE_TAG="t_o1_G", FAKE_SETTLE="settles=10 timeouts=5")
    assert run.returncode == 0, run.stdout + run.stderr
    assert len((tmp_path / "calls.log").read_text().splitlines()) == 4


def test_fake_settle_line_missing_stops_as_unknown(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", ""], FAKE_NO_LOG_TAG="t_o1_G")
    assert run.returncode == 1
    assert len((tmp_path / "calls.log").read_text().splitlines()) == 1
    assert "정착 요약 줄을 읽지 못했다" in (runs / "run_t.log").read_text(encoding="utf-8")


def test_fake_settle_timeouts_over_half_on_the_last_order_still_stops(tmp_path):
    # 남은 스택을 돌지 않게(5절) 마지막 주문 뒤에도 멈춤으로 끝낸다
    run, runs = _fake(tmp_path, ["y", "y", "", "y", "y", "y", "", "y", "y", "y", "", "y", "y", "y", ""],
                      FAKE_SETTLE_TAG="t_o4_G", FAKE_SETTLE="settles=4 timeouts=3")
    assert run.returncode == 1
    assert len((tmp_path / "calls.log").read_text().splitlines()) == 4
    assert "정착 시간 초과" in (runs / "run_t.log").read_text(encoding="utf-8")


# ---- 12-05 오후 Codex 1회차(f5332845 검토): 남은 주문 TAG는 판정기 이름 규칙(_r · _r2) 안에서 ----
def test_resume_hint_after_an_r_tag_is_r2(tmp_path):
    run, runs = _fake(tmp_path, ["y", "y", "", "n"], TAG="t_r")
    assert run.returncode == 1
    log = (runs / "run_t_r.log").read_text(encoding="utf-8")
    assert "남은 주문은 TAG=t_r2로(FROM_ORDER=2)" in log and "t_r_r" not in log


def test_board_hint_after_an_r_tag_is_r2(tmp_path):
    run, runs = _fake(tmp_path, ["y", "n", ""], TAG="t_r")
    assert run.returncode == 1
    log = (runs / "run_t_r.log").read_text(encoding="utf-8")
    assert "남은 주문을 TAG=t_r2로(FROM_ORDER=2)" in log and "t_r_r" not in log


@pytest.mark.parametrize("answers", [["y", "y", "", "n"], ["y", "n", ""]])
def test_resume_hint_after_an_r2_tag_asks_the_user(tmp_path, answers):
    run, runs = _fake(tmp_path, answers, TAG="t_r2")
    assert run.returncode == 1
    log = (runs / "run_t_r2.log").read_text(encoding="utf-8")
    assert "남은 주문 TAG는 판정기 이름 규칙(_r · _r2)을 넘는다. 사용자에게 묻는다(FROM_ORDER=2)" in log
    assert "t_r2_r" not in log
