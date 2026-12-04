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
