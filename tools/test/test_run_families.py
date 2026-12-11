"""run_families.sh(네 계열 비교)를 가짜 칸 · 가짜 run_bench로 실제로 돌려 본다.

칸 사이 조기 종료 공유(STOP_ALL, excluded.txt), 시나리오 잠금,
옛 폴더를 못 옮겼을 때의 처리, 칸 프로세스 실패 두 번.
bash와 flock이 있는 곳(WSL)에서만 돈다.
"""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
# FAM_SCRIPT: 다른 판의 스크립트로 같은 시험을 돌려 볼 때(고치기 전 판이 실패하는지)
SCRIPT = Path(os.environ.get(
    "FAM_SCRIPT", ROOT / "results" / "2026-12-11" / "nav_families" / "run_families.sh"))
CTLS = "FollowPathGoal FollowPathDWB FollowPathRL"

fcntl = pytest.importorskip("fcntl")
pytestmark = pytest.mark.skipif(
    os.name == "nt" or not (shutil.which("bash") and shutil.which("flock")),
    reason="needs bash and flock (WSL)")

# 가짜 칸: heavy_slot.sh처럼 HEAVY_LOCK을 넣고 명령을 돈다
FAKE_SLOT = """#!/usr/bin/env bash
export HEAVY_LOCK=$FAKE_HOME/.heavy_run.lock
"$@"
"""
# 가짜 run_bench: controller마다 판 기록을 쓰고 부른 것을 적는다.
# FAKE_FAIL="ctl:STATUS ..."면 그 controller의 판이 모두 그 status, FAKE_RC는 끝 코드
FAKE_BENCH = """#!/usr/bin/env bash
out=$1; name=$2
mkdir -p "$out/legs"
echo "$name $BENCH_DOMAIN $BENCH_CONTROLLERS" >> "$FAKE_HOME/calls.txt"
for ctl in $BENCH_CONTROLLERS; do
  st=SUCCEEDED
  for f in ${FAKE_FAIL:-}; do [ "${f%%:*}" = "$ctl" ] && st=${f#*:}; done
  for r in $(seq 0 $((BENCH_REPEATS - 1))); do
    rec="{\\"controller\\": \\"$ctl\\", \\"repeat\\": $r, \\"status\\": \\"$st\\"}"
    echo "$rec" > "$out/legs/${name}_${ctl}_$r.json"
  done
done
exit "${FAKE_RC:-0}"
"""


@pytest.fixture
def fake(tmp_path):
    home = tmp_path / "home"
    (home / "install").mkdir(parents=True)
    (home / "install" / "setup.bash").write_text("", encoding="utf-8")
    (home / "env.sh").write_text("", encoding="utf-8")
    for name, text in (("slot.sh", FAKE_SLOT), ("bench.sh", FAKE_BENCH)):
        (home / name).write_text(text, encoding="utf-8")
        (home / name).chmod(0o755)
    return home


def run(fake, out, *scenarios, **extra):
    env = {**os.environ, "FAKE_HOME": str(fake), "FAM_SLOT": str(fake / "slot.sh"),
           "RUN_BENCH": str(fake / "bench.sh"), "FAM_INSTALL": str(fake / "install"),
           "FAM_ENV": str(fake / "env.sh"), "FAM_CONTROLLERS": CTLS, "FAM_REPEATS": "3",
           **extra}
    args = ["bash", str(SCRIPT), str(out), *scenarios]
    return subprocess.run(args, env=env, capture_output=True, text=True, timeout=120)


def calls(fake):
    path = fake / "calls.txt"
    return path.read_text(encoding="utf-8").splitlines() if path.exists() else []


def test_a_controller_dropped_by_one_run_is_left_out_by_the_other_run(fake, tmp_path):
    out = tmp_path / "out"
    first = run(fake, out, "a_hall", FAKE_FAIL="FollowPathDWB:TIMEOUT")
    assert first.returncode == 0, first.stdout + first.stderr
    lines = (out / "excluded.txt").read_text(encoding="utf-8").splitlines()
    assert lines == ["FollowPathDWB a_hall TIMEOUT"]  # controller, 뺀 칸, 실패
    second = run(fake, out, "e_corridor")  # 다른 칸의 실행처럼 따로 부른다
    assert second.returncode == 0, second.stdout + second.stderr
    assert calls(fake)[-1].split()[2:] == ["FollowPathGoal", "FollowPathRL"]


def test_an_rpp_stop_in_one_run_stops_the_other_run_before_its_next_scenario(fake, tmp_path):
    out = tmp_path / "out"
    first = run(fake, out, "a_hall", FAKE_FAIL="FollowPathGoal:ABORTED")
    assert first.returncode != 0
    assert (out / "STOP_ALL").exists()
    second = run(fake, out, "e_corridor", "d_robot")
    assert second.returncode != 0
    # 둘째 실행은 아무 시나리오도 시작하지 않았다
    assert [c.split()[0] for c in calls(fake)] == ["a_hall"]


def test_a_scenario_already_running_in_another_run_is_skipped_and_left_alone(fake, tmp_path):
    out = tmp_path / "out"
    running = out / "a_hall" / "legs"  # 다른 실행이 돌고 있는 폴더
    running.mkdir(parents=True)
    with open(out / "a_hall.lock", "a") as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)  # 다른 실행이 시나리오 잠금을 쥐고 있다
        res = run(fake, out, "a_hall", "e_corridor")
    assert res.returncode == 0, res.stdout + res.stderr
    assert [c.split()[0] for c in calls(fake)] == ["e_corridor"]  # a_hall은 돌지 않고 다음으로
    assert running.is_dir() and not list(out.glob("a_hall.old-*"))  # 도는 폴더를 옮기지 않았다
    assert "a_hall: another run holds" in (out / "runs.txt").read_text(encoding="utf-8")


def test_a_failed_move_is_a_process_failure_and_old_legs_are_not_judged(fake, tmp_path):
    out = tmp_path / "out"
    old = out / "a_hall" / "legs"
    old.mkdir(parents=True)
    for r in range(3):  # 옛 판: RPP가 셋 다 실패
        (old / f"a_hall_FollowPathGoal_{r}.json").write_text(
            f'{{"controller": "FollowPathGoal", "repeat": {r}, "status": "ABORTED"}}',
            encoding="utf-8")
    res = run(fake, out, "a_hall", FAM_MV="false")
    assert res.returncode != 0
    assert calls(fake) == []
    assert not (out / "STOP_ALL").exists()
    assert not (out / "excluded.txt").exists() or not (out / "excluded.txt").read_text().strip()


def test_two_failed_cell_processes_in_a_row_stop_the_run(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", FAKE_RC="1")
    assert res.returncode != 0
    assert [c.split()[0] for c in calls(fake)] == ["a_hall", "e_corridor"]


def test_the_slot_picks_the_domain(fake, tmp_path):
    res = run(fake, tmp_path / "out", "a_hall")
    assert res.returncode == 0, res.stdout + res.stderr
    assert calls(fake)[0].split()[1] == "88"
