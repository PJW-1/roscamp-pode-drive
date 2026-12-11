"""run_families.sh(네 계열 비교)를 가짜 칸 · 가짜 run_bench로 실제로 돌려 본다.

criteria.md 3절(12-11 21:50 사용자 결정): 조기 종료 없이 6판을 다 돌고, 움직이지 않고 끝난 판이 두 번 이어진
controller만 멈춘다. 판단 못 하는 기록, 모두 멈춤, 잠금 경합과 오류, 결정 기록 쓰기 실패, 옛 폴더를 못 옮겼을 때,
칸 프로세스 실패 두 번, 칸 1만 씀.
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

# 가짜 칸: heavy_slot.sh처럼 HEAVY_LOCK을 넣고 명령을 돈다. 받은 HEAVY_SLOT_ONLY를 적는다
FAKE_SLOT = """#!/usr/bin/env bash
echo "${HEAVY_SLOT_ONLY:-}" >> "$FAKE_HOME/slot_only.txt"
export HEAVY_LOCK=$FAKE_HOME/${FAKE_LOCK_NAME:-.heavy_run.lock}
"$@"
"""
# 가짜 run_bench: 반복마다 controller마다 판 기록을 bench_node.py와 같은 이름 · 값으로 쓰고 부른 것을 적는다.
# t_start는 FAKE_HOME/clock으로 실행 전체에서 늘어난다(sim 시각처럼).
# FAKE_FAIL="ctl:STATUS ..."면 그 controller의 status(움직이는 판).
# FAKE_LEGS="[시나리오@]ctl:반복:종류 ..."(반복은 0,1 또는 all). 종류:
#   stuck(2 s에 끝나고 안 움직임) quick_move(2 s, 0.1 m 움직임) still_long(15 s, 안 움직임)
#   trunc(JSON 잘림) skip(기록 없음) notruth(truth 빔)
# FAKE_RC는 끝 코드.
FAKE_BENCH = r"""#!/usr/bin/env bash
out=$1; name=$2
mkdir -p "$out/legs"
echo "$name $BENCH_DOMAIN $BENCH_CONTROLLERS" >> "$FAKE_HOME/calls.txt"
python3 - "$out/legs" "$name" "$(basename "$out")" <<'EOF'
import json
import os
import sys
from pathlib import Path
legs, name, scen = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
clock_f = Path(os.environ["FAKE_HOME"]) / "clock"
clock = float(clock_f.read_text()) if clock_f.exists() else 0.0
fail = dict(i.split(":", 1) for i in os.environ.get("FAKE_FAIL", "").split())
kinds = {}
for item in os.environ.get("FAKE_LEGS", "").split():
    where, _, item = item.rpartition("@")
    ctl, reps, kind = item.split(":")
    if where in ("", scen):
        kinds[ctl] = kinds.get(ctl, []) + [(reps, kind)]
def kind_of(ctl, r):
    for reps, kind in kinds.get(ctl, []):
        if reps == "all" or str(r) in reps.split(","):
            return kind
    return "normal"
for r in range(int(os.environ["BENCH_REPEATS"])):
    for ctl in os.environ["BENCH_CONTROLLERS"].split():
        kind = kind_of(ctl, r)
        if kind == "skip":
            continue
        dur, step = {"stuck": (2.0, 0.0), "quick_move": (2.0, 0.025),
                     "still_long": (15.0, 0.0)}.get(kind, (30.0, 0.5))
        truth = [] if kind == "notruth" else [[clock + i, 1.0 + step * i, 0.5, 0.0] for i in range(5)]
        status = "ABORTED" if kind == "stuck" else fail.get(ctl, "SUCCEEDED")
        rec = {"controller": ctl, "repeat": r, "status": status, "t_start": clock,
               "t_end": clock + dur, "truth": truth, "retried": False}
        text = json.dumps(rec)
        if kind == "trunc":
            text = text[: len(text) // 2]
        (legs / f"{name}_{ctl}_{r}.json").write_text(text, encoding="utf-8")
        clock += dur + 5.0
clock_f.write_text(str(clock))
EOF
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


def ctls_of(call):
    return call.split()[2:]


def log(out):
    path = out / "runs.txt"
    return path.read_text(encoding="utf-8") if path.exists() else ""


def stopped(out):
    path = out / "stopped.txt"
    return [ln.split()[0] for ln in path.read_text(encoding="utf-8").splitlines()] \
        if path.is_file() else []


def test_failing_controllers_still_run_every_leg_of_every_scenario(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot",
              FAKE_FAIL="FollowPathGoal:ABORTED FollowPathDWB:TIMEOUT")
    assert res.returncode == 0, res.stdout + res.stderr
    assert [ctls_of(c) for c in calls(fake)] == [CTLS.split()] * 3
    for s in ("a_hall", "e_corridor", "d_robot"):
        assert len(list((out / s / "legs").glob("*.json"))) == 9
    assert stopped(out) == []
    assert not (out / "STOP_ALL").exists() and not (out / "excluded.txt").exists()


def test_two_legs_in_a_row_that_do_not_move_stop_only_that_controller(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor",
              FAKE_LEGS="FollowPathDWB:0,1:stuck")
    assert res.returncode == 0, res.stdout + res.stderr
    assert ctls_of(calls(fake)[0]) == CTLS.split()  # a_hall은 6판(여기서는 3판)을 다 돈다
    assert ctls_of(calls(fake)[1]) == ["FollowPathGoal", "FollowPathRL"]
    assert stopped(out) == ["FollowPathDWB"]
    assert "FollowPathDWB stopped" in log(out)


@pytest.mark.parametrize("legs", [
    "FollowPathDWB:all:quick_move",   # 10 s 안에 끝났지만 0.05 m 넘게 움직였다
    "FollowPathDWB:all:still_long",   # 안 움직였지만 10 s 넘게 걸렸다
    "a_hall@FollowPathDWB:0,2:stuck",  # 두 번이지만 이어지지 않았다(e_corridor에도 주면 시나리오를 넘어 이어진다)
])
def test_legs_that_move_last_long_or_are_not_in_a_row_stop_nothing(fake, tmp_path, legs):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", FAKE_LEGS=legs)
    assert res.returncode == 0, res.stdout + res.stderr
    assert [ctls_of(c) for c in calls(fake)] == [CTLS.split()] * 2
    assert stopped(out) == []


def test_the_streak_carries_into_the_next_scenario(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot",
              FAKE_LEGS="a_hall@FollowPathDWB:2:stuck e_corridor@FollowPathDWB:0:stuck")
    assert res.returncode == 0, res.stdout + res.stderr
    assert ctls_of(calls(fake)[1]) == CTLS.split()
    assert ctls_of(calls(fake)[2]) == ["FollowPathGoal", "FollowPathRL"]


@pytest.mark.parametrize("kind", ["trunc", "skip", "notruth"])
def test_a_record_that_cannot_be_judged_is_reported_and_stops_nothing(fake, tmp_path, kind):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor",
              FAKE_LEGS=f"FollowPathDWB:0,1:stuck FollowPathDWB:2:{kind}")
    assert res.returncode == 0, res.stdout + res.stderr
    assert [ctls_of(c) for c in calls(fake)] == [CTLS.split()] * 2
    assert stopped(out) == []
    assert "a_hall: cannot judge FollowPathDWB" in log(out)


def test_when_every_controller_is_stopped_run_bench_is_not_called_again(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor",
              FAM_CONTROLLERS="FollowPathDWB", FAKE_LEGS="FollowPathDWB:all:stuck")
    assert res.returncode != 0
    assert [c.split()[0] for c in calls(fake)] == ["a_hall"]
    assert "every controller stopped" in log(out)


def test_a_flock_error_is_a_process_failure_not_contention(fake, tmp_path):
    out = tmp_path / "out"
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "flock").write_text("#!/usr/bin/env bash\nexit 71\n", encoding="utf-8")
    (bin_dir / "flock").chmod(0o755)
    res = run(fake, out, "a_hall", "e_corridor", "d_robot",
              PATH=f"{bin_dir}:{os.environ['PATH']}")
    assert res.returncode != 0
    assert calls(fake) == []
    assert "another run holds" not in log(out)
    assert log(out).count("lock error") == 2  # 두 번째 실패에서 멈춘다(d_robot은 보지 않음)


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
    assert "a_hall: another run holds" in log(out)


@pytest.mark.skipif(hasattr(os, "geteuid") and os.geteuid() == 0, reason="root ignores modes")
def test_an_unwritable_run_log_stops_the_run(fake, tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    (out / "runs.txt").write_text("", encoding="utf-8")
    (out / "runs.txt").chmod(0o444)
    res = run(fake, out, "a_hall", "e_corridor")
    assert res.returncode != 0
    assert calls(fake) == []


def test_an_unwritable_stop_record_stops_the_run(fake, tmp_path):
    out = tmp_path / "out"
    (out / "stopped.txt").mkdir(parents=True)  # 파일 자리에 폴더가 있어 쓸 수 없다
    res = run(fake, out, "a_hall", "e_corridor", FAKE_LEGS="FollowPathDWB:0,1:stuck")
    assert res.returncode != 0
    assert [c.split()[0] for c in calls(fake)] == ["a_hall"]


def test_a_failed_move_is_a_process_failure_and_old_legs_are_not_judged(fake, tmp_path):
    out = tmp_path / "out"
    old = out / "a_hall" / "legs"
    old.mkdir(parents=True)
    for r in range(3):  # 옛 판: DWB가 셋 다 움직이지 않고 끝남
        (old / f"a_hall_FollowPathDWB_{r}.json").write_text(
            f'{{"controller": "FollowPathDWB", "repeat": {r}, "status": "ABORTED",'
            f' "t_start": {10 * r}, "t_end": {10 * r + 2}, "truth": [[0, 1, 1, 0], [1, 1, 1, 0]]}}',
            encoding="utf-8")
    res = run(fake, out, "a_hall", FAM_MV="false")
    assert res.returncode != 0
    assert calls(fake) == []
    assert stopped(out) == []


def test_two_failed_cell_processes_in_a_row_stop_the_run(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", FAKE_RC="1")
    assert res.returncode != 0
    assert [c.split()[0] for c in calls(fake)] == ["a_hall", "e_corridor"]


def test_the_run_uses_slot_1_and_its_domain(fake, tmp_path):
    res = run(fake, tmp_path / "out", "a_hall")
    assert res.returncode == 0, res.stdout + res.stderr
    assert calls(fake)[0].split()[1] == "88"
    assert (fake / "slot_only.txt").read_text(encoding="utf-8").split() == ["1"]


def test_slot_2_is_refused(fake, tmp_path):
    res = run(fake, tmp_path / "out", "a_hall", FAKE_LOCK_NAME=".heavy_run.lock2")
    assert res.returncode != 0
    assert calls(fake) == []
