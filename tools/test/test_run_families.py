"""run_families.sh(네 계열 비교)를 시험용 HOME · 가짜 run_bench로 실제로 돌려 본다.

criteria.md 3절(12-11 21:50 사용자 결정과 판 전 검토 뒤 고침): 조기 종료 없이 6판을 다 돌고, 움직이지 않고 끝난 판이
두 번 이어진 controller만 멈춘다. 판단 못 하는 기록, 모두 멈춤, OUT 잠금(한 번에 실행 하나), 칸 1 잠금(실행기가 직접 쥠)과
그 오류, 결정 기록 쓰기 · 읽기 실패, 옛 폴더를 못 옮겼을 때, 같은 칸 실패 두 번, run_bench 안의 Nav2 두 번 실패.
진짜 칸 1(~/ros2camp/.heavy_run.lock)은 건드리지 않는다: HOME을 시험 폴더로 바꾼다.
bash와 flock이 있는 곳(WSL)에서만 돈다.
"""
import os
import shutil
import subprocess
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
# FAM_SCRIPT: 다른 판의 스크립트로 같은 시험을 돌려 볼 때(고치기 전 판이 실패하는지)
SCRIPT = Path(os.environ.get(
    "FAM_SCRIPT", ROOT / "results" / "2026-12-11" / "nav_families" / "run_families.sh"))
CTLS = "FollowPathGoal FollowPathDWB FollowPathRL"
REAL_FLOCK = shutil.which("flock")

fcntl = pytest.importorskip("fcntl")
pytestmark = pytest.mark.skipif(
    os.name == "nt" or not (shutil.which("bash") and REAL_FLOCK),
    reason="needs bash and flock (WSL)")
not_root = pytest.mark.skipif(hasattr(os, "geteuid") and os.geteuid() == 0,
                              reason="root ignores modes")

# 가짜 run_bench: 반복마다 controller마다 판 기록을 bench_node.py와 같은 이름 · 값으로 쓰고 부른 것을 적는다.
# run_bench.sh처럼 <out>/runs.txt에 시작 줄을 쓰고, 받은 HEAVY_LOCK과 그 잠금이 잡혀 있는지(75 = 다른 열기에서 못 잡음)를 적는다.
# t_start는 FAKE_HOME/clock으로 실행 전체에서 늘어난다(sim 시각처럼).
# FAKE_FAIL="ctl:STATUS ..."면 그 controller의 status(움직이는 판).
# FAKE_LEGS="[시나리오@]ctl:반복:종류 ..."(반복은 0,1 또는 all). 종류:
#   stuck(2 s에 끝나고 안 움직임) quick_move(2 s, 0.1 m 움직임) still_long(15 s, 안 움직임)
#   trunc(JSON 잘림) skip(기록 없음) notruth(truth 빔)
# FAKE_RC는 끝 코드, FAKE_RC_MAP="시나리오:코드 ..."는 시나리오별 끝 코드.
# FAKE_NAV2_DOWN=1이면 run_bench.sh처럼 Nav2 기동 두 번 실패를 적고 판 없이 1로 끝난다.
# FAKE_LOG_UNREADABLE=1이면 끝나기 전에 <out>/runs.txt를 읽을 수 없게 한다. FAKE_NO_LOG="시나리오 ..."면 그 시나리오의 runs.txt를 쓰지 않는다.
FAKE_BENCH = r"""#!/usr/bin/env bash
out=$1; name=$2; scen=$(basename "$out")
mkdir -p "$out/legs"
echo "$name $BENCH_DOMAIN $BENCH_CONTROLLERS" >> "$FAKE_HOME/calls.txt"
case " ${FAKE_NO_LOG:-} " in *" $scen "*) ;; *) echo "$name start $(date -Is)" >> "$out/runs.txt";; esac
"${FAKE_FLOCK:-flock}" -n -E 75 "${HEAVY_LOCK:-/nonexistent}" true 2>/dev/null
echo "$scen ${HEAVY_LOCK:-} $?" >> "$FAKE_HOME/slot_held.txt"
rc=${FAKE_RC:-0}
for i in ${FAKE_RC_MAP:-}; do [ "${i%%:*}" = "$scen" ] && rc=${i#*:}; done
if [ "${FAKE_NAV2_DOWN:-}" = 1 ]; then
  for try in 1 2; do echo "$name: Nav2 did not come up (try $try), see $out/$name/launch_$try.out" >> "$out/runs.txt"; done
  rc=1
else
python3 - "$out/legs" "$name" "$scen" <<'EOF'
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
fi
[ "${FAKE_LOG_UNREADABLE:-}" = 1 ] && chmod 000 "$out/runs.txt"
exit "$rc"
"""
# 가짜 flock: 앞의 FAKE_FLOCK_PASS번은 진짜 flock으로 넘기고 그 뒤는 오류(71). 실행기의 첫 flock은 OUT 잠금이다.
FAKE_FLOCK = """#!/usr/bin/env bash
n=$(cat "$FAKE_HOME/flock_n" 2>/dev/null || echo 0)
echo $((n + 1)) > "$FAKE_HOME/flock_n"
[ "$n" -lt "${FAKE_FLOCK_PASS:-0}" ] && exec "$FAKE_FLOCK" "$@"
exit 71
"""


@pytest.fixture
def fake(tmp_path):
    home = tmp_path / "home"
    (home / "install").mkdir(parents=True)
    (home / "ros2camp").mkdir()  # 시험용 칸 1 자리
    (home / "install" / "setup.bash").write_text("", encoding="utf-8")
    (home / "env.sh").write_text("", encoding="utf-8")
    (home / "bench.sh").write_text(FAKE_BENCH, encoding="utf-8")
    (home / "bench.sh").chmod(0o755)
    return home


def env_of(fake, **extra):
    # HOME은 시험용(진짜 칸 1을 건드리지 않음). FAKE_FLOCK은 PATH를 바꾼 시험에서도 쓰는 진짜 flock
    return {**os.environ, "HOME": str(fake), "FAKE_HOME": str(fake), "FAKE_FLOCK": REAL_FLOCK,
            "RUN_BENCH": str(fake / "bench.sh"), "FAM_INSTALL": str(fake / "install"),
            "FAM_ENV": str(fake / "env.sh"), "FAM_CONTROLLERS": CTLS, "FAM_REPEATS": "3",
            **extra}


def run(fake, out, *scenarios, **extra):
    args = ["bash", str(SCRIPT), str(out), *scenarios]
    return subprocess.run(args, env=env_of(fake, **extra), capture_output=True, text=True,
                          timeout=120)


def fake_flock_path(fake, tmp_path):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "flock").write_text(FAKE_FLOCK, encoding="utf-8")
    (bin_dir / "flock").chmod(0o755)
    return f"{bin_dir}:{os.environ['PATH']}"


def calls(fake):
    path = fake / "calls.txt"
    return path.read_text(encoding="utf-8").splitlines() if path.exists() else []


def names(fake):
    return [c.split()[0] for c in calls(fake)]


def ctls_of(call):
    return call.split()[2:]


def log(out):
    path = out / "runs.txt"
    return path.read_text(encoding="utf-8") if path.exists() else ""


def stopped(out):
    path = out / "stopped.txt"
    return [ln.split()[0] for ln in path.read_text(encoding="utf-8").splitlines()] \
        if path.is_file() else []


def write_still_legs(legs, ctl="FollowPathDWB", n=3):
    legs.mkdir(parents=True, exist_ok=True)
    for r in range(n):  # 움직이지 않고 끝난 판
        (legs / f"a_hall_{ctl}_{r}.json").write_text(
            f'{{"controller": "{ctl}", "repeat": {r}, "status": "ABORTED",'
            f' "t_start": {10 * r}, "t_end": {10 * r + 2}, "truth": [[0, 1, 1, 0], [1, 1, 1, 0]]}}',
            encoding="utf-8")


# ---- 판 규칙 ----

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
    res = run(fake, out, "a_hall", "e_corridor", FAKE_LEGS="FollowPathDWB:0,1:stuck")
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
    assert names(fake) == ["a_hall"]
    assert "every controller stopped" in log(out)


# ---- 한 번에 실행 하나(OUT 잠금), 시나리오 목록 ----

def test_a_second_run_on_the_same_out_does_not_start(fake, tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    with open(out / "run.lock", "a") as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)  # 다른 실행이 OUT을 쓰고 있다
        res = run(fake, out, "a_hall")
    assert res.returncode == 3, res.stdout + res.stderr
    assert calls(fake) == []
    assert sorted(p.name for p in out.iterdir()) == ["run.lock"]  # OUT의 다른 것을 건드리지 않았다


def test_an_out_lock_error_does_not_start(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", PATH=fake_flock_path(fake, tmp_path), FAKE_FLOCK_PASS="0")
    assert res.returncode == 1
    assert calls(fake) == []
    assert not (out / "runs.txt").exists()


def test_the_same_scenario_twice_in_one_run_is_refused(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "a_hall")
    assert res.returncode == 2
    assert calls(fake) == []


def test_the_start_marker_names_the_run_the_scenario_and_its_turn(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor")
    assert res.returncode == 0, res.stdout + res.stderr
    a = (out / "a_hall" / ".started").read_text(encoding="utf-8").split()
    e = (out / "e_corridor" / ".started").read_text(encoding="utf-8").split()
    assert a[0] == e[0] and a[1:] == ["a_hall", "1"] and e[1:] == ["e_corridor", "2"]


# ---- 칸 1: 실행기가 직접 쥔다 ----

def test_the_run_holds_slot_1_itself_while_run_bench_runs(fake, tmp_path):
    res = run(fake, tmp_path / "out", "a_hall")
    assert res.returncode == 0, res.stdout + res.stderr
    assert calls(fake)[0].split()[1] == "88"
    held = (fake / "slot_held.txt").read_text(encoding="utf-8").split()
    assert held == ["a_hall", str(fake / "ros2camp" / ".heavy_run.lock"), "75"]


def test_the_run_waits_while_another_job_holds_slot_1(fake, tmp_path):
    out = tmp_path / "out"
    lock = open(fake / "ros2camp" / ".heavy_run.lock", "a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)  # 다른 무거운 작업이 칸 1을 쥐고 있다
    proc = subprocess.Popen(["bash", str(SCRIPT), str(out), "a_hall"], env=env_of(fake),
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        for _ in range(100):
            if "waiting for heavy slot 1" in log(out):
                break
            time.sleep(0.1)
        time.sleep(1.0)
        assert calls(fake) == []  # 칸을 기다리는 동안 run_bench를 부르지 않는다
    finally:
        lock.close()  # 놓으면 실행이 칸을 잡고 돈다
        proc.communicate(timeout=60)
    assert proc.returncode == 0
    assert names(fake) == ["a_hall"]


def test_a_slot_lock_error_is_a_failure_and_twice_stops_the_run(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot",
              PATH=fake_flock_path(fake, tmp_path), FAKE_FLOCK_PASS="1")  # OUT 잠금만 진짜
    assert res.returncode != 0
    assert calls(fake) == []
    assert log(out).count("slot 1 lock error") == 2  # 같은 실패 둘째에서 멈춘다(d_robot은 보지 않음)


def test_a_missing_slot_lock_folder_is_a_failure(fake, tmp_path):
    shutil.rmtree(fake / "ros2camp")
    res = run(fake, tmp_path / "out", "a_hall")
    assert res.returncode != 0
    assert calls(fake) == []


# ---- 결정 기록 ----

@not_root
def test_an_unwritable_run_log_stops_the_run(fake, tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    (out / "runs.txt").write_text("", encoding="utf-8")
    (out / "runs.txt").chmod(0o444)
    res = run(fake, out, "a_hall", "e_corridor")
    assert res.returncode != 0
    assert calls(fake) == []


@not_root
def test_an_unwritable_stop_record_stops_the_run(fake, tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    (out / "stopped.txt").write_text("", encoding="utf-8")  # 읽을 수는 있고 쓸 수는 없다
    (out / "stopped.txt").chmod(0o444)
    res = run(fake, out, "a_hall", "e_corridor", FAKE_LEGS="FollowPathDWB:0,1:stuck")
    assert res.returncode != 0
    assert names(fake) == ["a_hall"]


def test_a_rerun_leaves_out_controllers_already_stopped(fake, tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    (out / "stopped.txt").write_text("FollowPathDWB a_hall 2026-12-11T22:00:00+09:00\n",
                                     encoding="utf-8")
    res = run(fake, out, "e_corridor")  # 손으로 다시 부른 실행
    assert res.returncode == 0, res.stdout + res.stderr
    assert ctls_of(calls(fake)[0]) == ["FollowPathGoal", "FollowPathRL"]


@pytest.mark.parametrize("how", ["folder", "broken_link"])
def test_an_unreadable_stop_record_stops_before_any_scenario(fake, tmp_path, how):
    out = tmp_path / "out"
    out.mkdir()
    if how == "folder":
        (out / "stopped.txt").mkdir()  # 파일 자리에 폴더가 있어 읽을 수 없다
    else:
        (out / "stopped.txt").symlink_to(tmp_path / "gone.txt")  # 대상이 없는 링크
    res = run(fake, out, "a_hall")
    assert res.returncode != 0
    assert calls(fake) == []


# ---- 칸 프로세스 실패 ----

def test_a_failed_move_is_a_process_failure_and_old_legs_are_not_judged(fake, tmp_path):
    out = tmp_path / "out"
    write_still_legs(out / "a_hall" / "legs")
    (out / "a_hall" / ".started").write_text("999-1 a_hall 1\n", encoding="utf-8")  # 옛 실행의 표지
    res = run(fake, out, "a_hall", FAM_MV="false")
    assert res.returncode != 0
    assert calls(fake) == []
    assert stopped(out) == []
    assert "did not move" not in log(out)


def test_two_failed_cell_processes_in_a_row_stop_the_run(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", FAKE_RC="1")
    assert res.returncode != 0
    assert names(fake) == ["a_hall", "e_corridor"]


def test_exit_code_22_from_run_bench_counts_like_any_failure(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", FAKE_RC="22")
    assert res.returncode != 0
    assert names(fake) == ["a_hall", "e_corridor"]


def test_two_different_cell_failures_in_a_row_do_not_stop_the_run(fake, tmp_path):
    out = tmp_path / "out"
    (out / "a_hall").mkdir(parents=True)  # a_hall: 옛 폴더를 못 옮김. 뒤의 둘: run_bench가 1로 끝남
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", "c_moving", FAM_MV="false", FAKE_RC="1")
    assert res.returncode != 0
    assert names(fake) == ["e_corridor", "d_robot"]  # 같은 실패 둘째에서 멈춤


def test_the_same_exit_code_at_different_stages_is_not_the_same_failure(fake, tmp_path):
    out = tmp_path / "out"
    (out / "a_hall").mkdir(parents=True)
    mv = fake / "mv20.sh"  # 옛 폴더 옮기기가 20으로 실패(run_bench 전), run_bench도 20으로 끝남(run_bench 뒤)
    mv.write_text("#!/usr/bin/env bash\nexit 20\n", encoding="utf-8")
    mv.chmod(0o755)
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", "c_moving", FAM_MV=str(mv), FAKE_RC="20")
    assert res.returncode != 0
    assert names(fake) == ["e_corridor", "d_robot"]


def test_different_exit_codes_at_the_same_stage_are_not_the_same_failure(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", "c_moving",
              FAKE_RC_MAP="a_hall:1 e_corridor:3 d_robot:3 c_moving:3")
    assert res.returncode != 0
    assert names(fake) == ["a_hall", "e_corridor", "d_robot"]


def test_run_bench_that_cannot_start_after_the_marker_is_a_run_bench_failure(fake, tmp_path):
    out = tmp_path / "out"  # 표지를 쓴 뒤 run_bench가 뜨지도 못함(127)
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", RUN_BENCH=str(fake / "missing.sh"))
    assert res.returncode != 0
    assert "a_hall: cell process failure (run_bench exit 127)" in log(out)
    assert "d_robot" not in log(out)  # 같은 실패 둘째(e_corridor)에서 멈춤
    assert stopped(out) == []


def test_nav2_failing_twice_inside_run_bench_stops_the_run(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", FAKE_NAV2_DOWN="1")
    assert res.returncode != 0
    assert names(fake) == ["a_hall"]
    assert "Nav2 did not come up twice" in log(out)


@not_root
def test_an_unreadable_run_bench_log_stops_the_run(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", FAKE_LOG_UNREADABLE="1")
    assert res.returncode != 0
    assert names(fake) == ["a_hall"]
    assert "cannot read" in log(out)


# run_bench.sh는 끝 코드 4(메모리 부족, run_bench.sh:49)로 runs.txt를 쓰기 전에 끝날 수 있다. 그 밖에 로그가 없으면 확인할 수 없어 멈춘다
@pytest.mark.parametrize("code", ["1", "0"])
def test_a_missing_run_bench_log_stops_the_run(fake, tmp_path, code):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", FAKE_NO_LOG="a_hall", FAKE_RC=code)
    assert res.returncode != 0
    assert names(fake) == ["a_hall"]
    assert "a_hall: Nav2 log missing" in log(out)


def test_a_missing_run_bench_log_after_the_memory_exit_is_one_failure(fake, tmp_path):
    out = tmp_path / "out"
    res = run(fake, out, "a_hall", "e_corridor", "d_robot", FAKE_NO_LOG="a_hall", FAKE_RC_MAP="a_hall:4")
    assert res.returncode != 0
    assert names(fake) == ["a_hall", "e_corridor", "d_robot"]
    assert "a_hall: cell process failure (run_bench exit 4)" in log(out)
    assert "Nav2 log missing" not in log(out)
