"""order_g.sh(12-08 TT-74 사본, 원본 exp/cpu-trim-2026-12-04 0747a19c) 시험. DRY=1(명령만 찍음)로 로봇 · PC에 보낼 명령을 본다.
ssh는 하지 않는다. 12-04 사본의 시험에 MPPI_G_SETTLE · MPPI_G_REGEN 시험을 더했다."""
import csv
import os
import shutil
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
OPTS = ("SSH_MUX", "WATCH_S", "BAG", "BAG_LEAN", "CPU_LOG", "CTL", "RVIZ", "OVER_SLOW_STOP", "TAG", "NS",
        "MPPI_G_SETTLE", "MPPI_G_REGEN", "ORDER_GUARD_S", "LINK_WATCH")
REPO = HERE.parents[3]

# 원본(exp/mppi-0b6-2026-12-03 642a6ac2)을 DRY=1로 돌렸을 때 로봇에 보내는 명령(옵션 없음)
ORIG_ROBOT = [
    "[robot] vcgencmd get_throttled; vcgencmd measure_temp",
    "[robot] rm -f logs/cpu_t1.pid logs/top_t1.pid",
    "[robot] BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start pode2 t1",
    "[robot] setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_t1.csv --interval 1 --all --split"
    " --match component_container --match pode_fsm > logs/cpu_t1.log 2>&1 < /dev/null &",
    "[robot] setsid top -b -d 1 -w 512 > logs/top_t1.txt 2>&1 < /dev/null &",
    "[robot] DOCK_STUB=1 MPPI_G=1 ./start.sh pode2 0.12 0.10 1.5708",
    "[robot] grep 'MPPI G on' 최신 launch 로그",
    "[robot] 15 s마다 vcgencmd get_throttled, launch 로그 over_slow",
    "[robot] ./stop.sh",
    "[robot] [ -s logs/cpu_t1.pid ] || exit 0; pid=$(cat logs/cpu_t1.pid); kill -INT $pid 2> /dev/null",
    "[robot] [ -s logs/top_t1.pid ] && kill $(cat logs/top_t1.pid) 2> /dev/null",
    "[robot] ./bag_record.sh stop",
    "[robot] vcgencmd get_throttled; vcgencmd measure_temp",
]


def _dry(**opts):
    env = {k: v for k, v in os.environ.items() if k not in OPTS}
    env.update(DRY="1", TAG="t1", **opts)
    return subprocess.run(["bash", str(HERE / "order_g.sh")], capture_output=True, text=True, env=env,
                          timeout=30)


def _robot(out):
    # "throttle 시작: [robot] ..." 줄도 로봇 명령으로 센다
    return [line[line.index("[robot]"):].rstrip() for line in out.splitlines() if "[robot]" in line]


def test_default_sends_the_same_robot_commands_as_the_original():
    run = _dry()
    assert run.returncode == 0, run.stdout + run.stderr
    assert _robot(run.stdout) == ORIG_ROBOT
    assert "CPU 옵션" not in run.stdout
    assert f"python3 {REPO}/results/2026-12-03/mppi_0b6/sim/g_valid.py --run" in run.stdout
    assert "regenerate_noises" not in run.stdout and "delay_comp_settle" not in run.stdout
    assert "logs/cpu_t1.* " in run.stdout  # cpu 기록도 가져온다


@pytest.mark.parametrize("opts", [{"BAG_LEAN": "0", "CPU_LOG": "1"}, {"SSH_MUX": "0", "WATCH_S": "15"}])
def test_explicit_defaults_change_nothing(opts):
    assert _dry(**opts).stdout == _dry().stdout


def test_lean_bag_changes_only_the_bag_start():
    run = _dry(BAG_LEAN="1")
    assert run.returncode == 0, run.stdout + run.stderr
    got = _robot(run.stdout)
    want = [x.replace("BAG_MPPI_G=1 BAG_MPPI_DIAG=1", "BAG_MPPI_G=1 BAG_LEAN=1") for x in ORIG_ROBOT]
    assert got == want
    assert "CPU 옵션: SSH_MUX=0 WATCH_S=15 BAG_LEAN=1 CPU_LOG=1" in run.stdout


def test_cpu_log_off_drops_only_the_cpu_log_commands():
    run = _dry(CPU_LOG="0")
    assert run.returncode == 0, run.stdout + run.stderr
    assert _robot(run.stdout) == [x for x in ORIG_ROBOT if "cpu_log.py" not in x and "logs/cpu_t1.pid ]" not in x]
    assert "logs/cpu_t1." not in run.stdout.replace("rm -f logs/cpu_t1.pid", "")
    assert "logs/top_t1.txt" in run.stdout


def test_watch_interval_reaches_the_watch_loop():
    run = _dry(WATCH_S="7", SSH_MUX="1")
    assert run.returncode == 0
    assert "[robot] 7 s마다 vcgencmd get_throttled, launch 로그 over_slow" in run.stdout
    assert "CPU 옵션: SSH_MUX=1 WATCH_S=7 BAG_LEAN=0 CPU_LOG=1" in run.stdout


@pytest.mark.parametrize("opts,msg", [({"BAG_LEAN": "2"}, "bad BAG_LEAN"), ({"CPU_LOG": "x"}, "bad CPU_LOG"),
                                      ({"BAG": "0", "BAG_LEAN": "1"}, "BAG_LEAN=1 needs BAG=1"),
                                      ({"WATCH_S": "20"}, "bad WATCH_S")])
def test_bad_values_are_refused_before_anything_runs(opts, msg):
    run = _dry(**opts)
    assert run.returncode == 2 and msg in run.stdout
    assert "[robot]" not in run.stdout


# 원본(642a6ac2)의 stop_run() · health_watch() 본문(함수 머리부터 닫는 } 줄까지)의 sha256.
# 쓰로틀 · over_slow · 감시 실패 세 번에 멈추는 코드가 원본과 한 글자도 다르지 않음을 지킨다
ORIG_WATCH_SHA256 = "61a8c5bf5a1c0703b8ca83d6a498a7608e709941e1404fc6c8e62e79c92da567"


def _block(text, head):
    lines = text.splitlines(keepends=True)
    start = next(i for i, x in enumerate(lines) if x.startswith(head))
    end = next(i for i in range(start, len(lines)) if lines[i].startswith("}"))
    return "".join(lines[start:end + 1])


def test_the_watch_and_stop_code_is_the_original():
    import hashlib
    text = (HERE / "order_g.sh").read_text(encoding="utf-8")
    body = _block(text, "stop_run()") + _block(text, "health_watch()")
    assert hashlib.sha256(body.encode("utf-8")).hexdigest() == ORIG_WATCH_SHA256


# ---- 12-08: MPPI_G_SETTLE · MPPI_G_REGEN과 2.2절 파라미터 확인 ----
START = "[robot] DOCK_STUB=1 MPPI_G=1 ./start.sh pode2 0.12 0.10 1.5708"


@pytest.mark.parametrize("opts, start, want", [
    ({"MPPI_G_SETTLE": "1", "MPPI_G_REGEN": "0"}, "MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN=0", ("True", "False")),
    ({"MPPI_G_SETTLE": "1", "MPPI_G_REGEN": "1"}, "MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN=1", ("True", "True")),
    ({"MPPI_G_SETTLE": "1"}, "MPPI_G=1 MPPI_G_SETTLE=1", ("True", "False")),
])
def test_settle_and_regen_reach_start_and_the_param_check(opts, start, want):
    run = _dry(**opts)
    assert run.returncode == 0, run.stdout + run.stderr
    got = _robot(run.stdout)
    assert got == [x.replace("MPPI_G=1", start) if x == START else x for x in ORIG_ROBOT]
    lines = run.stdout.splitlines()
    checks = [ln for ln in lines if ln.startswith("[pc] ros2 param get /pode2/controller_server FollowPath")]
    assert checks == [f"[pc] ros2 param get /pode2/controller_server FollowPathMPPI_G.delay_comp_settle_enabled (기대 {want[0]})",
                      f"[pc] ros2 param get /pode2/controller_server FollowPathMPPI_G.regenerate_noises (기대 {want[1]})",
                      f"[pc] ros2 param get /pode2/controller_server FollowPathMPPI.regenerate_noises (기대 {want[1]})"]
    # 확인은 뜬 뒤, 고르기 전
    at = lambda t: next(i for i, ln in enumerate(lines) if t in ln)  # noqa: E731
    assert at("./start.sh") < at("delay_comp_settle_enabled") < at("고름:")


@pytest.mark.parametrize("opts, msg", [({"MPPI_G_SETTLE": "2"}, "bad MPPI_G_SETTLE"),
                                       ({"MPPI_G_SETTLE": "1", "MPPI_G_REGEN": "yes"}, "bad MPPI_G_REGEN"),
                                       ({"MPPI_G_REGEN": "1"}, "MPPI_G_REGEN needs MPPI_G_SETTLE")])
def test_bad_settle_regen_values_are_refused(opts, msg):
    run = _dry(**opts)
    assert run.returncode == 2 and msg in run.stdout and "[robot]" not in run.stdout


# ---- 12-05 Codex 1회차: launch 로그 이름, 로봇 쪽 주문 시간 제한, PC 쪽 연결 감시(둘 다 기본 끔) ----
def test_launch_log_is_also_copied_under_the_order_tag():
    run = _dry()
    assert f"[pc] cp -f {HERE.parent}/robot/launch_LATEST.log {HERE.parent}/robot/launch_t1.log" in run.stdout


def test_guard_and_link_watch_are_off_by_default():
    out = _dry().stdout
    assert "guard_t1" not in out and "ping" not in out


def test_order_guard_starts_a_robot_timer_that_pauses_and_stops_and_cleanup_kills_it():
    run = _dry(ORDER_GUARD_S="900", LINK_WATCH="1")
    assert run.returncode == 0, run.stdout + run.stderr
    robot = _robot(run.stdout)
    start = [i for i, x in enumerate(robot) if "./start.sh" in x][0]
    guard = [i for i, x in enumerate(robot) if "logs/guard_t1.pid" in x and "sleep 900" in x]
    assert guard and guard[0] == start + 1
    g = robot[guard[0]]
    assert "setsid bash -c" in g and "{command: 1}" in g and "./stop.sh" in g
    kill = [i for i, x in enumerate(robot) if "kill -TERM -- -$p" in x and "logs/guard_t1.pid" in x]
    stop = [i for i, x in enumerate(robot) if x == "[robot] ./stop.sh"][0]
    assert kill and kill[0] > stop  # 2회차: 정지가 된 뒤에 끈다
    assert "[pc] 1 s마다 ping 192.168.0.201(3번 잇달아 안 되면 바퀴를 손으로 멈추라고 찍고 판을 멈춘다)" in run.stdout


@pytest.mark.parametrize("opts, msg", [({"ORDER_GUARD_S": "abc"}, "bad ORDER_GUARD_S"),
                                       ({"ORDER_GUARD_S": "30"}, "bad ORDER_GUARD_S"),
                                       ({"LINK_WATCH": "2"}, "bad LINK_WATCH")])
def test_bad_guard_values_are_refused(opts, msg):
    run = _dry(**opts)
    assert run.returncode == 2 and msg in run.stdout and "[robot]" not in run.stdout


# ---- 12-05 Codex 2회차: 가드는 정지가 된 뒤 끄고, 정말 죽었는지 보고, 시작을 확인하고, 남은 가드가 있으면 시작하지 않는다 ----
def _guard_lines(**opts):
    run = _dry(ORDER_GUARD_S="900", **opts)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout.splitlines()


def test_guard_is_killed_only_after_pause_and_stop():
    lines = _guard_lines()
    at = lambda t: next(i for i, ln in enumerate(lines) if t in ln)  # noqa: E731
    assert at("{command: 1}") < at("[robot] ./stop.sh") < at("kill -TERM -- -$p")


def test_leftover_guard_pid_files_stop_the_start():
    lines = _guard_lines()
    at = lambda t: next(i for i, ln in enumerate(lines) if t in ln)  # noqa: E731
    assert at("logs/guard_*.pid") < at("bag_record.sh start")


def _cmd(lines, key):
    found = [ln[len("[robot] "):] for ln in lines if ln.startswith("[robot] ") and key in ln]
    assert len(found) == 1, found
    return found[0]


def _run_here(tmp_path, cmd, fake_setsid):
    (tmp_path / "logs").mkdir(exist_ok=True)
    fb = tmp_path / "fbin"
    fb.mkdir(exist_ok=True)
    (fb / "setsid").write_text("#!/bin/bash\n" + fake_setsid + "\n")
    (fb / "setsid").chmod(0o755)
    env = {"PATH": f"{fb}:/usr/bin:/bin", "HOME": str(tmp_path)}
    return subprocess.run(["bash", "-c", cmd], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=30)


def _alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def test_guard_start_that_dies_at_once_is_a_failure(tmp_path):
    start = _cmd(_guard_lines(), "sleep 900")
    assert _run_here(tmp_path, start, "exit 1").returncode != 0


def test_guard_start_alive_then_cleanup_kill_removes_the_pid_file(tmp_path):
    lines = _guard_lines()
    start, kill = _cmd(lines, "sleep 900"), _cmd(lines, "kill -TERM -- -$p")
    assert _run_here(tmp_path, start, 'exec /usr/bin/setsid bash -c "sleep 30"').returncode == 0
    pid = int((tmp_path / "logs" / "guard_t1.pid").read_text())
    assert _alive(pid)
    assert _run_here(tmp_path, kill, "").returncode == 0
    assert not (tmp_path / "logs" / "guard_t1.pid").exists() and not _alive(pid)


def test_guard_that_survives_the_kill_keeps_its_pid_file(tmp_path):
    lines = _guard_lines()
    start, kill = _cmd(lines, "sleep 900"), _cmd(lines, "kill -TERM -- -$p")
    assert _run_here(tmp_path, start, """exec /usr/bin/setsid bash -c 'trap "" TERM; sleep 30'""").returncode == 0
    pid = int((tmp_path / "logs" / "guard_t1.pid").read_text())
    try:
        assert _run_here(tmp_path, kill, "").returncode != 0
        assert (tmp_path / "logs" / "guard_t1.pid").exists()
    finally:
        os.killpg(pid, 9)


# ---- 12-05 Codex 3회차: 남은 가드를 묻는 ssh가 실패하면 "모름"으로 보고 시작하지 않는다 ----
FAKE_SSH = r"""#!/bin/bash
# 가짜 ssh: 마지막 인자(로봇 명령)를 적고, 가짜 로봇 폴더($HOME/nav2fleet_real)에서 그대로 돌린다
cmd="${@: -1}"
printf '%s\n' "$cmd" >> "$FAKE/ssh.log"
case "$cmd" in
  *"guard_*.pid"*) [ -n "${FAKE_GUARD_RC:-}" ] && exit "$FAKE_GUARD_RC" ;;
  *"rm -f logs/cpu_"*) [ -n "${FAKE_STOP_AT_RM:-}" ] && exit 1 ;;  # 가드 확인을 지나면 여기서 멈춘다
  *"setsid top"*) exit 0 ;;  # 가짜 로봇에서 top을 돌리지 않는다
esac
exec bash -c "$cmd"
"""

# 가짜 scp: FAKE_SCP_FAIL이면 실패. 아니면 <호스트>:<경로>를 가짜 로봇 폴더($HOME/<경로>)에서 복사한다
FAKE_SCP = r"""#!/bin/bash
printf '%s\n' "$*" >> "$FAKE/scp.log"
[ -n "${FAKE_SCP_FAIL:-}" ] && exit 1
args=(); for a in "$@"; do case $a in -*) ;; *) args+=("$a") ;; esac; done
dst=${args[-1]}; rc=0
for a in "${args[@]:0:${#args[@]}-1}"; do
  for f in $HOME/${a#*:}; do cp -r "$f" "$dst" || rc=1; done
done
[ -n "${FAKE_SCP_PARTIAL:-}" ] && exit 1  # 파일은 썼지만 중간에 끊긴 것처럼 1로 끝난다
exit $rc
"""


def _real_run(tmp_path, guard_rc=None, leftover=False, logs_file=False, stop_at_rm=True, extra=None):
    """order_g.sh를 DRY=0으로 tmp 아래 같은 깊이에 복사해 가짜 ssh · ss · scp로 돌린다. 로봇에 닿지 않는다.
    stop_at_rm이면 가드 확인 바로 뒤 명령에서 멈춘다(정리는 돌지 않는다)."""
    sdir = tmp_path / "results" / "x" / "y" / "scripts"
    sdir.mkdir(parents=True)
    shutil.copy(HERE / "order_g.sh", sdir)
    (tmp_path / "tools" / "real_pode").mkdir(parents=True)
    (tmp_path / "tools" / "real_pode" / "pc_env.sh").write_text("true\n")
    sc = tmp_path / "sc.yaml"
    sc.write_text("x: 1\n")
    ws = tmp_path / "ws"
    (ws / "install").mkdir(parents=True)
    (ws / "install" / "setup.bash").write_text("true\n")
    if logs_file:  # logs가 폴더가 아니다: ls가 오류로 실패한다
        (tmp_path / "nav2fleet_real").mkdir(parents=True)
        (tmp_path / "nav2fleet_real" / "logs").write_text("x\n")
    else:
        (tmp_path / "nav2fleet_real" / "logs").mkdir(parents=True, exist_ok=True)
    if leftover:
        (tmp_path / "nav2fleet_real" / "logs" / "guard_old.pid").write_text("99999\n")
    fb = tmp_path / "fbin"
    fb.mkdir()
    (fb / "ssh").write_text(FAKE_SSH)
    (fb / "scp").write_text(FAKE_SCP)
    (fb / "ss").write_text("#!/bin/bash\necho 'UNCONN 0 0 0.0.0.0:11811 0.0.0.0:*'\n")
    for f in ("ssh", "scp", "ss"):
        (fb / f).chmod(0o755)
    env = {"PATH": f"{fb}:/usr/bin:/bin", "HOME": str(tmp_path), "FAKE": str(tmp_path), "TAG": "t1",
           "WS": str(ws), "ORDER_GUARD_S": "900", "RVIZ": "0"}
    if stop_at_rm:
        env["FAKE_STOP_AT_RM"] = "1"
    if guard_rc is not None:
        env["FAKE_GUARD_RC"] = str(guard_rc)
    env.update(extra or {})
    run = subprocess.run(["bash", str(sdir / "order_g.sh"), str(sc)], env=env, capture_output=True, text=True,
                         timeout=60)
    sent = (tmp_path / "ssh.log").read_text(encoding="utf-8") if (tmp_path / "ssh.log").exists() else ""
    return run, sent


@pytest.mark.parametrize("rc", [255, 1])
def test_guard_check_that_cannot_reach_the_robot_does_not_start(tmp_path, rc):
    # 255: ssh 연결 오류. 1: 원격 셸이 답 없이 실패(cd 실패 등). 둘 다 "남은 가드 없음"이 아니라 "모름"
    run, sent = _real_run(tmp_path, guard_rc=rc)
    assert "guard_*.pid" in sent
    assert "rm -f logs/cpu_t1" not in sent, run.stdout + run.stderr
    assert run.returncode == 1 and "모른다" in run.stdout


def test_guard_check_with_a_leftover_guard_does_not_start(tmp_path):
    run, sent = _real_run(tmp_path, leftover=True)
    assert "rm -f logs/cpu_t1" not in sent, run.stdout + run.stderr
    assert run.returncode == 1 and "남은 주문 시간 제한(logs/guard_*.pid)이 있다" in run.stdout


def test_guard_check_with_no_guard_goes_on(tmp_path):
    run, sent = _real_run(tmp_path)
    assert "rm -f logs/cpu_t1" in sent, run.stdout + run.stderr  # 가드 확인을 지나 다음 명령까지 갔다


# ---- 12-05 오후 Codex 1회차(f5332845 검토) ----
def test_guard_check_whose_remote_ls_fails_does_not_start(tmp_path):
    # logs가 폴더가 아니라 ls가 오류로 실패한다: "없음"이 아니라 "모름"
    run, sent = _real_run(tmp_path, logs_file=True)
    assert "guard_*.pid" in sent
    assert "rm -f logs/cpu_t1" not in sent, run.stdout + run.stderr
    assert run.returncode == 1 and "모른다" in run.stdout


def _cleanup_run(tmp_path, scp_fail, old_tag_log=False, partial=False, tag_log_dir=False):
    """start.sh에서 멈춰 정리(가져오기)까지 돈다. 로봇 launch 로그는 새 요약, PC에는 같은 이름의 옛 로그가 있다.
    old_tag_log면 같은 TAG의 옛 launch_t1.log도 있다. partial이면 가짜 scp가 파일을 쓰고 1로 끝난다."""
    robot_logs = tmp_path / "nav2fleet_real" / "logs"
    robot_logs.mkdir(parents=True)
    (robot_logs / "launch_new.log").write_text("delay_comp_settle FollowPathMPPI_G: settles=10 timeouts=0\n")
    out = tmp_path / "results" / "x" / "y" / "robot"
    out.mkdir(parents=True)
    (out / "launch_new.log").write_text("delay_comp_settle FollowPathMPPI_G: settles=10 timeouts=0 OLD\n")
    if old_tag_log:
        (out / "launch_t1.log").write_text("delay_comp_settle FollowPathMPPI_G: settles=10 timeouts=0 OLD\n")
    if tag_log_dir:  # 옛 launch_t1.log 자리가 폴더다: rm -f는 실패한다
        (out / "launch_t1.log").mkdir()
        (out / "launch_t1.log" / "stale.txt").write_text("OLD\n")
    extra = {"BAG": "0", "CPU_LOG": "0", "ORDER_GUARD_S": ""}
    if scp_fail:
        extra["FAKE_SCP_FAIL"] = "1"
    if partial:
        extra["FAKE_SCP_PARTIAL"] = "1"
    run, _ = _real_run(tmp_path, stop_at_rm=False, extra=extra)
    assert "start.sh 실패" in run.stdout, run.stdout + run.stderr
    return run, out


def test_failed_launch_log_fetch_does_not_reuse_an_old_local_log(tmp_path):
    run, out = _cleanup_run(tmp_path, scp_fail=True)
    assert not (out / "launch_t1.log").exists(), run.stdout
    assert "launch 로그를 가져오지 못했다" in run.stdout


def test_fetched_launch_log_is_the_new_one(tmp_path):
    run, out = _cleanup_run(tmp_path, scp_fail=False)
    assert (out / "launch_t1.log").read_text() == "delay_comp_settle FollowPathMPPI_G: settles=10 timeouts=0\n", \
        run.stdout + run.stderr


# ---- 12-05 오후 Codex 2회차(9d6028dc 검토) ----
def test_failed_fetch_removes_an_old_launch_log_of_the_same_tag(tmp_path):
    run, out = _cleanup_run(tmp_path, scp_fail=True, old_tag_log=True)
    assert not (out / "launch_t1.log").exists(), run.stdout  # 정착 확인이 옛 요약을 읽지 않고 "모름"으로 멈춘다
    assert "launch 로그를 가져오지 못했다" in run.stdout


def test_partial_fetch_with_a_failing_scp_is_not_used(tmp_path):
    run, out = _cleanup_run(tmp_path, scp_fail=False, partial=True)
    assert not (out / "launch_t1.log").exists(), run.stdout
    assert not (out / "launch_new.log").exists(), run.stdout  # 받다 만 파일은 버린다
    assert "launch 로그를 가져오지 못했다" in run.stdout


# ---- 12-06 Codex 3회차 남은 지적: PC에서 옛 launch 로그를 지우지 못하는 경우 ----
@pytest.mark.parametrize("scp_fail", [False, True])
def test_old_launch_log_that_is_a_directory_is_removed_not_left_for_the_settle_check(tmp_path, scp_fail):
    run, out = _cleanup_run(tmp_path, scp_fail=scp_fail, tag_log_dir=True)
    p = out / "launch_t1.log"
    assert not p.is_dir(), run.stdout + run.stderr  # 옛 폴더가 launch_<TAG>.log 자리에 남아 있지 않다
    if not scp_fail:
        assert p.is_file() and "OLD" not in p.read_text(), run.stdout
    else:
        assert not p.exists() and "launch 로그를 가져오지 못했다" in run.stdout


def test_cleanup_never_deletes_outside_the_result_folder(tmp_path):
    # out이 비었거나 /이거나 이름에 /가 있으면 지우지 않는다: 지우는 함수만 따로 불러 확인한다
    body = (HERE / "order_g.sh").read_text(encoding="utf-8")
    start = body.index("pc_rm_logs() {")
    end = body.index("\n}\n", start) + 3
    (tmp_path / "keep").write_text("x")
    script = ('dry() { return 1; }\nsay() { echo "$*"; }\n' + body[start:end] +
              'out=""; pc_rm_logs x.log; echo "rc=$?"\nout=/; pc_rm_logs x.log; echo "rc=$?"\n'
              f'plan={tmp_path}; out=$plan/robot; mkdir -p "$out"; pc_rm_logs ../keep; echo "rc=$?"\n'
              'touch "$out/a.log"; pc_rm_logs a.log; echo "rc=$? $(ls "$out" | wc -l)"\n')
    sh = tmp_path / "t.sh"
    sh.write_text(script, encoding="utf-8", newline="\n")
    r = subprocess.run(["bash", str(sh)], capture_output=True, text=True, timeout=30)
    assert r.stdout.count("rc=1") == 3 and "rc=0 0" in r.stdout, r.stdout + r.stderr
    assert (tmp_path / "keep").exists()


# ---- 12-06 Codex 4회차(db3f33b4 검토) ----
def _rm_fn_script(tmp_path, tail):
    body = (HERE / "order_g.sh").read_text(encoding="utf-8")
    start = body.index("pc_rm_logs() {")
    end = body.index("\n}\n", start) + 3
    sh = tmp_path / "t.sh"
    sh.write_text('dry() { return 1; }\nsay() { echo "$*"; }\n' + body[start:end] + tail, encoding="utf-8",
                  newline="\n")
    return subprocess.run(["bash", str(sh)], capture_output=True, text=True, timeout=30)


def test_a_refused_first_name_does_not_skip_the_second(tmp_path):
    r = _rm_fn_script(tmp_path, f'plan={tmp_path}; out=$plan/robot; mkdir -p "$out"; touch "$out/b.log"\n'
                                'pc_rm_logs ../bad b.log; echo "rc=$? $(ls "$out" | wc -l)"\n')
    assert "rc=1 0" in r.stdout, r.stdout + r.stderr  # 실패(1)로 알리되 둘째 이름은 지웠다


def _write_exec(p, text):
    p.write_text(text, encoding="utf-8", newline="\n")
    p.chmod(0o755)


def test_dry_run_never_deletes_the_pid_file_of_a_real_order(tmp_path):
    # 같은 TAG로 진짜 주문이 도는 중에 DRY로 확인해도 그 주문의 관제 pid 파일(멈출 때 쓴다)을 지우지 않는다
    sdir = tmp_path / "results" / "x" / "y" / "scripts"
    sdir.mkdir(parents=True)
    shutil.copy(HERE / "order_g.sh", sdir)
    runs = tmp_path / "results" / "x" / "y" / "runs"
    runs.mkdir()
    (runs / ".fleet_t1.pid").write_text("12345\n")
    sc = tmp_path / "sc.yaml"
    sc.write_text("x: 1\n")
    env = {"PATH": "/usr/bin:/bin", "HOME": str(tmp_path), "DRY": "1", "TAG": "t1", "RVIZ": "0"}
    run = subprocess.run(["bash", str(sdir / "order_g.sh"), str(sc)], env=env, capture_output=True, text=True,
                         timeout=60)
    assert run.returncode == 0, run.stdout + run.stderr
    assert (runs / ".fleet_t1.pid").read_text() == "12345\n"


def test_a_symlinked_result_folder_stops_before_the_robot_starts(tmp_path):
    # robot/이 밖의 폴더로 가는 링크면 띄우기 전에 멈춘다: 정리(지우기 · 가져오기)가 링크 너머를 지우거나 덮어쓰지 않는다
    outside = tmp_path / "outside"
    outside.mkdir()
    for name in ("launch_new.log", "top_t1.txt"):
        (outside / name).write_text("KEEP\n")
    (outside / "launch_t1.log").mkdir()
    (outside / "launch_t1.log" / "keep.txt").write_text("KEEP\n")
    robot_logs = tmp_path / "nav2fleet_real" / "logs"
    robot_logs.mkdir(parents=True)
    (robot_logs / "launch_new.log").write_text("delay_comp_settle FollowPathMPPI_G: settles=10 timeouts=0\n")
    (robot_logs / "top_t1.txt").write_text("NEW\n")
    plan = tmp_path / "results" / "x" / "y"
    plan.mkdir(parents=True)
    (plan / "robot").symlink_to(outside, target_is_directory=True)
    run, sent = _real_run(tmp_path, stop_at_rm=False, extra={"BAG": "0", "CPU_LOG": "0", "ORDER_GUARD_S": ""})
    assert run.returncode == 2 and "링크" in run.stdout, run.stdout + run.stderr
    assert sent == "", sent  # 로봇에 아무 명령도 보내지 않았다
    for name in ("launch_new.log", "top_t1.txt"):
        assert (outside / name).read_text() == "KEEP\n", run.stdout + run.stderr
    assert (outside / "launch_t1.log" / "keep.txt").read_text() == "KEEP\n", run.stdout + run.stderr


@pytest.mark.parametrize("kind", ["file", "dangling_link"])
def test_a_result_folder_that_is_not_a_directory_stops_before_the_robot_starts(tmp_path, kind):
    plan = tmp_path / "results" / "x" / "y"
    plan.mkdir(parents=True)
    if kind == "file":
        (plan / "robot").write_text("x\n")
    else:
        (plan / "robot").symlink_to(tmp_path / "nowhere")
    run, sent = _real_run(tmp_path, stop_at_rm=False, extra={"BAG": "0", "CPU_LOG": "0", "ORDER_GUARD_S": ""})
    assert run.returncode == 2 and sent == "", run.stdout + run.stderr + sent
    assert not (tmp_path / "nowhere").exists()


def test_pc_rm_logs_refuses_a_symlinked_result_folder(tmp_path):
    # 시작 뒤에 링크로 바뀐 경우도 지우는 함수가 따로 거절한다
    (tmp_path / "outside").mkdir()
    (tmp_path / "outside" / "a.log").write_text("KEEP\n")
    r = _rm_fn_script(tmp_path, f'plan={tmp_path}/p; mkdir -p "$plan"; ln -s {tmp_path}/outside "$plan/robot"\n'
                                'out=$plan/robot; pc_rm_logs a.log; echo "rc=$?"\n')
    assert "rc=1" in r.stdout and (tmp_path / "outside" / "a.log").read_text() == "KEEP\n", r.stdout + r.stderr


def test_a_delete_failure_keeps_an_earlier_stop_code(tmp_path):
    # start.sh 실패(멈춤, 1)로 끝난 판은 지우기에 실패해도 1 그대로다(0 · 130만 3으로 바꾼다)
    robot_logs = tmp_path / "nav2fleet_real" / "logs"
    robot_logs.mkdir(parents=True)
    (robot_logs / "launch_new.log").write_text("delay_comp_settle FollowPathMPPI_G: settles=10 timeouts=0\n")
    out = tmp_path / "results" / "x" / "y" / "robot"
    out.mkdir(parents=True)
    (out / "launch_t1.log").write_text("OLD\n")
    out.chmod(0o555)
    try:
        run, _ = _real_run(tmp_path, stop_at_rm=False, extra={"BAG": "0", "CPU_LOG": "0", "ORDER_GUARD_S": ""})
    finally:
        out.chmod(0o755)
    assert "start.sh 실패" in run.stdout and "옛 launch 로그를 지우지 못했다" in run.stdout, run.stdout + run.stderr
    assert run.returncode == 1


# 가짜 start.sh: 운영자의 Ctrl+C처럼 order_g.sh에 INT를 보낸다(띄우는 것은 없다). order_g.sh는 130으로 끝나며 정리를 돈다
FAKE_START_INT = r"""#!/bin/bash
p=$PPID
while [ "$p" -gt 1 ]; do
  if tr '\0' ' ' < /proc/$p/cmdline | grep -q 'order_g\.sh'; then kill -INT "$p"; exit 0; fi
  p=$(awk '{print $4}' /proc/$p/stat)
done
exit 1
"""


def _order_tree(tmp_path):
    """tt74_order.sh와 진짜 order_g.sh를 tmp 아래 같은 깊이에 두고 가짜 ssh · scp · ss와 가짜 로봇 폴더로 돌릴 환경.
    로봇에 닿지 않는다. 가짜 start.sh가 Ctrl+C를 흉내 낸다."""
    plan = tmp_path / "results" / "x" / "y"
    sdir = plan / "scripts"
    sdir.mkdir(parents=True)
    shutil.copy(HERE / "order_g.sh", sdir)
    shutil.copy(HERE / "tt74_order.sh", sdir)
    (tmp_path / "tools" / "real_pode").mkdir(parents=True)
    (tmp_path / "tools" / "real_pode" / "pc_env.sh").write_text("true\n")
    sc = tmp_path / "results" / "2026-11-26" / "scenario"
    sc.mkdir(parents=True)
    (sc / "real_one_order_pode2.yaml").write_text("x: 1\n")
    ws = tmp_path / "ws"
    (ws / "install").mkdir(parents=True)
    (ws / "install" / "setup.bash").write_text("true\n")
    robot = tmp_path / "nav2fleet_real"
    (robot / "logs").mkdir(parents=True)
    (robot / "logs" / "launch_new.log").write_text(
        "delay_comp_settle FollowPathMPPI_G: handoffs=10 settles=10 timeouts=9 NEW\n")
    _write_exec(robot / "start.sh", FAKE_START_INT)
    _write_exec(robot / "stop.sh", "#!/bin/bash\nexit 0\n")
    _write_exec(robot / "bag_record.sh", "#!/bin/bash\nexit 0\n")
    fb = tmp_path / "fbin"
    fb.mkdir()
    _write_exec(fb / "ssh", FAKE_SSH)
    _write_exec(fb / "scp", FAKE_SCP)
    _write_exec(fb / "ss", "#!/bin/bash\necho 'UNCONN 0 0 0.0.0.0:11811 0.0.0.0:*'\n")
    env = {"PATH": f"{fb}:/usr/bin:/bin", "HOME": str(tmp_path), "FAKE": str(tmp_path), "WS": str(ws), "RVIZ": "0"}
    return plan, env


def test_old_launch_log_that_cannot_be_deleted_stops_the_order_before_the_settle_check(tmp_path):
    # PC 결과 폴더가 읽기 전용이라 옛 launch 로그를 지우지 못한다. 운영자가 Ctrl+C로 주문을 끝내도(130) 멈춤(3)으로 끝나
    # tt74_order.sh가 옛 요약 줄로 정착 확인을 하거나 다음 주문으로 가지 않는다
    plan, env = _order_tree(tmp_path)
    out = plan / "robot"
    out.mkdir()
    old = "delay_comp_settle FollowPathMPPI_G: handoffs=10 settles=10 timeouts=0 OLD\n"
    (out / "launch_new.log").write_text(old)
    (out / "launch_t_o1_G.log").write_text(old)
    inp = tmp_path / "in.txt"
    inp.write_text("y\ny\n\nn\n")
    env.update(STACK="B1", TAG="t", TT74_INPUT=str(inp))
    out.chmod(0o555)
    try:
        run = subprocess.run(["bash", str(plan / "scripts" / "tt74_order.sh")], env=env, capture_output=True,
                             text=True, timeout=120)
    finally:
        out.chmod(0o755)
    runs = plan / "runs"
    log = (runs / "run_t.log").read_text(encoding="utf-8")
    olog = (runs / "run_t_o1_G.log").read_text(encoding="utf-8")
    assert "Ctrl+C" in olog, olog  # 운영자 Ctrl+C로 끝난 주문이다
    assert "정착:" not in log, log + olog  # 정착 확인이 옛 요약 줄을 읽지 않았다
    assert run.returncode == 1 and "주문 1에서 판이 멈췄다" in log, log + olog
    # 두 이름 모두 지우려 했고 !!! 줄로 알린다
    assert "옛 launch_new.log을 지우지 못했다" in olog and "옛 launch_t_o1_G.log을 지우지 못했다" in olog, olog
    assert "!!! 멈춤: PC의 옛 launch 로그를 지우지 못했다" in olog, olog
    import sys
    sys.path.insert(0, str(HERE))
    import tt74_analyze as ta
    assert ta.STALE_LOG in olog  # 분석도 이 주문의 남은 launch 로그를 읽지 않는다
    rows = list(csv.DictReader((runs / "orders_t.csv").open(encoding="utf-8")))
    assert [(r["rc"], r["stopped"]) for r in rows] == [("3", "1")]
