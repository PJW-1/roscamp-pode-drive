"""로봇 CPU 줄이기(robot_cpu_trim.sh)와 로봇 소스 확인(kit_check.sh): 가짜 ssh(셸 함수 대역)로 본다."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
KIT = ROOT / "tools" / "real_pode"
TRIM = KIT / "robot_cpu_trim.sh"
CHECK = KIT / "kit_check.sh"
BASH = shutil.which("bash") or "bash"

# ssh를 셸 함수로 바꾼다: 옵션을 떼고 원격 명령을 SSH_LOG에 적은 뒤, 가짜 로봇 HOME과 가짜 명령 PATH에서 돈다
RUN = r'''
ssh() {
  local opts=
  while [ $# -gt 0 ]; do case $1 in -o) opts="$opts $2"; shift 2;; -*) shift;; *) break;; esac; done
  local host=$1; shift
  local cmd="$*"
  printf '%s|%s|%s\n' "$host" "$opts" "${cmd//$'\n'/ }" >> "$SSH_LOG"  # 원격 명령 하나 = 한 줄
  [ -n "${SSH_FAIL_MATCH:-}" ] && [[ $cmd == *"$SSH_FAIL_MATCH"* ]] && return 255  # 접속 오류 대역
  [ -n "${SSH_FAIL_NTH:-}" ] && [ "$(wc -l < "$SSH_LOG")" = "$SSH_FAIL_NTH" ] && return 255  # N번째 접속만 오류
  HOME="$FAKE_HOME" PATH="$stub_dir:$PATH" bash -c "$*"
}
# Windows(Git Bash)에서 돌 때는 경로를 바꾼다
stub_dir=$(cygpath -u "$FAKE_STUB" 2> /dev/null || echo "$FAKE_STUB")
export stub_dir
export -f ssh
script=$1; shift
exec bash "$script" "$@"
'''

GOOD = dict(jen="enabled", jac="active", tgt="graphical.target", dm="active")
READ_ONLY = ("is-enabled", "is-active", "get-default")


def _robot(tmp_path, running=False, sudo_ok=True, running_by_name=False, g_rc=None, f_rc=None, state=None):
    """가짜 로봇. systemctl 대역은 상태를 파일(sysstate)에 들고 있어 바꾸는 명령이 상태를 실제로 바꾼다."""
    home = tmp_path / "home"
    (home / "nav2fleet_real" / "logs").mkdir(parents=True)
    stub = tmp_path / "stub"
    stub.mkdir()
    sysdir = tmp_path / "sysstate"
    sysdir.mkdir()
    for k, v in {**GOOD, **(state or {})}.items():
        (sysdir / k).write_bytes((v + "\n").encode("utf-8"))
    calls = tmp_path / "systemctl.log"
    g_rc = (0 if running else 1) if g_rc is None else g_rc
    f_rc = (0 if running_by_name else 1) if f_rc is None else f_rc
    # 읽기 명령은 진짜 systemctl처럼 끝 코드를 낸다(disabled 1, inactive 3). sysstate/rc_<키>가 있으면 그 끝 코드로 끝난다.
    # 바꾸는 명령은 그때 시작 잠금이 잡혀 있는지 lockprobe.log에 적고(원격 셸이 ~/nav2fleet_real에서 돌아 상대 경로로 연다.
    # Git Bash의 readlink는 C:/ 꼴과 /tmp 꼴을 다르게 내므로 스크립트와 같은 꼴로 연다), SYSTEMCTL_FAIL이 들어 있으면 바꾸지 않고 실패한다
    systemctl = f'''S="{sysdir.as_posix()}"
echo "$*" >> "{calls.as_posix()}"
rc() {{ if [ -f $S/rc_$1 ]; then exit $(cat $S/rc_$1); fi
  # rclate_<키>: 바꾸는 명령(set-default)이 한 번이라도 돈 뒤의 조회에서만 그 끝 코드로 끝난다
  if [ -f $S/rclate_$1 ] && grep -q '^set-default' "{calls.as_posix()}"; then exit $(cat $S/rclate_$1); fi; }}
case $1 in
  is-enabled) cat $S/jen; rc jen; [ "$(cat $S/jen)" = enabled ] || exit 1;;
  is-active) k=dm; [ "$2" = jupyter.service ] && k=jac; cat $S/$k; rc $k; [ "$(cat $S/$k)" = active ] || exit 3;;
  get-default) cat $S/tgt; rc tgt;;
  *) exec 8> logs/start.lock; if flock -n 8; then echo free; else echo held; fi >> "{(tmp_path / "lockprobe.log").as_posix()}"
    if [ -n "${{SYSTEMCTL_FAIL:-}}" ] && [[ "$*" == *"$SYSTEMCTL_FAIL"* ]]; then echo "Failed: $*" >&2; exit 1; fi;;
esac
case $1 in
  set-default) echo "$2" > $S/tgt;;
  enable|disable) echo "${{1}}d" > $S/jen
    if [ "$2" = --now ]; then [ "$1" = enable ] && echo active > $S/jac || echo inactive > $S/jac; fi;;
  start|stop) a=active; [ "$1" = stop ] && a=inactive
    case ${{@: -1}} in jupyter.service) echo $a > $S/jac;; *) echo $a > $S/dm;; esac;;
esac
'''
    # pgrep 대역은 인자를 낱낱이(탭으로 갈라) 적고, 아는 꼴(-g PID, -f 패턴, -c -x 이름)이 아니면 진짜처럼 끝 코드 2로 끝난다
    plog = (tmp_path / "pgrep.log").as_posix()
    pgrep = f'''printf '%s\\t' "$@" >> "{plog}"; echo >> "{plog}"
if [ $# = 2 ] && [ "$1" = -g ] && [[ $2 =~ ^[0-9]+$ ]]; then exit {g_rc}; fi
if [ $# = 2 ] && [ "$1" = -f ]; then exit {f_rc}; fi
if [ $# = 3 ] && [ "$1" = -c ] && [ "$2" = -x ]; then echo 1; exit 0; fi
echo "pgrep: bad arguments: $*" >&2; exit 2
'''
    # flock 대역은 -n FD만 받고 실제로 잠근다: fd가 가리키는 파일 옆 <파일>.flk 디렉터리에 잡은 프로세스와 fd를 적는다.
    # 그 프로세스가 아직 그 fd로 그 파일을 열고 있으면 잡혀 있다(끝 코드 1)
    flock = f'''echo "$*" >> "{(tmp_path / "flock.log").as_posix()}"
[ $# = 2 ] && [ "$1" = -n ] || {{ echo "flock: usage" >&2; exit 64; }}
p=$(readlink /proc/self/fd/$2) || {{ echo "flock: bad fd $2" >&2; exit 1; }}
d="$p.flk"
if ! mkdir "$d" 2> /dev/null; then
  read -r hp hfd < "$d/owner"
  [ -n "$hp" ] && [ "$(readlink /proc/$hp/fd/$hfd 2> /dev/null)" = "$p" ] && exit 1
fi
echo "$PPID $2" > "$d/owner"
'''
    stubs = {
        "systemctl": systemctl,
        "pgrep": pgrep,
        "flock": flock,
        "sudo": ('[ "$1" = -n ] && shift\n' + ('exec "$@"\n' if sudo_ok else 'echo "password required" >&2; exit 1\n')),
    }
    for name, body in stubs.items():
        (stub / name).write_bytes(("#!/bin/bash\n" + body).encode("utf-8"))
        (stub / name).chmod(0o755)
    return home, stub, calls


def _state(tmp_path):
    return {k: (tmp_path / "sysstate" / k).read_text(encoding="utf-8").strip() for k in GOOD}


def _mutations(calls):
    """바꾸는 systemctl 호출(읽기 명령 말고)."""
    if not calls.exists():
        return []
    return [c for c in calls.read_text(encoding="utf-8").splitlines() if c and c.split()[0] not in READ_ONLY]


def _run(tmp_path, script, *args, extra=None, home=None, stub=None):
    log = tmp_path / "ssh.log"
    env = dict(os.environ, SSH_LOG=str(log), FAKE_HOME=str(home or tmp_path),
               FAKE_STUB=str(stub or tmp_path), **(extra or {}))
    run = subprocess.run([BASH, "-c", RUN, "_", str(script), *args], env=env,
                         capture_output=True, text=True, encoding="utf-8", timeout=60)
    sent = log.read_text(encoding="utf-8").splitlines() if log.exists() else []
    return run, sent


def _saved(home, enabled="enabled", active="active", target="graphical.target", dm="active", drop=()):
    lines = {"jupyter_enabled": enabled, "jupyter_active": active, "default_target": target,
             "display_manager_active": dm}
    f = home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt"
    f.write_bytes("".join(f"{k}={v}\n" for k, v in lines.items() if k not in drop).encode("utf-8"))
    return f


@pytest.mark.parametrize("script", [TRIM, CHECK])
def test_scripts_parse(script):
    assert subprocess.run([BASH, "-n", str(script)], capture_output=True).returncode == 0


def test_show_is_the_default_and_changes_nothing(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "보여 주기만 했다" in run.stdout
    for c in ("sudo -n systemctl disable --now jupyter.service", "sudo -n systemctl set-default multi-user.target",
              "sudo -n systemctl stop display-manager.service"):
        assert c in run.stdout
    assert "jupyter_enabled=enabled" in run.stdout and "default_target=graphical.target" in run.stdout
    assert sent and not any("sudo" in s for s in sent)
    assert _mutations(calls) == []
    assert not any((home / "nav2fleet_real" / "logs").iterdir())


def test_apply_saves_the_state_then_turns_both_off(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    saved = (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").read_text(encoding="utf-8")
    assert "default_target=graphical.target" in saved and "jupyter_enabled=enabled" in saved
    done = calls.read_text(encoding="utf-8").splitlines()
    for c in ("disable --now jupyter.service", "set-default multi-user.target", "stop display-manager.service"):
        assert c in done


def test_apply_checks_the_stack_and_changes_in_one_remote_shell_under_the_start_lock(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    checks = [s for s in sent if "pgrep -g" in s]
    assert len(checks) == 1 and "systemctl disable --now jupyter.service" in checks[0]  # 검사와 변경이 한 ssh
    assert "logs/start.lock" in checks[0]
    assert (tmp_path / "flock.log").read_text(encoding="utf-8").splitlines()[0] == "-n 9"
    # 바꾸는 명령마다 시작 잠금이 잡혀 있었다(다른 프로세스가 잡으려 하면 못 잡는다)
    probes = (tmp_path / "lockprobe.log").read_text(encoding="utf-8").split()
    assert len(probes) == 3 and set(probes) == {"held"}


def _pgrep_calls(tmp_path):
    return [line.split("\t")[:-1] for line in (tmp_path / "pgrep.log").read_text(encoding="utf-8").splitlines()]


def test_stack_check_passes_pgrep_whole_arguments(tmp_path):
    home, stub, calls = _robot(tmp_path)
    (home / "nav2fleet_real" / "logs" / "launch.pid").write_text("4321\n", encoding="utf-8")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    got = _pgrep_calls(tmp_path)
    assert ["-g", "4321"] in got
    assert ["-f", "[r]os2 launch|[r]eal_pode.launch.py"] in got  # 패턴이 한 인자로 간다


def _hold_lock(home, stub):
    """start.sh 대역: 다른 프로세스가 logs/start.lock을 잡고 stdin이 닫힐 때까지 쥔다."""
    stub_u = subprocess.run([BASH, "-c", 'cygpath -u "$1" 2> /dev/null || echo "$1"', "_", str(stub)],
                            capture_output=True, text=True).stdout.strip()
    holder = subprocess.Popen([BASH, "-c", 'exec 9> start.lock; PATH="$1:$PATH" flock -n 9 && echo ok; read -r _',
                               "_", stub_u], cwd=home / "nav2fleet_real" / "logs",
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    assert holder.stdout.readline().strip() == "ok"
    return holder


def test_apply_and_revert_stop_when_start_sh_holds_the_lock(tmp_path):
    for mode in ("apply", "revert"):
        home, stub, calls = _robot(tmp_path / mode)
        _saved(home)
        holder = _hold_lock(home, stub)
        try:
            run, _ = _run(tmp_path / mode, TRIM, "pinky@robot", mode, home=home, stub=stub)
        finally:
            holder.communicate("\n", timeout=30)
        assert run.returncode == 1 and "start.sh" in run.stdout, run.stdout
        assert _mutations(calls) == []
        # 잡은 쪽이 놓으면 다시 된다
        run, _ = _run(tmp_path / mode, TRIM, "pinky@robot", mode, home=home, stub=stub)
        assert run.returncode == 0, run.stdout + run.stderr


def test_apply_refuses_while_the_stack_runs(tmp_path):
    home, stub, calls = _robot(tmp_path, running=True)
    (home / "nav2fleet_real" / "logs" / "launch.pid").write_text("123\n", encoding="utf-8")
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "스택" in run.stdout
    assert _mutations(calls) == []


def test_apply_refuses_when_only_the_launch_name_shows_it_running(tmp_path):
    home, stub, calls = _robot(tmp_path, running_by_name=True)  # logs/launch.pid 없음
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "스택" in run.stdout and "알 수 없다" not in run.stdout
    assert _mutations(calls) == []


def test_apply_stops_when_the_stack_check_cannot_connect(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub,
                     extra={"SSH_FAIL_MATCH": "pgrep -g"})
    assert run.returncode == 1
    assert "멈춤" in run.stdout and "알 수 없다" in run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


@pytest.mark.parametrize("pid, g_rc, f_rc", [(True, 2, 1), (True, 127, 1), (False, 1, 2), (True, 1, 3), (True, 2, 0)])
def test_apply_stops_when_either_pgrep_errors(tmp_path, pid, g_rc, f_rc):
    home, stub, calls = _robot(tmp_path, g_rc=g_rc, f_rc=f_rc)
    if pid:
        (home / "nav2fleet_real" / "logs" / "launch.pid").write_text("123\n", encoding="utf-8")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "멈춤" in run.stdout and "알 수 없다" in run.stdout, run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


def test_apply_stops_when_sudo_asks_for_a_password(tmp_path):
    home, stub, calls = _robot(tmp_path, sudo_ok=False)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "비밀번호" in run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


@pytest.mark.parametrize("key, bad", [("jen", "Failed to connect to bus"), ("jen", "static"), ("jac", "activating"),
                                      ("tgt", "rescue.target"), ("dm", "Failed to get properties"), ("dm", "")])
def test_apply_changes_nothing_when_the_state_cannot_be_read(tmp_path, key, bad):
    home, stub, calls = _robot(tmp_path, state={key: bad})
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "멈춤" in run.stdout and "상태" in run.stdout, run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


def test_revert_restores_the_saved_state(tmp_path):
    home, stub, calls = _robot(tmp_path)
    logs = home / "nav2fleet_real" / "logs"
    _saved(home)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    done = calls.read_text(encoding="utf-8").splitlines()
    for c in ("set-default graphical.target", "enable jupyter.service", "start jupyter.service",
              "start display-manager.service"):
        assert c in done
    assert not (logs / "cpu_trim_before.txt").exists()
    assert len(list(logs.glob("cpu_trim_reverted_*.txt"))) == 1


@pytest.mark.parametrize("enabled, active, want, not_want", [
    ("enabled", "active", ["enable jupyter.service", "start jupyter.service"], ["disable jupyter.service", "stop jupyter.service"]),
    ("enabled", "inactive", ["enable jupyter.service", "stop jupyter.service"], ["disable jupyter.service", "start jupyter.service"]),
    ("disabled", "active", ["disable jupyter.service", "start jupyter.service"], ["enable jupyter.service", "stop jupyter.service"]),
    ("disabled", "inactive", ["disable jupyter.service", "stop jupyter.service"], ["enable jupyter.service", "start jupyter.service"]),
])
def test_revert_restores_jupyter_enabled_and_active_separately(tmp_path, enabled, active, want, not_want):
    home, stub, calls = _robot(tmp_path)
    _saved(home, enabled=enabled, active=active, dm="inactive")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    done = calls.read_text(encoding="utf-8").splitlines()
    for c in want:
        assert c in done
    for c in not_want:
        assert c not in done
    assert not any("--now" in c for c in done)


def test_revert_stops_the_display_manager_when_it_was_off_before(tmp_path):
    home, stub, calls = _robot(tmp_path)  # 지금은 돈다(apply 뒤 다시 켜졌다고 본다)
    _saved(home, dm="inactive")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "stop display-manager.service" in calls.read_text(encoding="utf-8").splitlines()
    assert _state(tmp_path)["dm"] == "inactive"


@pytest.mark.parametrize("kw", [dict(drop=("jupyter_active",)), dict(drop=("display_manager_active",)),
                                dict(drop=("default_target",)), dict(drop=("jupyter_enabled",)),
                                dict(active="activating"), dict(dm="failed"), dict(enabled="static"),
                                dict(target="rescue.target")])
def test_revert_changes_nothing_when_the_saved_file_is_incomplete_or_odd(tmp_path, kw):
    home, stub, calls = _robot(tmp_path)
    f = _saved(home, **kw)
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 1, run.stdout
    assert "멈춤" in run.stdout
    assert _mutations(calls) == []
    assert f.exists() and not list(f.parent.glob("cpu_trim_reverted_*.txt"))  # 상태 파일을 옮기지 않았다


FULL = "jupyter_enabled=enabled\njupyter_active=active\ndefault_target=graphical.target\ndisplay_manager_active=active\n"


@pytest.mark.parametrize("content", ["", "\n", "garbage\n", "jupyter_enabled=enabled\n",
                                     FULL + "jupyter_enabled=disabled\n", FULL + "default_target=graphical.target\n",
                                     FULL + "something=1\n", FULL + "\n", FULL.replace("=active\n", " active\n", 1)])
def test_apply_refuses_when_the_saved_file_is_empty_or_broken(tmp_path, content):
    home, stub, calls = _robot(tmp_path)
    f = home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt"
    f.write_bytes(content.encode("utf-8"))
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1, run.stdout
    assert "멈춤" in run.stdout and "상태 파일" in run.stdout, run.stdout
    assert _mutations(calls) == []
    assert f.read_bytes() == content.encode("utf-8")  # 되돌릴 기준을 덮어쓰지 않았다


@pytest.mark.parametrize("extra_line", ["jupyter_enabled=disabled\n", "default_target=graphical.target\n"])
def test_revert_refuses_a_saved_file_with_a_repeated_key(tmp_path, extra_line):
    home, stub, calls = _robot(tmp_path)
    f = home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt"
    f.write_bytes((FULL + extra_line).encode("utf-8"))
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 1, run.stdout
    assert "멈춤" in run.stdout
    assert _mutations(calls) == []
    assert f.exists() and not list(f.parent.glob("cpu_trim_reverted_*.txt"))


@pytest.mark.parametrize("key, value, rc", [("jen", "enabled", 1), ("jac", "active", 1), ("dm", "active", 4),
                                            ("tgt", "graphical.target", 1), ("jen", "disabled", 4),
                                            ("dm", "inactive", 1)])
def test_apply_changes_nothing_when_a_systemctl_query_errors_after_printing(tmp_path, key, value, rc):
    home, stub, calls = _robot(tmp_path, state={key: value})
    (tmp_path / "sysstate" / f"rc_{key}").write_text(str(rc), encoding="utf-8")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1, run.stdout
    assert "멈춤" in run.stdout and "상태" in run.stdout, run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


@pytest.mark.parametrize("fail", ["disable --now jupyter.service", "set-default multi-user.target",
                                  "stop display-manager.service"])
def test_apply_rolls_back_to_the_saved_state_when_a_change_fails(tmp_path, fail):
    home, stub, calls = _robot(tmp_path)
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub, extra={"SYSTEMCTL_FAIL": fail})
    assert run.returncode == 1, run.stdout
    assert f"실패: sudo -n systemctl {fail}" in run.stdout
    assert "되돌렸다" in run.stdout, run.stdout
    assert _state(tmp_path) == GOOD


def test_apply_says_what_is_left_when_the_rollback_also_fails(tmp_path):
    home, stub, calls = _robot(tmp_path, state=dict(dm="inactive"))
    # 바꾸는 jupyter 끄기가 실패하고, 되돌리는 jupyter 켜기 · 시작도 실패한다
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub,
                  extra={"SYSTEMCTL_FAIL": "jupyter.service"})
    assert run.returncode == 1, run.stdout
    assert "되돌리기에서도 명령이 실패했다" in run.stdout, run.stdout
    left = [line for line in run.stdout.splitlines() if line.startswith("되돌리기 명령 실패:")]
    assert left == ["되돌리기 명령 실패: sudo -n systemctl enable jupyter.service",
                    "되돌리기 명령 실패: sudo -n systemctl start jupyter.service"], run.stdout
    # 명령이 실패했다는 것만 안다: 항목이 이미 저장값일 수도 있으니 인자 없이 다시 불러 보라고 한다
    assert "일부만 바뀐 채다" not in run.stdout and "인자 없이 다시" in run.stdout, run.stdout
    assert _state(tmp_path) == dict(GOOD, dm="inactive")  # 나머지는 상태 파일대로


def test_revert_with_a_failing_command_does_the_rest_and_keeps_the_saved_file(tmp_path):
    # Codex 2회차: revert 도중 명령이 실패하면 나머지를 마저 하고, 실패한 명령을 찍고, 상태 파일을 옮기지 않는다
    home, stub, calls = _robot(tmp_path, state=dict(jen="disabled", jac="inactive", tgt="multi-user.target",
                                                   dm="inactive"))
    logs = home / "nav2fleet_real" / "logs"
    _saved(home)
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub,
                  extra={"SYSTEMCTL_FAIL": "jupyter.service"})
    assert run.returncode == 1, run.stdout
    left = [line for line in run.stdout.splitlines() if line.startswith("되돌리기 명령 실패:")]
    assert left == ["되돌리기 명령 실패: sudo -n systemctl enable jupyter.service",
                    "되돌리기 명령 실패: sudo -n systemctl start jupyter.service"], run.stdout
    assert "revert 실패" in run.stdout and "인자 없이 다시" in run.stdout, run.stdout
    assert "일부만 바뀐 채다" not in run.stdout, run.stdout
    st = _state(tmp_path)
    assert st["tgt"] == "graphical.target" and st["dm"] == "active"  # 실패하지 않은 항목은 되돌렸다
    assert (logs / "cpu_trim_before.txt").exists()
    assert not list(logs.glob("cpu_trim_reverted_*.txt"))


@pytest.mark.parametrize("mode", ["apply", "revert"])
def test_a_systemctl_error_in_the_last_look_is_not_reported_as_confirmed(tmp_path, mode):
    home, stub, calls = _robot(tmp_path)
    if mode == "revert":
        _saved(home)
    (tmp_path / "sysstate" / "rclate_jac").write_text("1", encoding="utf-8")  # 바꾼 뒤 조회에서만 값을 찍고 오류
    run, sent = _run(tmp_path, TRIM, "pinky@robot", mode, home=home, stub=stub)
    assert len(sent) == 3
    assert run.returncode == 3, run.stdout
    assert f"{mode}는 끝났다" in run.stdout and "확인하지 못했다" in run.stdout, run.stdout


def _link(path, target):
    """심볼릭 링크를 만든다(Git Bash는 MSYS=winsymlinks:sys여야 진짜 링크로 보인다)."""
    subprocess.run([BASH, "-c", 'MSYS=winsymlinks:sys ln -s "$1" "$2"', "_", target, path.name],
                   cwd=path.parent, check=True)


@pytest.mark.parametrize("mode, assume", [("apply", "0"), ("revert", "0"), ("revert", "1")])
@pytest.mark.parametrize("kind", ["dir", "link_to_file", "broken_link"])
def test_apply_and_revert_refuse_a_state_path_that_is_not_a_plain_file(tmp_path, mode, assume, kind):
    home, stub, calls = _robot(tmp_path, state=dict(tgt="multi-user.target", jen="disabled", jac="inactive", dm="inactive"))
    logs = home / "nav2fleet_real" / "logs"
    f = logs / "cpu_trim_before.txt"
    if kind == "dir":
        f.mkdir()
    elif kind == "link_to_file":
        (logs / "real.txt").write_bytes(FULL.encode("utf-8"))
        _link(f, "real.txt")
    else:
        _link(f, "nothere.txt")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", mode, home=home, stub=stub, extra={"REVERT_ASSUME_1204": assume})
    assert run.returncode == 1, run.stdout
    assert "멈춤" in run.stdout and "보통 파일" in run.stdout, run.stdout
    assert _mutations(calls) == []
    assert not (logs / "nothere.txt").exists()  # 깨진 링크 너머에 새 파일을 쓰지 않았다
    assert not list(logs.glob("cpu_trim_reverted_*.txt"))


@pytest.mark.parametrize("mode", ["apply", "revert"])
@pytest.mark.parametrize("content", [FULL.replace("jupyter_enabled=", "jupyter_enab\0led="),
                                     FULL.replace("=enabled", "=enab\0led")])
def test_apply_and_revert_refuse_a_state_file_with_a_nul_byte(tmp_path, mode, content):
    home, stub, calls = _robot(tmp_path)
    f = home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt"
    f.write_bytes(content.encode("utf-8"))
    run, _ = _run(tmp_path, TRIM, "pinky@robot", mode, home=home, stub=stub)
    assert run.returncode == 1, run.stdout
    assert "멈춤" in run.stdout and "NUL" in run.stdout, run.stdout
    assert _mutations(calls) == []
    assert f.read_bytes() == content.encode("utf-8")


def test_apply_tells_a_failed_last_look_apart_from_a_failed_change(tmp_path):
    home, stub, calls = _robot(tmp_path)
    # 접속 1 지금 상태, 2 변경, 3 바꾼 뒤 상태: 3번만 ssh 오류
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub, extra={"SSH_FAIL_NTH": "3"})
    assert len(sent) == 3
    assert run.returncode == 3, run.stdout
    assert "apply는 끝났다" in run.stdout and "확인하지 못했다" in run.stdout, run.stdout
    assert _state(tmp_path) == dict(jen="disabled", jac="inactive", tgt="multi-user.target", dm="inactive")


def test_revert_without_a_saved_file_refuses_unless_1204_is_assumed(tmp_path):
    home, stub, calls = _robot(tmp_path, state=dict(tgt="multi-user.target", jen="disabled", jac="inactive", dm="inactive"))
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 1
    assert "상태 파일이 없다: 되돌릴 기준이 없다" in run.stdout
    assert _mutations(calls) == []
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub, extra={"REVERT_ASSUME_1204": "1"})
    assert run.returncode == 0, run.stdout + run.stderr
    assert _state(tmp_path) == GOOD  # 12-04에 본 상태


@pytest.mark.parametrize("dm", ["active", "inactive"])
@pytest.mark.parametrize("jen, jac", [("enabled", "active"), ("enabled", "inactive"),
                                      ("disabled", "active"), ("disabled", "inactive")])
def test_apply_then_revert_gives_back_the_first_state(tmp_path, jen, jac, dm):
    first = dict(jen=jen, jac=jac, tgt="graphical.target", dm=dm)
    home, stub, calls = _robot(tmp_path, state=first)
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    assert _state(tmp_path) == dict(jen="disabled", jac="inactive", tgt="multi-user.target", dm="inactive")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    assert _state(tmp_path) == first



@pytest.mark.parametrize("args, extra", [(("pinky@robot", "now"), {}), ((), {}),
                                         (("pinky@robot",), {"SSH_MUX": "2"})])
def test_bad_arguments_exit_2_without_ssh(tmp_path, args, extra):
    run, sent = _run(tmp_path, TRIM, *args, extra=extra)
    assert run.returncode == 2
    assert sent == []


@pytest.mark.parametrize("mux, has", [("1", True), ("0", False)])
def test_ssh_mux_reuses_one_connection(tmp_path, mux, has):
    home, stub, _ = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", extra={"SSH_MUX": mux}, home=home, stub=stub)
    assert run.returncode == 0
    assert all(("ControlMaster=auto" in s) == has for s in sent)


@pytest.mark.skipif(shutil.which("git") is None, reason="git 없음")
def test_kit_check_matches_head_and_sees_a_changed_file(tmp_path):
    home = tmp_path / "home"
    src, kit = home / "nav2fleet_ws" / "src", home / "nav2fleet_real"
    src.mkdir(parents=True)
    pkgs = subprocess.run(
        [BASH, "-c", "git show HEAD:tools/real_pode/deploy.sh | sed -n '/^packages=(/,/)/p' | tr -d '()'"
                     " | sed 's/packages=//' | xargs"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split()
    tar = subprocess.run(["git", "-C", str(ROOT), "archive", "HEAD", *pkgs, "tools/real_pode"],
                         capture_output=True, check=True).stdout
    subprocess.run(["tar", "-x", "-C", str(src)], input=tar, check=True)
    shutil.move(str(src / "tools" / "real_pode"), str(kit))
    (kit / "params").mkdir()
    (kit / "params" / "x.yaml").write_text("robot only\n", encoding="utf-8")  # HEAD에 없는 파일은 보지 않는다
    run, sent = _run(tmp_path, CHECK, "pinky@robot", str(ROOT), home=home)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "같음" in run.stdout
    assert "소스 파일 내용만 견줬다" in run.stdout and "colcon build 끝 코드" in run.stdout
    first = next(p for p in (src / pkgs[1]).rglob("*") if p.is_file())
    first.write_bytes(first.read_bytes() + b"# changed\n")
    run, _ = _run(tmp_path, CHECK, "pinky@robot", str(ROOT), home=home)
    assert run.returncode == 1
    assert "다름" in run.stdout and "소스 파일 내용만 견줬다" not in run.stdout
